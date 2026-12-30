"""
metrics.py — 循迹仿真指标计算（纯 numpy + 标准库，不依赖 plant/controller/sim 内部模块）。

输入：约定格式的时间序列 CSV（表头见 CONTRACT.md）或 dict[str, np.ndarray]。
输出：dict，键名与 sweep.csv 指标列完全一致。

指标口径（CONTRACT.md「metrics.py / viz.py 接口」一节）：
  - 运动时间窗：从首个 speed_rev_s > 0.05 的采样起，到序列结尾；全程未动时返回保守失败值，不抛异常。
  - score 为启发式、越小越好（公式见 compute_metrics docstring）。
  - pass = completed 且未触发停车、横向偏差、丢线率、PWM 饱和率均在阈值内。
"""
from __future__ import annotations

import csv
import json
import math
from pathlib import Path
from typing import Any, Dict, Optional, Sequence, Union

import numpy as np

# 时间序列 CSV 表头（顺序无所谓，按列名取数）
SERIES_COLUMNS: Sequence[str] = (
    "t_s", "x_mm", "y_mm", "psi_deg", "lat_err_mm", "head_err_deg",
    "speed_rev_s", "speed_target_rev_s", "omega_dps", "dif_pwm",
    "track_out", "track_error", "sensor_mask", "lost",
)

# sweep.csv 指标列（输出 dict 必须包含，键名不得改动）
METRIC_KEYS: Sequence[str] = (
    "max_abs_lat_mm", "rmse_lat_mm", "mean_abs_lat_mm", "max_head_err_deg",
    "lost_ratio", "lost_events", "pwm_sat_ratio", "steer_flips",
    "stop_triggered", "completed", "settled", "score", "pass",
)

ArrayLike = Union[np.ndarray, Sequence[float], Sequence[int], None]


# ---------------------------------------------------------------------------
# 内部工具
# ---------------------------------------------------------------------------

def _get_array(series: Dict[str, ArrayLike], key: str, n: int,
               default: float = 0.0) -> np.ndarray:
    """按列名取数组；缺失列返回默认值填充的等长数组。"""
    v = series.get(key)
    if v is None:
        return np.full(n, default, dtype=float)
    a = np.asarray(v, dtype=float)
    if a.size == 0:
        return np.full(n, default, dtype=float)
    if a.size < n:  # 长度不齐时补默认值，避免广播异常
        a = np.concatenate([a, np.full(n - a.size, default, dtype=float)])
    return a[:n]


def _safe_float(x: Any, default: float = 0.0) -> float:
    try:
        if x is None:
            return default
        f = float(x)
        if math.isnan(f) or math.isinf(f):
            return default
        return f
    except (TypeError, ValueError):
        return default


def _failure_metrics(meta: Dict[str, Any]) -> Dict[str, Any]:
    """全程未动（或序列为空）时的保守失败值：score 大、pass=False，不抛异常。"""
    return {
        "max_abs_lat_mm": float("nan"),
        "rmse_lat_mm": float("nan"),
        "mean_abs_lat_mm": float("nan"),
        "max_head_err_deg": float("nan"),
        "lost_ratio": 1.0,
        "lost_events": 0,
        "pwm_sat_ratio": 1.0,
        "steer_flips": 0,
        "stop_triggered": True,
        "completed": bool(meta.get("completed", False)),
        "settled": False,
        "score": 100.0,
        "pass": False,
    }


# ---------------------------------------------------------------------------
# 主接口
# ---------------------------------------------------------------------------

def compute_metrics(series: Dict[str, ArrayLike], meta: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """
    从时间序列计算循迹指标。

    参数
    ----
    series: dict，键为 CSV 列名，值为等长 numpy 数组（或可转数组的序列）。
        必需列：speed_rev_s；其余列缺失时按默认值容错。
    meta: dict，可选字段：
        t_max_s, speed_cap_rev_s, scenario_total_len_mm, start_delay_s （契约要求的元信息，仅留存/参考）
        stop_calls: int > 0 表示控制器已触发停车
        completed: bool，是否跑完赛道
        line_width_mm: float，默认 18.0，用于默认稳态容差
        settle_tol: float，收尾 1s 平均 |lat_err| 阈值，默认 max(5mm, 0.5*line_width)
        max_lat_limit: float，pass 的横向偏差上限，默认 35mm

    返回
    ----
    dict，键名见 METRIC_KEYS。score 公式（越小越好，纯启发式）：
        score = 2.0*(max_abs_lat/50)^2
              + 1.0*(rmse/20)^2
              + 0.5*(max_head_err/20)^2
              + 5.0*lost_ratio
              + 5.0*(1 if stop_triggered or not completed else 0)
              + 0.5*pwm_sat_ratio
              + 0.02*steer_flips
    """
    meta = dict(meta or {})
    if series is None:
        return _failure_metrics(meta)

    speed = np.asarray(series.get("speed_rev_s"), dtype=float) if series.get("speed_rev_s") is not None else None
    if speed is None or speed.size == 0:
        return _failure_metrics(meta)

    n = int(speed.size)
    lat = _get_array(series, "lat_err_mm", n, 0.0)
    head = _get_array(series, "head_err_deg", n, 0.0)
    speed_tgt = _get_array(series, "speed_target_rev_s", n, 0.0)
    dif_pwm = _get_array(series, "dif_pwm", n, 0.0)
    track_out = _get_array(series, "track_out", n, 0.0)
    mask = _get_array(series, "sensor_mask", n, 1.0)
    lost_col = _get_array(series, "lost", n, 0.0)
    t = _get_array(series, "t_s", n, 0.0)

    # ---- 运动时间窗：首个 speed_rev_s > 0.05 起，到结尾 ----
    moving = speed > 0.05
    if not np.any(moving):
        return _failure_metrics(meta)
    start = int(np.argmax(moving))
    lat_w = lat[start:]
    head_w = head[start:]
    spd_w = speed[start:]
    tgt_w = speed_tgt[start:]
    out_w = track_out[start:]
    mask_w = mask[start:]
    lost_w = lost_col[start:]
    t_w = t[start:]
    dif_w = dif_pwm[start:]

    # 丢线标记：优先 sensor_mask == 0；mask 缺失/全 1 时用 lost 列兜底
    lost_flag = (mask_w == 0)
    if not np.any(lost_flag):
        lost_flag = lost_w != 0

    # ---- 横向 / 航向误差（NaN 忽略）----
    lat_valid = lat_w[np.isfinite(lat_w)]
    head_valid = head_w[np.isfinite(head_w)]
    if lat_valid.size > 0:
        max_abs_lat = float(np.max(np.abs(lat_valid)))
        mean_abs_lat = float(np.mean(np.abs(lat_valid)))
        rmse_lat = float(np.sqrt(np.mean(lat_valid ** 2)))
    else:
        max_abs_lat = mean_abs_lat = rmse_lat = float("nan")
    if head_valid.size > 0:
        max_head = float(np.max(np.abs(head_valid)))
    else:
        max_head = float("nan")

    # ---- 丢线率 / 丢线事件 ----
    n_w = int(lat_w.size)
    lost_ratio = float(np.mean(lost_flag)) if n_w > 0 else 1.0
    # 丢线事件：由「在线（mask 非 0）」进入「丢线（mask==0）」的跳变次数。
    # （CONTRACT 原文写「0→非0」，方向表述存在歧义；工程上丢线事件指进入丢线的跳变，
    #  若 Organizer 要求按 0→非0 复得跳变计数，可在此翻转比较方向。）
    mask_online = mask_w != 0
    events = 0
    for i in range(1, mask_online.size):
        if mask_online[i - 1] and not mask_online[i]:
            events += 1
    lost_events = int(events)

    # ---- PWM 饱和率（相对控制器的绝对输出限幅 TRACK_OUT_MAX，而非本段运行的最大值）----
    out_abs = np.abs(out_w)
    out_limit = abs(_safe_float(meta.get("track_out_max", 50.0), 50.0))
    if out_limit <= 1e-12:
        out_limit = 50.0
    if out_abs.size == 0:
        pwm_sat = 1.0
    else:
        pwm_sat = float(np.mean(out_abs >= 0.95 * out_limit))

    # ---- 转向翻转次数（忽略 0 值，+ ↔ − 计一次）----
    nz = dif_w[np.abs(dif_w) > 1e-9]
    steer_flips = 0
    if nz.size >= 2:
        signs = np.sign(nz)
        steer_flips = int(np.sum(signs[1:] != signs[:-1]))

    # ---- 停车触发 ----
    stop_calls = int(_safe_float(meta.get("stop_calls", 0)))
    # 兜底：丢线之后速度目标被打到 0（固件丢线停车的外在表现）
    tgt_zero_after_lost = False
    if np.any(lost_flag):
        first_lost = int(np.argmax(lost_flag))
        if first_lost < tgt_w.size and np.any(tgt_w[first_lost:] <= 1e-9):
            tgt_zero_after_lost = True
    stop_triggered = bool(stop_calls > 0 or tgt_zero_after_lost)

    # ---- 是否完成 ----
    completed = bool(meta.get("completed", False))

    # ---- 收尾稳态（结尾 1s）----
    line_width = _safe_float(meta.get("line_width_mm", 18.0), 18.0)
    settle_tol = _safe_float(meta.get("settle_tol", max(5.0, 0.5 * line_width)),
                             max(5.0, 0.5 * line_width))
    if t_w.size > 1:
        t_end = float(t_w[-1])
        tail = t_w >= (t_end - 1.0)
    else:
        tail = np.ones(t_w.size, dtype=bool)
    tail_lat = lat_w[tail]
    tail_lat_valid = tail_lat[np.isfinite(tail_lat)]
    tail_lost = bool(np.any(lost_flag[tail]))
    if tail_lat_valid.size > 0:
        settled = bool(np.mean(np.abs(tail_lat_valid)) < settle_tol and not tail_lost)
    else:
        settled = False

    # ---- score（越小越好；NaN 兜底为大值）----
    def _norm(x: float, scale: float) -> float:
        if not math.isfinite(x):
            x = 100.0  # 无效偏差按严重处理
        return (x / scale) ** 2

    score = (
        2.0 * _norm(max_abs_lat, 50.0)
        + 1.0 * _norm(rmse_lat, 20.0)
        + 0.5 * _norm(max_head, 20.0)
        + 5.0 * lost_ratio
        + 5.0 * (1.0 if (stop_triggered or not completed) else 0.0)
        + 0.5 * pwm_sat
        + 0.02 * steer_flips
    )

    # ---- pass ----
    max_lat_limit = _safe_float(meta.get("max_lat_limit", 35.0), 35.0)
    max_abs_lat_for_pass = max_abs_lat if math.isfinite(max_abs_lat) else 999.0
    passed = bool(
        completed
        and not stop_triggered
        and max_abs_lat_for_pass < max_lat_limit
        and lost_ratio < 0.02
        and pwm_sat < 0.5
    )

    return {
        "max_abs_lat_mm": round(max_abs_lat, 4) if math.isfinite(max_abs_lat) else float("nan"),
        "rmse_lat_mm": round(rmse_lat, 4) if math.isfinite(rmse_lat) else float("nan"),
        "mean_abs_lat_mm": round(mean_abs_lat, 4) if math.isfinite(mean_abs_lat) else float("nan"),
        "max_head_err_deg": round(max_head, 4) if math.isfinite(max_head) else float("nan"),
        "lost_ratio": round(lost_ratio, 6),
        "lost_events": lost_events,
        "pwm_sat_ratio": round(pwm_sat, 6),
        "steer_flips": steer_flips,
        "stop_triggered": stop_triggered,
        "completed": completed,
        "settled": settled,
        "score": round(score, 4),
        "pass": passed,
    }


def _read_series_csv(csv_path: Union[str, Path]) -> tuple[list[str], Dict[str, np.ndarray]]:
    """读取时间序列 CSV，返回 (表头列表, 列名->ndarray)。"""
    p = Path(csv_path)
    with p.open("r", encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        headers = reader.fieldnames or []
        rows = list(reader)
    series: Dict[str, np.ndarray] = {}
    if not rows:
        return headers, series
    for col in headers:
        vals = []
        for r in rows:
            raw = (r.get(col) or "").strip()
            try:
                vals.append(float(raw) if raw != "" else float("nan"))
            except ValueError:
                vals.append(float("nan"))
        series[col] = np.asarray(vals, dtype=float)
    return headers, series


def _load_meta(meta: Union[Dict[str, Any], str, Path, None],
               csv_path: Path) -> Dict[str, Any]:
    """meta 可为 dict / JSON 路径 / None（自动找同名 .meta.json sidecar）。"""
    if meta is None:
        sidecar = csv_path.with_suffix(csv_path.suffix + ".meta.json")
        if sidecar.exists():
            with sidecar.open("r", encoding="utf-8") as f:
                return json.load(f)
        return {}
    if isinstance(meta, dict):
        return dict(meta)
    p = Path(meta)
    with p.open("r", encoding="utf-8") as f:
        return json.load(f)


def compute_metrics_from_csv(csv_path: Union[str, Path],
                             meta: Union[Dict[str, Any], str, Path, None] = None) -> Dict[str, Any]:
    """便捷函数：读时间序列 CSV + meta（dict / JSON 路径 / None），返回指标 dict。"""
    p = Path(csv_path)
    _, series = _read_series_csv(p)
    m = _load_meta(meta, p)
    return compute_metrics(series, m)


if __name__ == "__main__":
    # 自检：构造一段自造序列，跑通 compute_metrics，打印关键断言
    rng = np.random.default_rng(0)
    n = 500
    t_arr = np.linspace(0.0, 5.0, n)
    speed_arr = np.full(n, 1.0)
    speed_arr[:20] = 0.0  # 起步延迟
    lat_arr = 5.0 * np.sin(t_arr * 2.0) + rng.normal(0, 1.0, n)
    head_arr = 3.0 * np.sin(t_arr)
    mask_arr = np.full(n, 31)
    mask_arr[200:210] = 0  # 一段丢线
    dif_arr = np.round(10.0 * np.sin(t_arr * 3.0))
    out_arr = np.clip(20.0 * np.sin(t_arr * 3.0), -50, 50)
    lost_arr = (mask_arr == 0).astype(float)

    series = {
        "t_s": t_arr, "speed_rev_s": speed_arr, "lat_err_mm": lat_arr,
        "head_err_deg": head_arr, "sensor_mask": mask_arr, "dif_pwm": dif_arr,
        "track_out": out_arr, "speed_target_rev_s": speed_arr, "lost": lost_arr,
    }
    res = compute_metrics(series, {"completed": True, "stop_calls": 0})
    print("自检 metrics:", res)
    assert set(METRIC_KEYS) <= set(res.keys()), "指标键缺失"
    assert res["score"] >= 0
    assert isinstance(res["pass"], bool)

    # 全程未动不得抛异常
    dead = {k: np.zeros(n) for k in series}
    res_dead = compute_metrics(dead, {})
    print("自检 未动序列:", res_dead)
    assert res_dead["pass"] is False and res_dead["score"] > 50
    print("[OK] metrics.py 自检通过")
