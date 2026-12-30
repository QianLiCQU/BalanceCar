"""
sim.py — 1ms 闭环仿真引擎：把 Track / Plant / Controller / metrics 串起来。

时序（每 1ms 一步，与固件 TIM6 1ms 时基一致）：
  1) 灰度采样：每 sensor.sample_period_ms 由主循环触发一次 Plant.scan → Controller.set_sensor
  2) Controller.tick(1ms, 左右轮速) —— 内部 50ms 速度环 / 100ms 循迹环
  3) Plant.step(1ms, 速度环 Target, DifPWM) —— 前进一阶 + 偏航一阶 + 运动学
  4) 记录（默认每 10ms 一条）并由 metrics.compute_metrics 计算指标
"""
from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np

from params import CtrlParams, PlantParams, SensorParams, default_params
from scenarios import Scenario, get_scenario
from track import Track, build_track
from plant import Plant
from controller import Controller
from metrics import compute_metrics

SERIES_COLS = [
    "t_s", "x_mm", "y_mm", "psi_deg", "lat_err_mm", "head_err_deg",
    "speed_rev_s", "speed_target_rev_s", "omega_dps", "dif_pwm",
    "track_out", "track_error", "sensor_mask", "lost",
]

_TRACK_CACHE: Dict[str, Track] = {}


def get_track(sc: Scenario) -> Track:
    key = sc.name
    if key not in _TRACK_CACHE:
        _TRACK_CACHE[key] = build_track(sc.segments, ds_mm=1.0, closed=sc.closed)
    return _TRACK_CACHE[key]


def _wrap_deg(a: float) -> float:
    while a > 180.0:
        a -= 360.0
    while a < -180.0:
        a += 360.0
    return a


@dataclass
class SimOutput:
    name: str
    series: Dict[str, np.ndarray]
    meta: dict
    metrics: dict


def simulate(
    sc: Scenario,
    ctrl: CtrlParams,
    plant_p: PlantParams,
    sensor_p: SensorParams,
    record_period_ms: int = 10,
) -> SimOutput:
    """跑一个场景，返回时间序列 + meta + 指标。"""
    track = get_track(sc)
    plant = Plant(plant_p, sensor_p, x_mm=sc.x0_mm, y_mm=sc.y0_mm, psi_deg=sc.psi0_deg)
    if not ctrl.track_enabled:
        # 仿真默认按 [line,1] 开启循迹；如调用方明确传 0 则保持关闭（旁路对照）
        pass
    ctrlr = Controller(ctrl)
    if bool(ctrl.track_enabled) != bool(getattr(ctrlr, "track_enabled", ctrl.track_enabled)):
        ctrlr.set_track_enable(bool(ctrl.track_enabled))

    t_max_ms = int(round(sc.t_max_s * 1000.0))
    delay_ms = int(round(sc.delay_s * 1000.0))
    sample_period_ms = max(1.0, float(sensor_p.sample_period_ms))
    rec_every = max(1, int(record_period_ms))

    # 采样与记录用的 locate hint
    scan_hint: Optional[int] = None
    rec_hint: Optional[int] = None
    next_sample_ms = 0.0
    go_sent = False

    # 预分配记录数组
    n_max = t_max_ms // rec_every + 2
    cols = {k: np.zeros(n_max, dtype=np.float64) for k in SERIES_COLS}
    n_rec = 0

    odometer_mm = 0.0
    completed = False
    lost_first_t: Optional[float] = None
    stop_first_t: Optional[float] = None
    prev_stop_calls = 0
    elapsed_ms = t_max_ms

    L_ahead = float(sensor_p.sensor_ahead_mm)

    for k in range(t_max_ms):
        t_ms = k
        t_s = t_ms * 0.001

        # ---- 1) 灰度采样（主循环周期） ----
        if t_ms >= next_sample_ms:
            reading = plant.scan(track, scan_hint)
            scan_hint = reading.idx
            ctrlr.set_sensor(reading.mask, reading.analog, online=True)
            next_sample_ms += sample_period_ms

        # ---- 2) 发 go 指令（只发一次） ----
        if (not go_sent) and t_ms >= delay_ms:
            ctrlr.set_speed_cmd(sc.go_speed_rev_s)
            go_sent = True

        # ---- 3) 控制器 1ms 步进 + 被控对象 1ms 步进 ----
        ctrlr.tick(1, plant.left_speed_rev_s, plant.right_speed_rev_s)
        plant.step(0.001, ctrlr.speed_target, ctrlr.dif_pwm)

        # ---- 4) 监测丢线 / 停车触发时刻 ----
        if lost_first_t is None and ctrlr.mask == 0 and ctrlr.moving and go_sent:
            lost_first_t = t_s
        if ctrlr.stop_calls > prev_stop_calls:
            if stop_first_t is None:
                stop_first_t = t_s
            prev_stop_calls = ctrlr.stop_calls

        # ---- 5) 里程与完成判定 ----
        v_mps = plant.speed_rev_s * math.pi * plant_p.wheel_diameter_mm / 1000.0  # mm/ms 数值 = m/s
        odometer_mm += abs(v_mps) * 1.0  # 1ms 走过的 mm 数 = v_mps(mm/ms) * 1ms

        # ---- 6) 记录 ----
        if t_ms % rec_every == 0:
            psi = plant.psi_rad
            bar_x = plant.x_mm + L_ahead * math.cos(psi)
            bar_y = plant.y_mm + L_ahead * math.sin(psi)
            loc = track.locate(bar_x, bar_y, rec_hint)
            rec_hint = loc.idx
            cols["t_s"][n_rec] = t_s
            cols["x_mm"][n_rec] = plant.x_mm
            cols["y_mm"][n_rec] = plant.y_mm
            cols["psi_deg"][n_rec] = math.degrees(psi)
            cols["lat_err_mm"][n_rec] = loc.lateral_mm
            cols["head_err_deg"][n_rec] = _wrap_deg(math.degrees(psi - loc.heading_rad))
            cols["speed_rev_s"][n_rec] = plant.speed_rev_s
            cols["speed_target_rev_s"][n_rec] = ctrlr.speed_target
            cols["omega_dps"][n_rec] = plant.omega_dps
            cols["dif_pwm"][n_rec] = ctrlr.dif_pwm
            cols["track_out"][n_rec] = ctrlr.track_out
            cols["track_error"][n_rec] = ctrlr.track_error
            cols["sensor_mask"][n_rec] = int(ctrlr.mask)
            cols["lost"][n_rec] = 1.0 if ctrlr.mask == 0 else 0.0
            n_rec += 1

        # ---- 7) 完成判定 ----
        if sc.goal_mm is not None and odometer_mm >= sc.goal_mm:
            completed = True
            elapsed_ms = t_ms + 1
            break
        # 安全测试：已触发停车且曲线基本停稳（速度目标回零）后提前结束
        if sc.is_safety_test and ctrlr.stop_calls > 0 and abs(ctrlr.speed_target) < 0.02 and abs(plant.speed_rev_s) < 0.05:
            elapsed_ms = t_ms + 1
            break

    series = {k: v[:n_rec].copy() for k, v in cols.items()}

    if sc.closed and sc.goal_mm is None and not sc.is_safety_test:
        completed = True

    meta = {
        "name": sc.name,
        "description": sc.description,
        "t_max_s": sc.t_max_s,
        "elapsed_s": elapsed_ms * 0.001,
        "speed_cap_rev_s": ctrl.track_speed_max,
        "track_out_max": ctrl.track_out_max,
        "scenario_total_len_mm": track.total_length_mm,
        "start_delay_s": sc.delay_s,
        "line_width_mm": sensor_p.line_width_mm,
        "stop_calls": int(ctrlr.stop_calls),
        "completed": bool(completed),
        "is_safety_test": bool(sc.is_safety_test),
        "goal_mm": sc.goal_mm,
        "odometer_mm": float(odometer_mm),
        "lost_first_t_s": lost_first_t,
        "stop_first_t_s": stop_first_t,
        "track_enabled": bool(ctrl.track_enabled),
        "error_mode": ctrl.error_mode,
        "go_speed_rev_s": sc.go_speed_rev_s,
    }
    metrics = compute_metrics(series, meta)
    return SimOutput(name=sc.name, series=series, meta=meta, metrics=metrics)


# ---------------------------------------------------------------------------
# 输出工具
# ---------------------------------------------------------------------------

def save_series_csv(series: Dict[str, np.ndarray], path: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    n = len(series["t_s"])
    with open(path, "w", encoding="utf-8", newline="") as f:
        f.write(",".join(SERIES_COLS) + "\n")
        for i in range(n):
            row = []
            for k in SERIES_COLS:
                val = series[k][i]
                if k == "sensor_mask":
                    row.append(f"{int(val)}")
                elif k in ("dif_pwm",):
                    row.append(f"{int(round(val))}")
                else:
                    row.append(f"{val:.4f}")
            f.write(",".join(row) + "\n")


def save_meta_json(meta: dict, path: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=2, default=str)


if __name__ == "__main__":
    c, p, s = default_params()
    c = c.copy(track_enabled=1)
    sc = get_scenario("straight_offset15")
    out = simulate(sc, c, p, s)
    print(sc.name, out.metrics)
