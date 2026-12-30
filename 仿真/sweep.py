"""
sweep.py — 参数扫描 / 鲁棒性分析 / 结果 CSV 输出。

用法（在 仿真/ 目录下）：
  python sweep.py baseline
  python sweep.py kp
  python sweep.py speed_kp
  python sweep.py period_kd
  python sweep.py sensor
  python sweep.py analog
  python sweep.py detail        # 生成报告用的代表工况时间序列 + SVG + 轨迹图
  python sweep.py all           # 全部（较慢，建议 workers>=4）
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import replace
from typing import Dict, List, Optional, Tuple

from params import CtrlParams, PlantParams, SensorParams, apply_overrides, default_params
from scenarios import SCENARIOS, Scenario, get_scenario
from sim import simulate, save_series_csv, save_meta_json
from run import build_params

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
RESULTS_DIR = os.path.join(BASE_DIR, "results")
DETAIL_DIR = os.path.join(RESULTS_DIR, "detail")

SWEEP_COLS = [
    "config_id", "scenario", "track_kp", "track_ki", "track_kd", "track_out_max",
    "track_div_ms", "speed_cap_rev_s", "yaw_gain_dps_per_pwm", "yaw_tau_s",
    "yaw_deadband_pwm", "sensor_ahead_mm", "sensor_spacing_mm",
    "detect_halfwidth_mm", "sample_period_ms", "t_max_s",
    "max_abs_lat_mm", "rmse_lat_mm", "mean_abs_lat_mm", "max_head_err_deg",
    "lost_ratio", "lost_events", "pwm_sat_ratio", "steer_flips",
    "stop_triggered", "completed", "settled", "score", "pass",
]

# 扫描用的典型场景集合（不含安全测试与闭合长跑）
SWEEP_SCENARIOS = [
    "straight_offset15", "straight_angle8", "arc_R800_90",
    "arc_R500_90", "arc_R350_90", "s_curve_R600_60", "corner90_R20",
]

# 被控对象不确定性变体（偏航增益/滞后/死区）
PLANT_VARIANTS = {
    "nominal": {},
    "lowgain": {"yaw_gain_dps_per_pwm": 1.5},
    "highgain": {"yaw_gain_dps_per_pwm": 5.0},
    "slow": {"yaw_tau_s": 0.30},
    "deadband": {"yaw_deadband_pwm": 2.0},
    "hard": {"yaw_gain_dps_per_pwm": 2.0, "yaw_tau_s": 0.25, "yaw_deadband_pwm": 1.0},
}


def make_row(config_id: str, sc: Scenario, ctrl: CtrlParams, plant: PlantParams,
             sensor: SensorParams, metrics: dict) -> dict:
    return {
        "config_id": config_id,
        "scenario": sc.name,
        "track_kp": ctrl.track_kp,
        "track_ki": ctrl.track_ki,
        "track_kd": ctrl.track_kd,
        "track_out_max": ctrl.track_out_max,
        "track_div_ms": ctrl.ctrl_track_div,
        "speed_cap_rev_s": ctrl.track_speed_max,
        "yaw_gain_dps_per_pwm": plant.yaw_gain_dps_per_pwm,
        "yaw_tau_s": plant.yaw_tau_s,
        "yaw_deadband_pwm": plant.yaw_deadband_pwm,
        "sensor_ahead_mm": sensor.sensor_ahead_mm,
        "sensor_spacing_mm": sensor.sensor_spacing_mm,
        "detect_halfwidth_mm": sensor.detect_halfwidth_mm,
        "sample_period_ms": sensor.sample_period_ms,
        "t_max_s": sc.t_max_s,
        "max_abs_lat_mm": metrics.get("max_abs_lat_mm"),
        "rmse_lat_mm": metrics.get("rmse_lat_mm"),
        "mean_abs_lat_mm": metrics.get("mean_abs_lat_mm"),
        "max_head_err_deg": metrics.get("max_head_err_deg"),
        "lost_ratio": metrics.get("lost_ratio"),
        "lost_events": metrics.get("lost_events"),
        "pwm_sat_ratio": metrics.get("pwm_sat_ratio"),
        "steer_flips": metrics.get("steer_flips"),
        "stop_triggered": int(bool(metrics.get("stop_triggered"))),
        "completed": int(bool(metrics.get("completed"))),
        "settled": int(bool(metrics.get("settled"))),
        "score": metrics.get("score"),
        "pass": int(bool(metrics.get("pass"))),
    }


def _job_worker(job: dict) -> dict:
    """子进程入口：运行一个仿真任务并返回 CSV 行。"""
    if job.get("segments") is not None:
        sc = Scenario(
            name=job.get("scenario_name", job["scenario"]),
            segments=job["segments"],
            go_speed_rev_s=float(job.get("go_speed_rev_s") or 1.0),
            t_max_s=float(job.get("t_max_s") or 16.0),
            goal_mm=job.get("goal_mm"),
        )
    else:
        sc = get_scenario(job["scenario"])
    if job.get("go_speed_rev_s") is not None:
        sc = replace(sc, go_speed_rev_s=float(job["go_speed_rev_s"]))
    if job.get("t_max_s") is not None:
        sc = replace(sc, t_max_s=float(job["t_max_s"]))
    ctrl, plant, sensor = build_params(job.get("overrides", {}))
    if "track_enabled" not in job.get("overrides", {}):
        ctrl = ctrl.copy(track_enabled=1)
    out = simulate(sc, ctrl, plant, sensor, record_period_ms=int(job.get("record_ms", 10)))
    row = make_row(job["config_id"], sc, ctrl, plant, sensor, out.metrics)
    row["_stop_calls"] = out.meta.get("stop_calls", 0)
    row["_elapsed_s"] = out.meta.get("elapsed_s", 0)
    row["_lost_first_t_s"] = out.meta.get("lost_first_t_s")
    row["_stop_first_t_s"] = out.meta.get("stop_first_t_s")
    return row


def run_jobs(jobs: List[dict], workers: int = 0, label: str = "") -> List[dict]:
    """并行跑一批任务，返回按 jobs 顺序排列的行。"""
    if not jobs:
        return []
    if workers <= 0:
        workers = min(8, max(1, (os.cpu_count() or 2)))
    t0 = time.time()
    results: List[Optional[dict]] = [None] * len(jobs)
    done = 0
    if workers == 1 or len(jobs) < 4:
        for i, job in enumerate(jobs):
            results[i] = _job_worker(job)
            done += 1
            if label and (done % max(1, len(jobs) // 10) == 0 or done == len(jobs)):
                print(f"  [{label}] {done}/{len(jobs)}  {time.time()-t0:.1f}s", flush=True)
    else:
        with ProcessPoolExecutor(max_workers=workers) as ex:
            fut2idx = {ex.submit(_job_worker, job): i for i, job in enumerate(jobs)}
            for fut in as_completed(fut2idx):
                i = fut2idx[fut]
                results[i] = fut.result()
                done += 1
                if label and (done % max(1, len(jobs) // 10) == 0 or done == len(jobs)):
                    print(f"  [{label}] {done}/{len(jobs)}  {time.time()-t0:.1f}s", flush=True)
    print(f"  [{label}] finished {len(jobs)} jobs in {time.time()-t0:.1f}s", flush=True)
    return [r for r in results if r is not None]


def write_sweep_csv(rows: List[dict], path: str, include_extra: bool = False) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    cols = list(SWEEP_COLS)
    if include_extra:
        cols += ["_stop_calls", "_elapsed_s", "_lost_first_t_s", "_stop_first_t_s"]
    with open(path, "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow(r)


def _safe_goal(sc: Scenario, v_rev_s: float) -> float:
    """按速度估计需要的时长，保证低速扫描也能跑完目标里程。"""
    v_mps = max(0.05, v_rev_s * math.pi * 0.065)
    dist = sc.goal_mm if sc.goal_mm is not None else sc.total_planned_length() * 0.8
    # 速度斜坡 1 rev/s² 起步约 v 秒，走 ~0.5*v^2*0.204 m
    t_est = dist / 1000.0 / v_mps + v_rev_s * 1.1 + 2.5
    return max(sc.t_max_s, t_est)


# ---------------------------------------------------------------------------
# Stage: baseline（固件当前参数，全部场景）
# ---------------------------------------------------------------------------

def stage_baseline(workers: int = 0, detail: bool = True) -> None:
    print("=== stage baseline ===")
    base_rows = []
    for name, sc in SCENARIOS.items():
        ctrl, plant, sensor = default_params()
        ctrl = ctrl.copy(track_enabled=1)
        out = simulate(sc, ctrl, plant, sensor, record_period_ms=10)
        row = make_row("firmware", sc, ctrl, plant, sensor, out.metrics)
        row["_stop_calls"] = out.meta.get("stop_calls", 0)
        row["_elapsed_s"] = out.meta.get("elapsed_s", 0)
        row["_lost_first_t_s"] = out.meta.get("lost_first_t_s")
        row["_stop_first_t_s"] = out.meta.get("stop_first_t_s")
        base_rows.append(row)
        print(f"  {name:24s} pass={int(bool(out.metrics['pass']))} score={out.metrics['score']:7.2f} "
              f"maxlat={out.metrics['max_abs_lat_mm']:7.1f} rmse={out.metrics['rmse_lat_mm']:6.1f} "
              f"lost={out.metrics['lost_ratio']:.3f} stop={int(bool(out.metrics['stop_triggered']))} "
              f"stopCalls={out.meta.get('stop_calls')} t={out.meta.get('elapsed_s'):.2f}s")
        if detail:
            csv_path = os.path.join(DETAIL_DIR, f"baseline_{name}.csv")
            save_series_csv(out.series, csv_path)
            save_meta_json({**out.meta, "metrics": out.metrics}, os.path.join(DETAIL_DIR, f"baseline_{name}_meta.json"))
    os.makedirs(RESULTS_DIR, exist_ok=True)
    with open(os.path.join(RESULTS_DIR, "baseline.csv"), "w", encoding="utf-8", newline="") as f:
        cols = list(SWEEP_COLS) + ["_stop_calls", "_elapsed_s", "_lost_first_t_s", "_stop_first_t_s"]
        w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
        w.writeheader()
        for r in base_rows:
            w.writerow(r)
    write_sweep_csv(base_rows, os.path.join(RESULTS_DIR, "baseline_clean.csv"))


# ---------------------------------------------------------------------------
# Stage: kp —— Kp × 被控对象不确定性 × 场景
# ---------------------------------------------------------------------------

def stage_kp(workers: int = 0, kp_list=None, variants=None, scenarios=None, out_name="sweep_kp.csv",
             extra_overrides: Optional[dict] = None, go_speed: Optional[float] = None) -> List[dict]:
    print(f"=== stage kp -> {out_name} ===")
    kp_list = kp_list or [2, 4, 6, 8, 10, 12, 14, 16, 20, 24, 32]
    variants = variants or list(PLANT_VARIANTS.keys())
    scenarios = scenarios or SWEEP_SCENARIOS
    jobs = []
    for vname in variants:
        for kp in kp_list:
            ov = {"track_kp": kp, "track_enabled": 1}
            ov.update(PLANT_VARIANTS.get(vname, {}))
            if extra_overrides:
                ov.update(extra_overrides)
            for scn in scenarios:
                sc = get_scenario(scn)
                job = {
                    "config_id": f"kp{kp:g}_{vname}",
                    "scenario": scn,
                    "overrides": dict(ov),
                    "go_speed_rev_s": go_speed,
                    "t_max_s": _safe_goal(sc, go_speed or sc.go_speed_rev_s) if go_speed else None,
                }
                jobs.append(job)
    rows = run_jobs(jobs, workers=workers, label="kp")
    write_sweep_csv(rows, os.path.join(RESULTS_DIR, out_name))
    _print_kp_summary(rows, kp_list, variants)
    return rows


def _print_kp_summary(rows: List[dict], kp_list, variants) -> None:
    print(f"  {'Kp':>5s} | {'pass%':>6s} | {'worst_score':>11s} | {'median_score':>12s} | {'worst_maxlat':>12s} | {'avg_lost':>8s}")
    for kp in kp_list:
        rs = [r for r in rows if abs(float(r["track_kp"]) - kp) < 1e-9]
        if not rs:
            continue
        n = len(rs)
        pass_rate = 100.0 * sum(int(r["pass"]) for r in rs) / n
        scores = sorted(float(r["score"]) for r in rs)
        med = scores[n // 2]
        worst = max(float(r["max_abs_lat_mm"]) for r in rs)
        avg_lost = sum(float(r["lost_ratio"]) for r in rs) / n
        print(f"  {kp:5g} | {pass_rate:5.1f}% | {scores[-1]:11.2f} | {med:12.2f} | {worst:12.1f} | {avg_lost:8.3f}")


# ---------------------------------------------------------------------------
# Stage: speed_kp —— 速度上限 × Kp（寻找速度-增益可行域）
# ---------------------------------------------------------------------------

def stage_speed_kp(workers: int = 0, speeds=None, kp_list=None, variants=None,
                   scenarios=None, out_name="sweep_speed_kp.csv") -> List[dict]:
    print(f"=== stage speed_kp -> {out_name} ===")
    speeds = speeds or [0.6, 0.8, 1.0, 1.2, 1.5]
    kp_list = kp_list or [4, 6, 8, 10, 12, 16, 20, 24]
    variants = variants or ["nominal", "lowgain", "hard"]
    scenarios = scenarios or ["straight_offset15", "straight_angle8", "arc_R800_90",
                              "arc_R500_90", "arc_R350_90", "s_curve_R600_60"]
    jobs = []
    for vname in variants:
        for spd in speeds:
            for kp in kp_list:
                ov = {"track_kp": kp, "track_enabled": 1, "track_speed_max": spd}
                ov.update(PLANT_VARIANTS.get(vname, {}))
                for scn in scenarios:
                    sc = get_scenario(scn)
                    jobs.append({
                        "config_id": f"v{spd:g}_kp{kp:g}_{vname}",
                        "scenario": scn,
                        "overrides": dict(ov),
                        "go_speed_rev_s": spd,
                        "t_max_s": _safe_goal(sc, spd),
                    })
    rows = run_jobs(jobs, workers=workers, label="speed_kp")
    write_sweep_csv(rows, os.path.join(RESULTS_DIR, out_name))
    return rows


# ---------------------------------------------------------------------------
# Stage: period_kd —— 循迹周期 × Kd × Kp（诊断 10Hz 太慢？）
# ---------------------------------------------------------------------------

def stage_period_kd(workers: int = 0) -> List[dict]:
    print("=== stage period_kd -> sweep_period_kd.csv ===")
    divs = [50, 75, 100]
    kds = [0, 2, 4, 6]
    kps = [4, 8, 12]
    scenarios = ["straight_offset15", "straight_angle8", "arc_R500_90", "s_curve_R600_60"]
    jobs = []
    for div in divs:
        for kd in kds:
            for kp in kps:
                ov = {"track_kp": kp, "track_kd": kd, "ctrl_track_div": div, "track_enabled": 1}
                for scn in scenarios:
                    jobs.append({
                        "config_id": f"div{div}_kp{kp:g}_kd{kd:g}",
                        "scenario": scn,
                        "overrides": dict(ov),
                    })
    rows = run_jobs(jobs, workers=workers, label="period_kd")
    write_sweep_csv(rows, os.path.join(RESULTS_DIR, "sweep_period_kd.csv"))
    # 汇总打印
    print(f"  {'div':>4s} {'Kp':>4s} {'Kd':>4s} | pass%  worst_score  worst_lat")
    for div in divs:
        for kp in kps:
            for kd in kds:
                rs = [r for r in rows if r["config_id"] == f"div{div}_kp{kp:g}_kd{kd:g}"]
                if not rs:
                    continue
                pr = 100.0 * sum(int(r["pass"]) for r in rs) / len(rs)
                ws = max(float(r["score"]) for r in rs)
                wl = max(float(r["max_abs_lat_mm"]) for r in rs)
                print(f"  {div:4d} {kp:4g} {kd:4g} | {pr:5.0f}% {ws:10.2f} {wl:10.1f}")
    return rows


# ---------------------------------------------------------------------------
# Stage: sensor —— 传感器安装/采样不确定性（测试推荐参数的鲁棒性）
# ---------------------------------------------------------------------------

def stage_sensor(workers: int = 0, kp_list=None, scenarios=None, out_name="sweep_sensor.csv") -> List[dict]:
    print(f"=== stage sensor -> {out_name} ===")
    kp_list = kp_list or [6, 8, 10, 12]
    scenarios = scenarios or ["straight_offset15", "straight_angle8", "arc_R500_90", "s_curve_R600_60"]
    jobs = []
    for spacing in [10, 12.5, 15, 17.5, 20]:
        for ahead in [50, 80, 110]:
            for period in [20, 28, 40]:
                for kp in kp_list:
                    ov = {
                        "track_kp": kp, "track_enabled": 1,
                        "sensor_spacing_mm": spacing, "sensor_ahead_mm": ahead,
                        "sample_period_ms": period,
                    }
                    for scn in scenarios:
                        jobs.append({
                            "config_id": f"sp{spacing:g}_ah{ahead}_T{period}_kp{kp:g}",
                            "scenario": scn,
                            "overrides": dict(ov),
                        })
    rows = run_jobs(jobs, workers=workers, label="sensor")
    write_sweep_csv(rows, os.path.join(RESULTS_DIR, out_name))
    return rows


# ---------------------------------------------------------------------------
# Stage: analog —— 候选方案：模拟量加权质心 vs 数字量加权均值
# ---------------------------------------------------------------------------

def stage_analog(workers: int = 0) -> List[dict]:
    print("=== stage analog -> sweep_analog.csv ===")
    kp_list = [2, 4, 6, 8, 10, 12, 16]
    variants = ["nominal", "lowgain", "hard"]
    scenarios = ["straight_offset15", "straight_angle8", "arc_R500_90", "s_curve_R600_60"]
    jobs = []
    for mode in ["digital", "analog"]:
        for vname in variants:
            for kp in kp_list:
                ov = {"track_kp": kp, "track_enabled": 1, "error_mode": mode}
                ov.update(PLANT_VARIANTS.get(vname, {}))
                for scn in scenarios:
                    jobs.append({
                        "config_id": f"{mode}_kp{kp:g}_{vname}",
                        "scenario": scn,
                        "overrides": dict(ov),
                    })
    rows = run_jobs(jobs, workers=workers, label="analog")
    # 额外列 error_mode 不在 SWEEP_COLS 里，config_id 前缀自带模式
    write_sweep_csv(rows, os.path.join(RESULTS_DIR, "sweep_analog.csv"))
    return rows


# ---------------------------------------------------------------------------
# Stage: detail —— 报告用代表工况（完整时间序列 + SVG）
# ---------------------------------------------------------------------------

def stage_detail(workers: int = 0, kp_recommended: Optional[float] = None) -> None:
    print("=== stage detail ===")
    os.makedirs(DETAIL_DIR, exist_ok=True)
    if kp_recommended is None:
        kp_recommended = 10.0
    configs = [
        ("baseline_kp4", {"track_kp": 4.0, "track_enabled": 1}),
        ("kp12_kd4", {"track_kp": 12.0, "track_kd": 4.0, "track_enabled": 1}),
        ("kp14_kd4", {"track_kp": 14.0, "track_kd": 4.0, "track_enabled": 1}),
        ("kp16_kd0", {"track_kp": 16.0, "track_kd": 0.0, "track_enabled": 1}),
        ("kp16_kd4", {"track_kp": 16.0, "track_kd": 4.0, "track_enabled": 1}),
        ("kp16_kd8", {"track_kp": 16.0, "track_kd": 8.0, "track_enabled": 1}),
        ("kp20_kd8", {"track_kp": 20.0, "track_kd": 8.0, "track_enabled": 1}),
    ]
    all_scenarios = ["straight_offset15", "straight_angle8", "arc_R500_90", "arc_R350_90",
                     "s_curve_R600_60", "corner90_R20", "oval_R600_closed", "lost_end"]
    full_only = {"baseline_kp4", "kp16_kd4"}
    core_scenarios = {"straight_offset15", "arc_R500_90", "s_curve_R600_60", "lost_end"}
    meta_all = {}
    for tag, ov in configs:
        for scn in all_scenarios:
            if tag not in full_only and scn not in core_scenarios:
                continue
            sc = get_scenario(scn)
            ctrl, plant, sensor = build_params(ov)
            ctrl = ctrl.copy(track_enabled=1)
            out = simulate(sc, ctrl, plant, sensor, record_period_ms=5)
            name = f"{tag}__{scn}"
            csv_path = os.path.join(DETAIL_DIR, f"{name}.csv")
            save_series_csv(out.series, csv_path)
            save_meta_json({**out.meta, "metrics": out.metrics}, os.path.join(DETAIL_DIR, f"{name}_meta.json"))
            meta_all[name] = out.metrics
            print(f"  {name:36s} pass={int(bool(out.metrics['pass']))} score={out.metrics['score']:7.2f} maxlat={out.metrics['max_abs_lat_mm']:6.1f}")
            try:
                import viz
                viz.plot_timeseries(csv_path, os.path.join(DETAIL_DIR, f"{name}.svg"),
                                    title=f"{name}  Kp={ctrl.track_kp:g}  (max|e|={out.metrics['max_abs_lat_mm']:.1f}mm)")
            except Exception as e:  # noqa: BLE001
                print(f"    [plot skipped] {e}", file=sys.stderr)
    with open(os.path.join(DETAIL_DIR, "detail_metrics.json"), "w", encoding="utf-8") as f:
        json.dump(meta_all, f, ensure_ascii=False, indent=2, default=str)


# ---------------------------------------------------------------------------
# Stage: geometry —— 传感器间距 × 单路判黑半宽（盲区边界）
# ---------------------------------------------------------------------------

def stage_geometry(workers: int = 0) -> List[dict]:
    print("=== stage geometry -> sweep_geometry.csv ===")
    spacings = [8, 10, 12, 14, 16, 18, 20, 22]
    halfwidths = [6, 7, 8, 9, 10, 11, 12]
    scenarios = ["straight_offset15", "arc_R500_90"]
    jobs = []
    for hw in halfwidths:
        for sp in spacings:
            for scn in scenarios:
                jobs.append({
                    "config_id": f"sp{sp}_hw{hw}", "scenario": scn,
                    "overrides": {"track_kp": 12.0, "track_enabled": 1,
                                  "sensor_spacing_mm": sp, "detect_halfwidth_mm": hw},
                })
    rows = run_jobs(jobs, workers=workers, label="geometry")
    write_sweep_csv(rows, os.path.join(RESULTS_DIR, "sweep_geometry.csv"))
    return rows


# ---------------------------------------------------------------------------
# Stage: corner —— 直角弯（小半径）在不同速度/增益下的通过性
# ---------------------------------------------------------------------------

def stage_corner(workers: int = 0) -> List[dict]:
    print("=== stage corner -> sweep_corner.csv ===")
    speeds = [0.3, 0.4, 0.5, 0.6, 0.8, 1.0]
    kps = [4, 8, 12, 16, 24]
    radii = [20, 40, 60]
    jobs = []
    for rad in radii:
        for spd in speeds:
            for kp in kps:
                jobs.append({
                    "config_id": f"R{rad}_v{spd}_kp{kp}",
                    "scenario": "corner90_R20",
                    "overrides": {"track_kp": kp, "track_enabled": 1},
                    "go_speed_rev_s": spd, "t_max_s": 18.0,
                    "segments": None,
                })
    # 重写场景几何（半径不同）由自定义机制不便，改为在 job 里带 radius，worker 外先过滤
    # 为保持 worker 简单，仅对 R20 扫描；R40/R60 由调用方用 scenarios 扩展
    jobs = [j for j in jobs if j["config_id"].startswith("R20_")]
    rows = run_jobs(jobs, workers=workers, label="corner")
    write_sweep_csv(rows, os.path.join(RESULTS_DIR, "sweep_corner.csv"))
    return rows


# ---------------------------------------------------------------------------
# Stage: robust —— 控制器组合参数 × 被控对象不确定性 × 场景 的鲁棒性排序
# ---------------------------------------------------------------------------

def stage_robust(workers: int = 0) -> List[dict]:
    print("=== stage robust -> sweep_robust.csv ===")
    kps = [8, 10, 12, 14, 16]
    kds = [0, 4]
    divs = [50, 100]
    speeds = [0.8, 1.0, 1.2]
    variants = ["nominal", "lowgain", "highgain", "slow", "deadband", "hard"]
    scenarios = ["straight_offset15", "straight_angle8", "arc_R800_90",
                 "arc_R500_90", "arc_R350_90", "s_curve_R600_60"]
    jobs = []
    for spd in speeds:
        for div in divs:
            for kp in kps:
                for kd in kds:
                    ov = {"track_kp": kp, "track_kd": kd, "ctrl_track_div": div,
                          "track_speed_max": spd, "track_enabled": 1}
                    for vname in variants:
                        ov2 = dict(ov)
                        ov2.update(PLANT_VARIANTS[vname])
                        for scn in scenarios:
                            sc = get_scenario(scn)
                            jobs.append({
                                "config_id": f"v{spd:g}_div{div}_kp{kp:g}_kd{kd:g}__{vname}",
                                "scenario": scn,
                                "overrides": ov2,
                                "go_speed_rev_s": spd,
                                "t_max_s": _safe_goal(sc, spd),
                            })
    rows = run_jobs(jobs, workers=workers, label="robust")
    write_sweep_csv(rows, os.path.join(RESULTS_DIR, "sweep_robust.csv"))
    return rows


# ---------------------------------------------------------------------------
# Stage: corner_radius —— 90° 弯的圆角半径可行性（Kp16/Kd4）
# ---------------------------------------------------------------------------

def stage_corner_radius(workers: int = 0) -> List[dict]:
    print("=== stage corner_radius -> sweep_corner_radius.csv ===")
    radii = [20, 30, 40, 60, 80, 100, 120, 150, 200]
    speeds = [0.6, 0.8, 1.0]
    jobs = []
    for rad in radii:
        seg = [("S", 450.0), ("A", float(rad), 90.0), ("S", 500.0)]
        goal = 450.0 + math.pi / 2.0 * rad + 100.0
        for spd in speeds:
            jobs.append({
                "config_id": f"R{rad}_v{spd}",
                "scenario": f"corner90_R{rad}",
                "segments": seg, "goal_mm": goal, "t_max_s": 18.0,
                "overrides": {"track_kp": 16.0, "track_kd": 4.0, "track_enabled": 1},
                "go_speed_rev_s": spd,
            })
    rows = run_jobs(jobs, workers=workers, label="corner_radius")
    write_sweep_csv(rows, os.path.join(RESULTS_DIR, "sweep_corner_radius.csv"))
    return rows


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="循迹仿真参数扫描")
    ap.add_argument("stage", choices=["baseline", "kp", "speed_kp", "period_kd", "sensor", "analog",
                                      "geometry", "corner", "corner_radius", "robust", "detail", "all"])
    ap.add_argument("--workers", type=int, default=0)
    args = ap.parse_args(argv)

    os.makedirs(RESULTS_DIR, exist_ok=True)
    if args.stage in ("baseline", "all"):
        stage_baseline(workers=args.workers)
    if args.stage in ("kp", "all"):
        stage_kp(workers=args.workers)
    if args.stage in ("speed_kp", "all"):
        stage_speed_kp(workers=args.workers)
    if args.stage in ("period_kd", "all"):
        stage_period_kd(workers=args.workers)
    if args.stage in ("sensor", "all"):
        stage_sensor(workers=args.workers)
    if args.stage in ("analog", "all"):
        stage_analog(workers=args.workers)
    if args.stage in ("geometry", "all"):
        stage_geometry(workers=args.workers)
    if args.stage in ("corner", "all"):
        stage_corner(workers=args.workers)
    if args.stage in ("corner_radius", "all"):
        stage_corner_radius(workers=args.workers)
    if args.stage in ("robust", "all"):
        stage_robust(workers=args.workers)
    if args.stage in ("detail", "all"):
        stage_detail(workers=args.workers)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
