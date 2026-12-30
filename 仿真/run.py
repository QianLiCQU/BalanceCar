"""
run.py — 单场景/全场景运行入口（CLI）。

示例：
  python run.py --scenario all                          # 用固件当前参数跑全部场景，输出到 results/baseline
  python run.py --scenario arc_R500_90 --set track_kp=8 --set yaw_gain_dps_per_pwm=4.5 --plot
  python run.py --scenario straight_offset15 --config my_overrides.json --outdir results/test
  python run.py --list
"""
from __future__ import annotations

import argparse
import json
import os
import sys
from typing import Dict, Tuple

from params import CtrlParams, PlantParams, SensorParams, apply_overrides, default_params, load_json_overrides
from scenarios import SCENARIOS, get_scenario
from sim import simulate, save_series_csv, save_meta_json
from metrics import compute_metrics

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_OUTDIR = os.path.join(BASE_DIR, "results")


def build_params(overrides: Dict) -> Tuple[CtrlParams, PlantParams, SensorParams]:
    """默认值（含 app_config.h）→ 应用覆盖。覆盖键可来自三个 dataclass 任意一个。"""
    ctrl, plant, sensor = default_params()
    if overrides:
        ctrl, _ = apply_overrides(ctrl, overrides)
        plant, _ = apply_overrides(plant, overrides)
        sensor, _ = apply_overrides(sensor, overrides)
    return ctrl, plant, sensor


def parse_set(items) -> Dict:
    out = {}
    for it in items or []:
        if "=" not in it:
            raise SystemExit(f"--set 需要 key=value，收到: {it}")
        k, v = it.split("=", 1)
        out[k.strip()] = v.strip()
    return out


def fmt_metrics(m: dict) -> str:
    keys = ["completed", "pass", "score", "max_abs_lat_mm", "rmse_lat_mm", "max_head_err_deg",
            "lost_ratio", "lost_events", "pwm_sat_ratio", "steer_flips", "stop_triggered", "settled"]
    parts = []
    for k in keys:
        v = m.get(k)
        if isinstance(v, float):
            parts.append(f"{k}={v:.2f}")
        else:
            parts.append(f"{k}={v}")
    return "  ".join(parts)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="BalanceCar 循迹物理仿真 · 单场景运行")
    ap.add_argument("--scenario", default="all", help="场景名或 all")
    ap.add_argument("--list", action="store_true", help="列出全部场景")
    ap.add_argument("--set", action="append", default=[], help="覆盖参数 key=value，可多次")
    ap.add_argument("--config", default=None, help="JSON 覆盖文件")
    ap.add_argument("--outdir", default=os.path.join(DEFAULT_OUTDIR, "runs"))
    ap.add_argument("--tag", default="run", help="输出文件名前缀")
    ap.add_argument("--record-ms", type=int, default=10, help="记录间隔 ms（默认 10）")
    ap.add_argument("--plot", action="store_true", help="为每个场景生成 SVG 图")
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args(argv)

    if args.list:
        for name, sc in SCENARIOS.items():
            print(f"{name:26s} len={sc.total_planned_length():7.1f}mm :: {sc.description}")
        return 0

    overrides: Dict = {}
    if args.config:
        overrides.update(load_json_overrides(args.config))
    overrides.update(parse_set(args.set))
    ctrl, plant, sensor = build_params(overrides)
    # 仿真默认 [line,1] 开启循迹；若 overrides 明确给 track_enabled 则尊重
    if "track_enabled" not in overrides:
        ctrl = ctrl.copy(track_enabled=1)

    names = list(SCENARIOS.keys()) if args.scenario == "all" else [args.scenario]
    os.makedirs(args.outdir, exist_ok=True)

    for name in names:
        sc = get_scenario(name)
        out = simulate(sc, ctrl, plant, sensor, record_period_ms=args.record_ms)
        csv_path = os.path.join(args.outdir, f"{args.tag}_{name}.csv")
        meta_path = os.path.join(args.outdir, f"{args.tag}_{name}_meta.json")
        save_series_csv(out.series, csv_path)
        save_meta_json({**out.meta, "metrics": out.metrics,
                        "ctrl": ctrl.__dict__, "plant": plant.__dict__, "sensor": sensor.__dict__}, meta_path)
        if not args.quiet:
            print(f"[{name}] {fmt_metrics(out.metrics)}")
        if args.plot:
            try:
                import viz
                svg_path = os.path.join(args.outdir, f"{args.tag}_{name}.svg")
                viz.plot_timeseries(csv_path, svg_path, title=f"{name}  (Kp={ctrl.track_kp}, sign={ctrl.track_diff_sign})")
            except Exception as e:  # noqa: BLE001
                print(f"  [plot skipped] {e}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
