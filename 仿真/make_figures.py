"""
make_figures.py — 从 results/ 的扫描 CSV 生成报告用汇总图（SVG，零第三方依赖）。

  python make_figures.py
"""
from __future__ import annotations

import csv
import os
from collections import defaultdict

import viz
from scenarios import get_scenario
from sim import get_track

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(BASE_DIR, "results")
DETAIL = os.path.join(RES, "detail")
FIGS = os.path.join(RES, "figures")


def _read(path):
    with open(path, "r", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def _write(path, cols, rows):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow(r)


def main():
    os.makedirs(FIGS, exist_ok=True)

    # 1) Kp 通过率柱状（剔除几何受限的直角弯 corner90_R20）
    kp_rows = _read(os.path.join(RES, "sweep_kp.csv"))
    kp_clean = [r for r in kp_rows if r["scenario"] != "corner90_R20"]
    _write(os.path.join(RES, "kp_nocorner.csv"), list(kp_rows[0].keys()), kp_clean)
    viz.plot_robust_bars(os.path.join(RES, "kp_nocorner.csv"), "track_kp", "pass",
                         os.path.join(FIGS, "fig_kp_passrate.svg"),
                         title="Kp 扫描：6 种被控对象变体 × 6 类常规赛道 通过率（不含直角弯）")

    # 2) 速度上限 × Kp 热力图（nominal 变体，6 场景取最差 max|lat|）
    sk = _read(os.path.join(RES, "sweep_speed_kp.csv"))
    agg = defaultdict(list)
    for r in sk:
        if not r["config_id"].endswith("_nominal"):
            continue
        agg[(r["speed_cap_rev_s"], r["track_kp"])].append(float(r["max_abs_lat_mm"]))
    heat = []
    for (spd, kp), vals in agg.items():
        heat.append({"speed_cap_rev_s": spd, "track_kp": kp,
                     "worst_abs_lat_mm": max(vals),
                     "pass_rate": sum(1 for v in vals if v < 35.0) / len(vals)})
    heat_path = os.path.join(RES, "heat_speed_kp_nominal.csv")
    _write(heat_path, ["speed_cap_rev_s", "track_kp", "worst_abs_lat_mm", "pass_rate"], heat)
    viz.plot_sweep_heatmap(heat_path, "track_kp", "speed_cap_rev_s", "worst_abs_lat_mm",
                           os.path.join(FIGS, "fig_speed_kp_heatmap.svg"), agg="max",
                           title="速度上限 × Kp：标称对象 6 场景最差 max|lat| (mm，绿好红差)")

    # 3) 细网格：1.0 rev/s、100ms 下 Kp × Kd 的鲁棒最差 score（6 变体 × 6 场景取 max）
    fine = _read(os.path.join(RES, "sweep_fine.csv"))
    agg2 = defaultdict(list)
    for r in fine:
        if not r["config_id"].startswith("v1.0_kp"):
            continue
        agg2[(r["track_kp"], r["track_kd"])].append(float(r["score"]))
    heat2 = [{"track_kp": kp, "track_kd": kd, "worst_score": max(vals)}
             for (kp, kd), vals in agg2.items()]
    heat2_path = os.path.join(RES, "heat_kp_kd_speed1.csv")
    _write(heat2_path, ["track_kp", "track_kd", "worst_score"], heat2)
    viz.plot_sweep_heatmap(heat2_path, "track_kp", "track_kd", "worst_score",
                           os.path.join(FIGS, "fig_kp_kd_heatmap.svg"), agg="max",
                           title="1.0 转/秒 · 100ms：Kp × Kd 鲁棒最差 score（6 变体×6 场景，绿好红差）")

    # 4) 轨迹图（推荐 vs 基线）叠加赛道中心线
    for tag, scn in [("kp16_kd4__arc_R500_90", "arc_R500_90"),
                     ("baseline_kp4__arc_R500_90", "arc_R500_90"),
                     ("kp16_kd4__straight_offset15", "straight_offset15"),
                     ("baseline_kp4__straight_offset15", "straight_offset15"),
                     ("kp16_kd4__s_curve_R600_60", "s_curve_R600_60"),
                     ("kp16_kd4__oval_R600_closed", "oval_R600_closed")]:
        csv_path = os.path.join(DETAIL, f"{tag}.csv")
        if not os.path.exists(csv_path):
            continue
        tr = get_track(get_scenario(scn))
        viz.plot_track(csv_path, os.path.join(FIGS, f"traj_{tag}.svg"),
                       track_xy=(tr.xs, tr.ys), title=f"轨迹：{tag}")

    # 5) 时间序列对比（直接从 detail CSV 再画一份到 figures，名字更清爽）
    for tag in ["baseline_kp4__arc_R500_90", "kp16_kd4__arc_R500_90",
                "baseline_kp4__straight_offset15", "kp16_kd4__straight_offset15",
                "kp16_kd4__s_curve_R600_60", "kp16_kd4__oval_R600_closed",
                "baseline_kp4__lost_end", "kp16_kd4__lost_end"]:
        csv_path = os.path.join(DETAIL, f"{tag}.csv")
        if os.path.exists(csv_path):
            viz.plot_timeseries(csv_path, os.path.join(FIGS, f"ts_{tag}.svg"),
                                title=f"{tag}")

    print("figures written to", FIGS)
    for fn in sorted(os.listdir(FIGS)):
        print("  ", fn, os.path.getsize(os.path.join(FIGS, fn)))


if __name__ == "__main__":
    main()
