"""
scenarios.py — 循迹仿真测试场景库。

每个场景给出赛道几何（segments，与 track.build_track 一致）和车辆初始位姿、速度指令。
坐标：x 前、y 右（mm），psi 顺时针（右转）为正（deg）。车辆初始位于 (x0_mm, y0_mm)，航向 psi0_deg。
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional, Tuple


@dataclass
class Scenario:
    name: str
    segments: List[Tuple]                 # ('S', len_mm) / ('A', R_mm, angle_deg 右转为正)
    closed: bool = False
    x0_mm: float = 0.0
    y0_mm: float = 0.0                    # 初始横向偏移（+右）
    psi0_deg: float = 0.0                 # 初始航向误差（+右/顺时针）
    go_speed_rev_s: float = 1.0           # [go,x] 速度指令（转/秒，输出轴）
    delay_s: float = 0.20                 # 上电静止等待后发 go
    t_max_s: float = 16.0
    goal_mm: Optional[float] = None       # 走过多少里程视为完成；None 见 closed / safety
    is_safety_test: bool = False          # 丢线保护测试（不要求完成，检查是否停车）
    description: str = ""

    def total_planned_length(self) -> float:
        total = 0.0
        for seg in self.segments:
            if seg[0] == "S":
                total += float(seg[1])
            elif seg[0] == "A":
                total += abs(float(seg[2])) * 3.141592653589793 / 180.0 * float(seg[1])
        return total


def _arc_len(r_mm: float, deg: float) -> float:
    return abs(deg) * 3.141592653589793 / 180.0 * r_mm


def build_scenarios() -> List[Scenario]:
    S = lambda n: ("S", float(n))
    A = lambda r, a: ("A", float(r), float(a))

    sc: List[Scenario] = []

    # ---------------- 1. 直线初始偏差 / 航向偏差扰动（恢复能力、振荡） ----------------
    sc.append(Scenario(
        name="straight_offset15",
        segments=[S(1800)],
        y0_mm=15.0, psi0_deg=0.0, go_speed_rev_s=1.0, t_max_s=10.0, goal_mm=1100.0,
        description="直线，初始右偏 15mm（约 1 个路间距），1.0 转/秒",
    ))
    sc.append(Scenario(
        name="straight_angle8",
        segments=[S(1800)],
        y0_mm=0.0, psi0_deg=8.0, go_speed_rev_s=1.0, t_max_s=10.0, goal_mm=1100.0,
        description="直线，初始航向右偏 8°，1.0 转/秒",
    ))
    sc.append(Scenario(
        name="straight_left10_psi-10",
        segments=[S(1800)],
        y0_mm=-10.0, psi0_deg=-10.0, go_speed_rev_s=1.0, t_max_s=10.0, goal_mm=1100.0,
        description="直线，初始左偏 10mm + 左偏航 10°（左侧对称性检查）",
    ))

    # ---------------- 2. 右转圆弧：半径 800 / 500 / 350 ----------------
    sc.append(Scenario(
        name="arc_R800_90",
        segments=[S(250), A(800, 90), S(500)],
        go_speed_rev_s=1.0, t_max_s=16.0,
        goal_mm=250 + _arc_len(800, 90) + 150,
        description="右转 90° 圆弧 R=800mm，1.0 转/秒（需偏航 14.6°/s）",
    ))
    sc.append(Scenario(
        name="arc_R500_90",
        segments=[S(250), A(500, 90), S(450)],
        go_speed_rev_s=1.0, t_max_s=16.0,
        goal_mm=250 + _arc_len(500, 90) + 120,
        description="右转 90° 圆弧 R=500mm，1.0 转/秒（需偏航 23.4°/s）",
    ))
    sc.append(Scenario(
        name="arc_R350_90",
        segments=[S(250), A(350, 90), S(400)],
        go_speed_rev_s=1.0, t_max_s=16.0,
        goal_mm=250 + _arc_len(350, 90) + 100,
        description="右转 90° 圆弧 R=350mm，1.0 转/秒（需偏航 33.4°/s，压力测试）",
    ))

    # ---------------- 3. S 弯（右 60° + 左 60°，R=600） ----------------
    sc.append(Scenario(
        name="s_curve_R600_60",
        segments=[S(250), A(600, 60), A(600, -60), S(350)],
        go_speed_rev_s=1.0, t_max_s=18.0,
        goal_mm=250 + _arc_len(600, 60) + _arc_len(600, 60) + 120,
        description="S 弯：右 60° + 左 60°，R=600mm，1.0 转/秒",
    ))

    # ---------------- 4. 直角弯（小半径 20mm 近似尖角） ----------------
    sc.append(Scenario(
        name="corner90_R20",
        segments=[S(450), A(20, 90), S(500)],
        go_speed_rev_s=1.0, t_max_s=14.0,
        goal_mm=450 + _arc_len(20, 90) + 100,
        description="直角弯（R=20mm 近似尖角）压力测试，1.0 转/秒",
    ))

    # ---------------- 5. 闭合椭圆：长时间稳态（看极限环/累计丢线） ----------------
    sc.append(Scenario(
        name="oval_R600_closed",
        segments=[S(700), A(600, 180), S(700), A(600, -180)],
        closed=True, go_speed_rev_s=1.0, t_max_s=22.0, goal_mm=None,
        description="闭合跑道（700 直线 + R600 半圆 ×2），1.0 转/秒 持续 22s",
    ))

    # ---------------- 6. 丢线保护：线在 600mm 处结束 ----------------
    sc.append(Scenario(
        name="lost_end",
        segments=[S(600)],
        go_speed_rev_s=1.0, delay_s=0.20, t_max_s=7.0, goal_mm=None,
        is_safety_test=True,
        description="赛道 600mm 处断线：检查 300ms 丢线判定 → Control_StopMove 受控停车",
    ))

    # ---------------- 7. 高速压力（1.5 转/秒，固件 TRACK_SPEED_MAX） ----------------
    sc.append(Scenario(
        name="arc_R500_go1.5",
        segments=[S(250), A(500, 90), S(450)],
        go_speed_rev_s=1.5, t_max_s=14.0,
        goal_mm=250 + _arc_len(500, 90) + 120,
        description="R=500mm 圆弧 + 1.5 转/秒（固件速度上限，需偏航 35.1°/s）",
    ))
    sc.append(Scenario(
        name="straight_offset15_go1.5",
        segments=[S(2000)],
        y0_mm=15.0, go_speed_rev_s=1.5, t_max_s=10.0, goal_mm=1400.0,
        description="直线初始右偏 15mm，1.5 转/秒",
    ))

    return sc


SCENARIOS = {s.name: s for s in build_scenarios()}


def get_scenario(name: str) -> Scenario:
    return SCENARIOS[name]


def scenario_names(include_safety: bool = True) -> List[str]:
    return [s.name for s in build_scenarios() if include_safety or not s.is_safety_test]


if __name__ == "__main__":
    for s in build_scenarios():
        print(f"{s.name:26s} len={s.total_planned_length():7.1f}mm goal={s.goal_mm} tmax={s.t_max_s} :: {s.description}")
