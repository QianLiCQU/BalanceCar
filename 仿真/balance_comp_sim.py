#!/usr/bin/env python3
"""
BalanceCar v2.4 物理/控制对比仿真（只读工程，不写 App/Core）。

模型目的
--------
用单轴倒立摆 + 静摩擦/死区 + 50ms/10ms 离散控制 + 执行器饱和的“代表模型”，
比较 v2.4 现状与以下补偿方案：
  base  : v2.4 原始逻辑（速度环纯 P，刹车 EMA，Control_StopMove 立即把 Target 清零）
  trim  : + 慢速自适应配平偏置（速度积分 -> 角度零点微调，带限幅/限速/抗饱和）
  stop  : + 受控减速斜坡 + 刹车方向判定（用实际速度方向抑制反向滞后）+ 停止复位 EMA
  hold  : + 位置保持（odometer P 环，仅在无驱动命令/停稳后介入）
  combo : trim + stop + hold

重要说明
--------
工程源码没有质量/惯量/电机 K_e/K_t；下面的 plant 参数是为了复现 v2.4 的
“站立可稳、重心偏置会漂/放大、低速 go->stop 会回摆”趋势而选的**代表参数**，
不是实物辨识结果。上车须按文档里的标定实验替换：
  L   : 等效质心高度 (m)
  Ku  : 零速时每 1% PWM 对应的底盘加速度 (m/s^2/%)
  Ke  : 反电动势/速度阻尼 (1/s)
  cth : 车身等效阻尼 (1/s)
  dead: PWM 死区 (%)（静摩擦等效）
  slip: 牵引系数（1=无打滑，0.85=约 15% 轻微打滑）
"""
from __future__ import annotations

import argparse
import math
import random
import sys
from dataclasses import dataclass
from pathlib import Path

G = 9.80665
WHEEL_D = 0.065
CIRC = math.pi * WHEEL_D          # 0.2042035 m
COUNTS_PER_REV = 13.0 * 4.0 * 20.0  # 1040

# 控制器参数（来自 App/app_config.h v2.4）
AKP = 8.0
AKD = 7.0
AOFF = 3.0
AOUT_MAX = 100.0
PWM_MAX = 70.0                    # PWM_LIMIT_TEST
SKP = 2.0
SPEED_KD_SIM = 0.0               # 可选：速度环阻尼，deg per (rev/s per 50ms 差分)
SBRAKE_DB = 0.3
SBRAKE_KP = 3.0
SOUT_MAX = 6.0
RAMP = 0.05                       # rev/s per 50ms
KICK_DEG = 1.5
KICK_DONE = 0.15
KICK_TIMEOUT = 20

# 拟议补偿参数（写入 app_config.h 的候选宏）
TRIM_KI = 0.05                    # deg / (rev/s) / 50ms 采样
TRIM_RATE_DEG_S = 0.3             # trim 最大变化率（0.015 deg/50ms）
TRIM_MAX_DEG = 2.5                # trim 限幅（约可补 2.5° 重心偏置）
TRIM_DEADBAND = 0.08              # rev/s，|速度误差| 小于此值不更新 trim
TRIM_TARGET_MAX = 10.0             # rev/s（置大=不按位置保持目标冻结；保持/trim耦合另测）
TRIM_WINDOW_S = 0.0               # s；0=连续慢自整定（仅台架验证用）；>0=静态creep限时窗口
ANGLE_JUMP_DEG = 5.0              # 严重跳变阈值：5°/10ms=500°/s（正常晃动不触发）
TRIM_FREEZE_SAMPLES = 5           # 每跳变冻结 5 个 10ms 采样（50ms）
STOP_RAMP = 0.05                  # rev/s per 50ms，受控减速斜坡
HOLD_KP = 0.5                     # (rev/s)/m，位置环 P
HOLD_VMAX = 0.15                  # rev/s，位置环速度限幅


def sat(x, lo, hi):
    return max(lo, min(hi, x))


@dataclass
class Plant:
    L: float = 0.05        # m，等效质心高度（代表值）
    Ku: float = 0.05       # m/s^2 per % duty（代表值）
    Ke: float = 4.0        # 1/s，反电动势/滚动阻尼
    cth: float = 4.0       # 1/s，车身等效阻尼
    dead: float = 2.5      # % PWM 静摩擦死区
    slip: float = 1.0      # 牵引系数：轻微打滑可设 0.85


@dataclass
class Scheme:
    trim: bool = False
    stop: bool = False
    hold: bool = False
    brake_dir: bool = False
    reset_filter: bool = False
    imu_gate: bool = False   # 对 IMU 跳变/振动/大角速度冻结 trim


SCHEMES = {
    "base":  Scheme(),
    "trim":  Scheme(trim=True, imu_gate=True),
    "trim_nogate": Scheme(trim=True, imu_gate=False),
    "stop":  Scheme(stop=True, brake_dir=True, reset_filter=True),
    "hold":  Scheme(hold=True),
    "combo": Scheme(trim=True, stop=True, hold=True, brake_dir=True,
                    reset_filter=True, imu_gate=True),
}


def simulate(
    scheme_name: str,
    *,
    T: float = 40.0,
    bias_deg: float = 0.0,
    bias_step: tuple | None = None,   # (time_s, delta_deg) 重心/配平偏置阶跃
    go_speed: float = 0.0,
    go_start: float = 1.0,
    stop_time: float | None = None,
    plant: Plant | None = None,
    imu_bias_step: tuple | None = None,  # (time_s, delta_deg) 角度测量偏置阶跃
    imu_noise_amp: float = 0.0,          # deg, 10ms 高频交替噪声幅值
    imu_spike: tuple | None = None,      # (time_s, deg) 单次读数跳变
    seed: int = 12345,
):
    """1ms 积分 plant，10ms 角度环，50ms 速度环。返回指标字典。"""
    plant = plant or Plant()
    scheme = SCHEMES[scheme_name]
    dt = 0.001
    # plant states
    th = math.radians(0.05)   # 初始小扰动，deg->rad
    om = 0.0
    v = 0.0                   # m/s
    x = 0.0                   # m

    # controller states
    angle_target = 0.0        # deg, SpeedPID.Out (+trim)
    angle_prev = 0.0          # deg, 上一次 Angle（PID Kd 用）
    speed_filt = 0.0          # rev/s, 刹车用 EMA
    cmd = 0.0                 # s_speedCmd rev/s
    speed_target = 0.0        # SpeedPID.Target rev/s
    trim = 0.0                # deg
    kick = 0
    kick_ticks = 0
    cmd_last = 0.0
    vrev_prev = 0.0
    hold_latched = False
    x_ref = 0.0
    stop_time_actual = None
    x_at_stop = None
    min_x_after_stop = None
    max_angle = 0.0
    max_speed = 0.0
    x_min = 0.0
    x_max = 0.0
    fell = False
    stop_first_seen = False
    rng = random.Random(seed)
    last_meas = math.degrees(th)
    freeze_ticks = 0
    trim_min_late = 1e9
    trim_max_late = -1e9

    # 100Hz/20Hz 事件对齐；用 step 判断
    for step in range(int(T / dt)):
        t = step * dt
        bias = bias_deg
        if bias_step is not None and t >= bias_step[0]:
            bias += bias_step[1]

        # 蓝牙命令：go 在 [go_start, stop_time) 持续；stop 事件立即置 0
        if stop_time is not None:
            if t >= go_start and t < stop_time:
                cmd = go_speed
            else:
                cmd = 0.0
        else:
            cmd = 0.0

        # stop 事件（模拟 Control_StopMove）
        if stop_time is not None and abs(t - stop_time) < dt / 2:
            cmd = 0.0
            stop_time_actual = t
            x_at_stop = x
            if scheme.reset_filter:
                speed_filt = 0.0
                kick = 0
                kick_ticks = 0
                cmd_last = 0.0
            if not scheme.stop:
                # v2.4 Control_StopMove: Target=0 直接写入，绕过斜坡
                speed_target = 0.0

        # ---- 角度环 10ms ----
        if step % 10 == 0:
            # 理想角度 + 可选 IMU 偏置/噪声/跳变
            th_meas = math.degrees(th)
            if imu_bias_step is not None and t >= imu_bias_step[0]:
                th_meas += imu_bias_step[1]
            if imu_noise_amp > 0.0:
                th_meas += rng.uniform(-imu_noise_amp, imu_noise_amp)
            if imu_spike is not None and abs(t - imu_spike[0]) < 0.005:
                th_meas += imu_spike[1]
            d_meas = th_meas - last_meas
            last_meas = th_meas
            if scheme.imu_gate:
                if abs(d_meas) > ANGLE_JUMP_DEG:
                    freeze_ticks = TRIM_FREEZE_SAMPLES
                elif freeze_ticks > 0:
                    freeze_ticks -= 1
            else:
                freeze_ticks = 0
            err = angle_target - th_meas
            d = th_meas - angle_prev
            out = AKP * err - AKD * d
            if out > 0:
                out += AOFF
            elif out < 0:
                out -= AOFF
            out = sat(out, -AOUT_MAX, AOUT_MAX)
            angle_prev = th_meas
            pwm = sat(float(int(-out)), -PWM_MAX, PWM_MAX)
            if abs(pwm) > plant.dead:
                ueff = math.copysign(abs(pwm) - plant.dead, pwm)
            else:
                ueff = 0.0
            a_cmd = plant.Ku * plant.slip * ueff - plant.Ke * v
        # ---- 1ms plant 积分 ----
        thdd = ((G / plant.L) * math.sin(th + math.radians(bias))
                - (a_cmd / plant.L) * math.cos(th) - plant.cth * om)
        om += thdd * dt
        th += om * dt
        v += a_cmd * dt
        x += v * dt

        if abs(math.degrees(th)) > 50.0:
            fell = True
            break
        max_angle = max(max_angle, abs(math.degrees(th)))
        max_speed = max(max_speed, abs(v / CIRC))
        x_min = min(x_min, x)
        x_max = max(x_max, x)
        if stop_time_actual is not None and t >= stop_time_actual:
            if min_x_after_stop is None:
                min_x_after_stop = x
            else:
                min_x_after_stop = min(min_x_after_stop, x)

        # ---- 速度环 50ms ----
        if step % 50 == 0:
            vrev = v / CIRC
            # 位置保持（仅无驱动且停稳/站立；有 go 时禁用）
            hold_on = False
            if scheme.hold and cmd == 0.0:
                if stop_time is None:
                    # 站立：围绕上电位置 0 保持
                    hold_on = True
                    x_hold = 0.0
                else:
                    # stop 后：等速度降到阈值，再把当前点锁为保持点
                    if not hold_latched and abs(vrev) < 0.05 and abs(speed_target) < 0.05:
                        x_ref = x
                        hold_latched = True
                    hold_on = hold_latched
                    x_hold = x_ref
                if hold_on:
                    speed_target = sat(-HOLD_KP * (x - x_hold), -HOLD_VMAX, HOLD_VMAX)
            if not hold_on:
                if scheme.stop and stop_time_actual is not None:
                    ramp = STOP_RAMP
                else:
                    ramp = RAMP
                if speed_target < cmd:
                    speed_target = min(cmd, speed_target + ramp)
                elif speed_target > cmd:
                    speed_target = max(cmd, speed_target - ramp)

            e_raw = speed_target - vrev
            out_pid = SKP * e_raw - SPEED_KD_SIM * (vrev - vrev_prev)
            vrev_prev = vrev
            speed_filt = 0.6 * speed_filt + 0.4 * vrev
            e_f = speed_target - speed_filt
            if abs(e_f) > SBRAKE_DB:
                # 原 v2.4: 不管实际速度方向，只要 |e_f|>DB 就加；
                # 新 stop/combo: 仅当刹车项与实际速度方向相反时才加（e_f*vrev<0）
                allow = True
                if scheme.brake_dir:
                    allow = (e_f * vrev < 0.0)
                if allow:
                    extra = (abs(e_f) - SBRAKE_DB) * SBRAKE_KP
                    out_pid += extra if e_f > 0 else -extra
            out_pid = sat(out_pid, -SOUT_MAX, SOUT_MAX)

            # 起步助推（v2.4：只在前向命令启动时）
            if cmd > 0.05:
                if cmd_last <= 0.05:
                    kick = 1
                    kick_ticks = 0
                if kick:
                    if speed_filt >= KICK_DONE or kick_ticks >= KICK_TIMEOUT:
                        kick = 0
                    else:
                        out_pid = min(SOUT_MAX, out_pid + KICK_DEG)
                        kick_ticks += 1
            else:
                kick = 0
            cmd_last = cmd

            # 慢速自适应配平偏置：仅在无驱动命令、非饱和、误差不过大时更新
            if scheme.trim:
                if (abs(cmd) < 0.05 and abs(out_pid) < 5.7 and abs(e_raw) < 1.0
                        and (not scheme.imu_gate or freeze_ticks == 0)
                        and abs(e_raw) > TRIM_DEADBAND
                        and abs(speed_target) <= TRIM_TARGET_MAX
                        and (TRIM_WINDOW_S <= 0.0 or t < TRIM_WINDOW_S)):
                    dtrim = TRIM_KI * e_raw
                    dtrim = sat(dtrim, -TRIM_RATE_DEG_S * 0.05,
                                TRIM_RATE_DEG_S * 0.05)
                    trim = sat(trim + dtrim, -TRIM_MAX_DEG, TRIM_MAX_DEG)

            if t >= T / 2.0:
                trim_min_late = min(trim_min_late, trim)
                trim_max_late = max(trim_max_late, trim)
            angle_target = sat(out_pid + trim, -SOUT_MAX, SOUT_MAX)

    return {
        "scheme": scheme_name,
        "fell": fell,
        "max_angle_deg": round(max_angle, 2),
        "max_speed_revps": round(max_speed, 3),
        "position_span_m": round(x_max - x_min, 3),
        "final_angle_deg": round(math.degrees(th), 2),
        "final_speed_revps": round(v / CIRC, 3),
        "final_position_m": round(x, 3),
        "trim_deg": round(trim, 2),
        "trim_late_min": round(trim_min_late, 3) if trim_min_late < 1e8 else None,
        "trim_late_max": round(trim_max_late, 3) if trim_max_late > -1e8 else None,
        "x_at_stop_m": None if x_at_stop is None else round(x_at_stop, 3),
        "min_x_after_stop_m": None if min_x_after_stop is None else round(min_x_after_stop, 3),
        "backward_after_stop_m": (None if (x_at_stop is None or min_x_after_stop is None)
                                  else round(x_at_stop - min_x_after_stop, 3)),
    }


def md_table(headers, rows):
    s = "| " + " | ".join(headers) + " |\n"
    s += "|" + "|".join(["---"] * len(headers)) + "|\n"
    for row in rows:
        s += "| " + " | ".join(str(c) for c in row) + " |\n"
    return s


def main():
    global TRIM_WINDOW_S, TRIM_RATE_DEG_S
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(Path(__file__).with_name("结果汇总.md")))
    args = ap.parse_args()

    out = []
    out.append("# BalanceCar v2.4 补偿方案仿真结果\n")
    out.append("> 由 `仿真/balance_comp_sim.py` 生成。plant 为代表性参数（见脚本头部），非实车辨识结果。\n")
    out.append("## 0. 代表 plant 参数\n")
    out.append(f"- g={G}, L={Plant.L}m, Ku={Plant.Ku} m/s²/%, Ke={Plant.Ke} 1/s, cth={Plant.cth} 1/s, dead={Plant.dead}%, slip={Plant.slip}")
    out.append(f"- 轮径 {WHEEL_D}m，周长 {CIRC:.6f}m，编码器 {COUNTS_PER_REV:.0f} counts/轮圈")
    out.append(f"- 角度环 Kp={AKP}/deg, Kd={AKD}/10ms, Offset={AOFF}%; 速度环 Kp={SKP}°/rev/s, 制动 DB={SBRAKE_DB}, Kb={SBRAKE_KP}, 限幅±{SOUT_MAX}°")
    out.append(f"- 拟议：trim Ki={TRIM_KI}/sample, rate≤{TRIM_RATE_DEG_S}°/s, ±{TRIM_MAX_DEG}°；stop ramp={STOP_RAMP}/50ms；hold Kp={HOLD_KP}(rev/s)/m, Vmax={HOLD_VMAX}rev/s\n")

    # 1) 站立，固定重心偏置
    out.append("## 1. 站立：固定重心偏置 ±1°/±2°（60s）\n")
    rows = []
    for bias in (-2.0, -1.0, 1.0, 2.0):
        for name in ("base", "trim", "hold", "combo"):
            r = simulate(name, T=60, bias_deg=bias)
            rows.append([name, f"{bias:+.0f}°", r["fell"], r["max_angle_deg"],
                         r["max_speed_revps"], r["position_span_m"],
                         r["final_speed_revps"], r["trim_deg"]])
    out.append(md_table(["方案", "bias", "摔倒", "max|θ|°", "max|v|rev/s", "位置跨度m", "末速rev/s", "trim°"], rows))

    # 2) 重心滑动（0 -> +1.5° at t=10s）
    out.append("\n## 2. 重心滑动：0 → +1.5°（t=10s，60s）\n")
    rows = []
    for name in ("base", "trim", "hold", "combo"):
        r = simulate(name, T=60, bias_step=(10.0, 1.5))
        rows.append([name, r["fell"], r["max_angle_deg"], r["position_span_m"],
                     r["final_speed_revps"], r["trim_deg"]])
    out.append(md_table(["方案", "摔倒", "max|θ|°", "位置跨度m", "末速rev/s", "trim°"], rows))

    # 3) go->stop，bias=-1°（模拟重心偏置导致 stop 后向后漂）
    out.append("\n## 3. go(+0.5 rev/s, 1~5s) → stop，bias=-1°（20s）\n")
    rows = []
    for name in ("base", "stop", "trim", "hold", "combo"):
        r = simulate(name, T=20, bias_deg=-1.0, go_speed=0.5, go_start=1.0, stop_time=5.0)
        rows.append([name, r["fell"], r["max_angle_deg"], r["x_at_stop_m"],
                     r["min_x_after_stop_m"], r["backward_after_stop_m"],
                     r["final_speed_revps"], r["final_position_m"]])
    out.append(md_table(["方案", "摔倒", "max|θ|°", "stop时x_m", "stop后最小x_m", "后退距离m", "末速rev/s", "末位置m"], rows))

    # 4) 鲁棒性：dead/slip 变化下 combo 与 base
    out.append("\n## 4. 鲁棒性扫描（固定 bias=±1°、dead、slip；60s 站立）\n")
    rows = []
    for dead, slip in ((2.5, 1.0), (3.0, 1.0), (2.5, 0.85), (3.0, 0.85)):
        for bias in (-1.0, 1.0):
            for name in ("base", "combo"):
                r = simulate(name, T=60, bias_deg=bias, plant=Plant(dead=dead, slip=slip))
                rows.append([name, f"{bias:+.0f}°", dead, slip, r["fell"],
                             r["max_angle_deg"], r["position_span_m"], r["final_speed_revps"]])
    out.append(md_table(["方案", "bias", "dead%", "slip", "摔倒", "max|θ|°", "位置跨度m", "末速rev/s"], rows))

    out.append("\n### 4b. 最坏组合：bias=±2° + dead=3% + slip=0.85（60s 站立）\n")
    rows = []
    for bias in (-2.0, 2.0):
        for name in ("base", "combo"):
            r = simulate(name, T=60, bias_deg=bias, plant=Plant(dead=3.0, slip=0.85))
            rows.append([name, f"{bias:+.0f}°", r["fell"], r["max_angle_deg"],
                         r["position_span_m"], r["final_speed_revps"], r["trim_deg"]])
    out.append(md_table(["方案", "bias", "摔倒", "max|θ|°", "位置跨度m", "末速rev/s", "trim°"], rows))

    out.append("\n## 5. IMU 松动/偏置/噪声/跳变（无重心偏置，bias=0°；60s 站立）\n")
    out.append("> `trim_nogate` 会把 IMU 读数异常也当成重心偏置学习；`combo` 含跳变/振动冻结门。\n")
    rows = []
    for scen_name, kw in (
        ("IMU角度偏置阶跃 0→+1.5° @10s", dict(imu_bias_step=(10.0, 1.5))),
        ("IMU高频噪声 ±0.5° @100Hz", dict(imu_noise_amp=0.5)),
        ("IMU严重跳变 +8° @15s", dict(imu_spike=(15.0, 8.0))),
    ):
        for name in ("base", "trim_nogate", "combo"):
            r = simulate(name, T=60, bias_deg=0.0, **kw)
            rows.append([scen_name, name, r["fell"], r["max_angle_deg"],
                         r["position_span_m"], r["final_speed_revps"], r["trim_deg"]])
    out.append(md_table(["IMU情景", "方案", "摔倒", "max|θ|°", "位置跨度m", "末速rev/s", "trim°"], rows))

    # 5b) 限时自整定（只消启动时的静态 creep，20s 后冻结）
    out.append("\n## 5b. 限时自整定（TRIM_WINDOW_S=20s，启动 20s 后冻结 trim；combo）\n")
    old_window, old_rate = TRIM_WINDOW_S, TRIM_RATE_DEG_S
    TRIM_WINDOW_S, TRIM_RATE_DEG_S = 20.0, 0.5
    rows = []
    for bias in (-2.0, -1.0, 1.0, 2.0):
        r = simulate("combo", T=120, bias_deg=bias)
        rows.append([f"{bias:+.0f}°", r["fell"], r["max_angle_deg"],
                     r["position_span_m"], r["final_speed_revps"],
                     r["trim_deg"], f'{r["trim_late_min"]}~{r["trim_late_max"]}'])
    r = simulate("combo", T=120, bias_step=(10.0, 1.5))
    rows.append(["0→+1.5° @10s", r["fell"], r["max_angle_deg"],
                 r["position_span_m"], r["final_speed_revps"],
                 r["trim_deg"], f'{r["trim_late_min"]}~{r["trim_late_max"]}'])
    TRIM_WINDOW_S, TRIM_RATE_DEG_S = old_window, old_rate
    out.append(md_table(["bias/场景", "摔倒", "max|θ|°", "位置跨度m", "末速rev/s", "trim°", "后半段trim范围"], rows))
    out.append("\n> 限时自整定：20s 后 trim 冻结，后半段 trim 不再慢摆；±1° 位置跨度约 0.25m，±2° 约 0.62m，滑动约 0.32m；末速仍有小幅残余（代表模型），需配合位置保持/台架再整定。\n")

    text = "\n".join(out) + "\n"
    Path(args.out).write_text(text, encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
