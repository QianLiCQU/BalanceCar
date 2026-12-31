"""
speed_sim.py — 平衡车纵向匀速控制物理仿真（v2.8.8 起）

目的
----
在真正的两轮倒立摆纵向模型上验证“直行 0.5 转/秒匀速”算法，而不是只看
一个一阶速度滞后环节。模型包含：
  - 车身俯仰倒立摆 + 轮子平动耦合（拉格朗日线性/非线性模型）；
  - 电机 PWM 死区、牵引力限幅、电机一阶滞后、反电动势、滚阻/库仑摩擦；
  - 10ms 互补滤波姿态 + 固件同款角度环 PD+OutOffset+输出限幅；
  - 50ms 编码器量化测速 + 目标斜坡 + 速度环（旧 v2.8.7 / 新 v2.8.8）；
  - 可选坡度、推一下的脉冲扰动、参数不确定性、随机初始倾角/噪声。

用法
----
    python speed_sim.py                 # 运行对比场景 + 随机鲁棒性测试
    python speed_sim.py --no-sweep      # 只跑固定场景
    python speed_sim.py --plot          # 额外生成 PNG 图（需 matplotlib）

设计说明：默认从 App/app_config.h 读取固件参数；旧算法参数（v2.8.7）在脚本中
以 BASELINE_* 常量固定，便于复现对比。
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
from dataclasses import asdict, dataclass, replace, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

ROOT = Path(__file__).resolve().parents[2]  # .../BalanceCar
APP_CONFIG = ROOT / "App" / "app_config.h"
RESULTS_DIR = Path(__file__).resolve().parent / "results"

# ----------------------------- 固件默认常量（与 app_config.h 对齐） -----------------------------
DEFAULTS = {
    "ANGLE_KP": 8.0,
    "ANGLE_KI": 0.0,
    "ANGLE_KD": 7.0,
    "ANGLE_OUT_MAX": 100.0,
    "ANGLE_OUT_OFFSET": 3.0,
    "FALL_ANGLE_LIMIT": 50.0,
    "PWM_LIMIT_TEST": 70.0,
    # 常规站立/手动速度环（v2.8.9 恢复 v2.8.7 稳定参数，旧算法对照使用）
    "SPEED_KP": 2.0,
    "SPEED_KI": 0.0,
    "SPEED_KD": 0.0,
    "SPEED_OUT_MAX": 6.0,
    "SPEED_OUT_MIN": -6.0,
    "SPEED_INT_MAX": 20.0,
    "SPEED_INT_MIN": -20.0,
    "SPEED_INT_LEAK": 0.9,
    "SPEED_BRAKE_DB": 0.3,
    "SPEED_BRAKE_KP": 3.0,
    "SPEED_TARGET_RAMP": 0.05,
    "SPEED_STOP_RAMP": 0.05,
    "SPEED_START_KICK_DEG": 1.5,
    "SPEED_START_KICK_DONE": 0.15,
    "SPEED_START_KICK_TIMEOUT": 20,
    "SPEED_TRIM_OUT_GUARD": 5.7,
    "TRACK_AUTO_SPEED": 0.5,
    # 循迹专用匀速环（v2.8.9，仅循迹开启且行驶时生效；缺失时用这些默认）
    "TRKSPD_KP": 1.0,
    "TRKSPD_KI": 0.04,
    "TRKSPD_EMA_NEW": 0.25,
    "TRKSPD_INT_WARMUP_TICKS": 40.0,
    "TRKSPD_OUT_MAX": 4.0,
    "TRKSPD_OUT_MIN": -4.0,
    "TRKSPD_INT_MAX": 200.0,
    "TRKSPD_INT_MIN": -200.0,
    "TRKSPD_INT_LEAK": 1.0,
    "TRKSPD_INT_DB": 0.02,
    "TRKSPD_INT_RATE": 0.30,
    "TRKSPD_ANGLE_SLEW": 0.20,
    "TRKSPD_TARGET_RAMP": 0.04,
    "TRKSPD_STOP_RAMP": 0.05,
    # 仿真内部保留字段（前馈/积分作用区，固件新环当前不使用）
    "SPEED_CTRL_NEW": 1.0,
    "SPEED_FF_KV": 0.0,
    "SPEED_FF_KA": 0.0,
    "SPEED_INT_ZONE": 99.0,
}

# v2.8.7 旧速度环参数快照（脚本内固定，不受 app_config.h 后续修改影响）
BASELINE_OVERRIDES = {
    "SPEED_CTRL_NEW": 0.0,
    "SPEED_KP": 2.0,
    "SPEED_KI": 0.0,
    "SPEED_KD": 0.0,
    "SPEED_OUT_MAX": 6.0,
    "SPEED_OUT_MIN": -6.0,
    "SPEED_TARGET_RAMP": 0.05,
    "SPEED_STOP_RAMP": 0.05,
    "SPEED_BRAKE_DB": 0.3,
    "SPEED_BRAKE_KP": 3.0,
    "SPEED_START_KICK_DEG": 1.5,
    "SPEED_START_KICK_DONE": 0.15,
    "SPEED_START_KICK_TIMEOUT": 20,
}


def _strip_comments(text: str) -> str:
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    text = re.sub(r"//[^\n]*", "", text)
    return text


def load_firmware_params(path: Path = APP_CONFIG) -> Dict[str, float]:
    """从 app_config.h 读取 #define 数值宏；缺失的用 DEFAULTS。"""
    vals = dict(DEFAULTS)
    if not path.exists():
        return vals
    text = _strip_comments(path.read_text(encoding="utf-8", errors="ignore"))
    for m in re.finditer(r"^\s*#define\s+([A-Z0-9_]+)\s+([^\n]+)$", text, flags=re.M):
        name, raw = m.group(1), m.group(2).strip()
        if name not in vals:
            continue
        # 只取首个数值/括号表达式，如 (0.5f) / (+1) / 1.0f
        raw = raw.split()[0].strip("()")
        raw = raw.rstrip("fFuUlL")
        try:
            vals[name] = float(raw)
        except ValueError:
            pass
    return vals


@dataclass
class PlantParams:
    """两轮平衡车纵向物理参数（SI 单位）。"""
    m_body: float = 0.75          # 车身质量 kg
    m_wheels: float = 0.25        # 轮子+电机转子等效平动质量 kg
    l_com: float = 0.12           # 重心到轮轴高度 m
    i_body: float = 0.020         # 车身绕重心转动惯量 kg*m^2
    wheel_radius: float = 0.0325  # 轮半径 m（65mm 轮径）
    force_per_pwm: float = 0.110  # 每 1 PWM 的轮上牵引力 N（70 PWM ≈ 7.7N，25GA370 1:20 堵转量级）
    deadband_pwm: float = 2.0     # 电机静摩擦/驱动死区 PWM
    back_emf_n_per_mps: float = 0.30  # 反电动势：每 m/s 抵消的牵引力 N
    motor_tau: float = 0.004      # 电机+电流环一阶滞后 s（25GA370 电气/小惯量机械时间常数）
    drag_viscous: float = 0.20    # 粘滞阻力 N/(m/s)
    drag_coulomb: float = 0.025   # 库仑摩擦 N
    pitch_damping: float = 0.010  # 车身俯仰阻尼 N*m/(rad/s)
    slope_deg: float = 0.0        # 坡度（+ 上坡，阻碍前进）
    angle_bias_deg: float = 0.0   # 姿态零点误差（测量角 = 真实角 + bias）
    gyro_bias_dps: float = 0.0
    imu_noise_deg: float = 0.03
    enc_noise_rev_s: float = 0.010
    accel_alpha: float = 0.01     # 互补滤波 alpha（10ms 一次）
    gravity: float = 9.81

    # 派生量
    def derived(self) -> Dict[str, float]:
        m = self.m_body
        ml = m * self.l_com
        m_tot = self.m_wheels + m
        a_eff = self.i_body + m * self.l_com ** 2 - (ml ** 2) / m_tot
        return {
            "m": m,
            "ml": ml,
            "m_tot": m_tot,
            "a_eff": a_eff,
            "mgl": m * self.gravity * self.l_com,
            "circ_m": 2.0 * math.pi * self.wheel_radius,
        }


@dataclass
class SpeedCtrlParams:
    """速度环参数（角度单位为度，速度 rev/s，时间 50ms 拍）。"""
    mode: str = "new"             # "old"=v2.8.7, "new"=v2.8.8
    kp: float = 2.0
    ki: float = 0.0
    kd: float = 0.0
    out_max: float = 6.0
    out_min: float = -6.0
    int_max: float = 20.0
    int_min: float = -20.0
    int_leak: float = 0.995
    brake_db: float = 0.3
    brake_kp: float = 3.0
    target_ramp: float = 0.05
    stop_ramp: float = 0.05
    kick_deg: float = 1.5
    kick_done: float = 0.15
    kick_timeout: int = 20
    # 新算法专用
    ff_kv: float = 0.6            # 前馈：度 / (rev/s)
    ff_ka: float = 0.15           # 前馈：度 / (rev/s^2)
    angle_slew: float = 0.30      # 每 50ms 角度目标最大变化（度）
    int_zone: float = 0.80        # 误差在 ±int_zone 内才积分（大阶跃不猛积）
    int_db: float = 0.02          # 积分死区 rev/s：小误差不积分，防极限环
    int_rate: float = 0.15        # 积分项对误差的限幅 rev/s（大误差也只按此速率积，防积分饱和）
    # 固件角度环/编码器
    angle_kp: float = 8.0
    angle_ki: float = 0.0
    angle_kd: float = 7.0
    angle_out_max: float = 100.0
    angle_out_offset: float = 3.0
    pwm_limit: float = 70.0
    fall_angle_limit: float = 50.0
    enc_counts_per_rev: float = 1040.0  # 13 线 × 4 倍频 × 20 减速比
    speed_dt: float = 0.05
    speed_ema: float = 0.4        # 速度 EMA：新测速权重（固件 0.4 / 旧值 0.6）
    int_warmup_ticks: int = 0     # 起步后前 N 个 50ms 周期不积分（防起步积分饱和）

    @classmethod
    def from_fw(cls, fw: Dict[str, float], mode: str = "new") -> "SpeedCtrlParams":
        d = dict(fw)
        if mode == "old":
            d.update(BASELINE_OVERRIDES)
            return cls(
                mode=mode,
                kp=d["SPEED_KP"], ki=d["SPEED_KI"], kd=d["SPEED_KD"],
                out_max=d["SPEED_OUT_MAX"], out_min=d["SPEED_OUT_MIN"],
                int_max=d["SPEED_INT_MAX"], int_min=d["SPEED_INT_MIN"],
                int_leak=d["SPEED_INT_LEAK"],
                brake_db=d["SPEED_BRAKE_DB"], brake_kp=d["SPEED_BRAKE_KP"],
                target_ramp=d["SPEED_TARGET_RAMP"], stop_ramp=d["SPEED_STOP_RAMP"],
                kick_deg=d["SPEED_START_KICK_DEG"], kick_done=d["SPEED_START_KICK_DONE"],
                kick_timeout=int(d["SPEED_START_KICK_TIMEOUT"]),
                ff_kv=d["SPEED_FF_KV"], ff_ka=d["SPEED_FF_KA"],
                angle_slew=d.get("SPEED_ANGLE_SLEW", 0.20), int_zone=d.get("SPEED_INT_ZONE", 99.0),
                int_db=d.get("SPEED_INT_DB", 0.02), int_rate=d.get("SPEED_INT_RATE", 0.30),
                speed_ema=d.get("SPEED_EMA_NEW", 0.4),
                int_warmup_ticks=int(d.get("SPEED_INT_WARMUP_TICKS", 0)),
                angle_kp=d["ANGLE_KP"], angle_ki=d["ANGLE_KI"], angle_kd=d["ANGLE_KD"],
                angle_out_max=d["ANGLE_OUT_MAX"], angle_out_offset=d["ANGLE_OUT_OFFSET"],
                pwm_limit=d["PWM_LIMIT_TEST"], fall_angle_limit=d["FALL_ANGLE_LIMIT"],
            )
        # v2.8.9：新算法参数来自 TRKSPD_*（仅循迹直行匀速环使用）
        return cls(
            mode=mode,
            kp=d["TRKSPD_KP"], ki=d["TRKSPD_KI"], kd=0.0,
            out_max=d["TRKSPD_OUT_MAX"], out_min=d["TRKSPD_OUT_MIN"],
            int_max=d["TRKSPD_INT_MAX"], int_min=d["TRKSPD_INT_MIN"],
            int_leak=d["TRKSPD_INT_LEAK"],
            brake_db=0.0, brake_kp=0.0,
            target_ramp=d["TRKSPD_TARGET_RAMP"], stop_ramp=d["TRKSPD_STOP_RAMP"],
            kick_deg=0.0, kick_done=0.0, kick_timeout=0,
            ff_kv=0.0, ff_ka=0.0,
            angle_slew=d["TRKSPD_ANGLE_SLEW"], int_zone=99.0,
            int_db=d["TRKSPD_INT_DB"], int_rate=d["TRKSPD_INT_RATE"],
            speed_ema=d["TRKSPD_EMA_NEW"],
            int_warmup_ticks=int(d["TRKSPD_INT_WARMUP_TICKS"]),
            angle_kp=d["ANGLE_KP"], angle_ki=d["ANGLE_KI"], angle_kd=d["ANGLE_KD"],
            angle_out_max=d["ANGLE_OUT_MAX"], angle_out_offset=d["ANGLE_OUT_OFFSET"],
            pwm_limit=d["PWM_LIMIT_TEST"], fall_angle_limit=d["FALL_ANGLE_LIMIT"],
        )


@dataclass
class SimResult:
    t: np.ndarray
    v: np.ndarray                 # 真实输出轴转速 rev/s
    v_meas: np.ndarray            # 50ms 编码器测速 rev/s
    v_target: np.ndarray          # 斜坡后的目标 rev/s
    angle_deg: np.ndarray         # 真实俯仰角（+前倾）
    angle_meas_deg: np.ndarray    # 滤波后测量角
    angle_cmd_deg: np.ndarray     # 速度环输出（角度目标）
    ave_pwm: np.ndarray
    force: np.ndarray
    fell: bool = False
    fall_time: Optional[float] = None
    metrics: Dict[str, float] = field(default_factory=dict)


def _clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else (hi if x > hi else x)


def simulate(plant: PlantParams, ctrl: SpeedCtrlParams, *,
             t_end: float = 8.0, speed_cmd: float = 0.5,
             cmd_start: float = 0.0, cmd_stop: Optional[float] = None,
             push_time: Optional[float] = None, push_force: float = 0.0,
             push_dur: float = 0.15,
             theta0_deg: float = 0.0, v0_rev_s: float = 0.0,
             seed: int = 0, record_dt: float = 0.01) -> SimResult:
    """运行一次纵向仿真。dt_plant=1ms；角度环 10ms；速度环 50ms。"""
    rng = np.random.default_rng(seed)
    der = plant.derived()
    m, ml, m_tot, a_eff = der["m"], der["ml"], der["m_tot"], der["a_eff"]
    mgl, circ = der["mgl"], der["circ_m"]

    dt = 0.001
    n = int(round(t_end / dt))
    rec_every = max(1, int(round(record_dt / dt)))

    # 物理状态
    theta = math.radians(theta0_deg)
    omega = 0.0
    v = v0_rev_s * circ
    force_motor = 0.0

    # 姿态测量/互补滤波
    angle_meas = theta * 180.0 / math.pi + plant.angle_bias_deg
    # 角度环状态
    angle_prev = angle_meas
    angle_int = 0.0
    angle_target = 0.0
    ave_pwm = 0

    # 速度环状态
    speed_target = 0.0
    speed_int = 0.0
    speed_out = 0.0
    speed_slew = 0.0
    speed_filt = 0.0
    speed_cmd_last = 0.0
    speed_cmd_ticks = 0
    start_kick = False
    start_kick_ticks = 0
    prev_speed_slew = 0.0
    prev_meas = 0.0
    # 编码器累计（50ms 内累计脉冲）
    enc_l_acc = 0.0
    enc_r_acc = 0.0
    last_meas_tick_v = 0.0
    last_target_for_ff = 0.0

    # 记录数组（按 record_dt 记录）
    n_rec = n // rec_every + 1
    arr_t = np.zeros(n_rec)
    arr_v = np.zeros(n_rec)
    arr_vm = np.zeros(n_rec)
    arr_vt = np.zeros(n_rec)
    arr_ang = np.zeros(n_rec)
    arr_angm = np.zeros(n_rec)
    arr_angc = np.zeros(n_rec)
    arr_pwm = np.zeros(n_rec)
    arr_f = np.zeros(n_rec)
    rec_i = 0

    # 初始化记录
    arr_t[0] = 0.0
    rec_i = 1

    fell = False
    fall_time: Optional[float] = None
    # 加速度（供互补滤波加速度计测量用；简化用真实加速度角）
    a_mps2 = 0.0

    for k in range(1, n + 1):
        t = k * dt
        # ---------------- 1ms 控制节拍（固件 Control_Loop 分频） -----------------
        if k % 50 == 0 and k > 0:
            # 速度环在 50ms 触发；输入是过去 50ms 的编码器累计脉冲
            # 将轮速 rev/s 转为计数增量
            pass

        # ---------------- 10ms：姿态滤波 + 角度环 + 电机输出 -----------------
        if k % 10 == 0:
            # 互补滤波：加速度角（含噪声、bias、加速度引起的视在倾角忽略） + 陀螺积分
            omega_meas = omega * 180.0 / math.pi
            acc_ang = theta * 180.0 / math.pi + plant.angle_bias_deg
            if plant.imu_noise_deg > 0:
                acc_ang += rng.normal(0.0, plant.imu_noise_deg)
            gyro = omega_meas + plant.gyro_bias_dps
            if plant.imu_noise_deg > 0:
                gyro += rng.normal(0.0, plant.imu_noise_deg / 0.01 * 0.02)
            angle_gyro = angle_meas + gyro * 0.01
            angle_meas = plant.accel_alpha * acc_ang + (1.0 - plant.accel_alpha) * angle_gyro

            # 倒地保护
            if abs(angle_meas) > ctrl.fall_angle_limit or abs(theta * 180.0 / math.pi) > ctrl.fall_angle_limit:
                fell = True
                fall_time = t
                # 停机：PWM 归零
                ave_pwm = 0
                arr_t[rec_i - 1] = t if rec_i > 0 else t
                break

            # 固件 PID_Update（AnglePID）
            err = angle_target - angle_meas
            base = ctrl.angle_kp * err
            if ctrl.angle_ki != 0.0:
                angle_int = angle_int * 1.0 + err
                # 固件限幅极大，基本不饱和；保留
                base += ctrl.angle_ki * angle_int
            base -= ctrl.angle_kd * (angle_meas - angle_prev)
            if base > 0.0:
                out = base + ctrl.angle_out_offset
            elif base < 0.0:
                out = base - ctrl.angle_out_offset
            else:
                out = 0.0
            out = _clamp(out, -ctrl.angle_out_max, ctrl.angle_out_max)
            angle_prev = angle_meas
            ave_pwm = -int(out)  # C 向零截断

        # ---------------- 50ms：编码器测速 + 速度环 -----------------
        if k % 50 == 0:
            # 编码器：左右轮同速（直行），加噪声后量化；record 每 50ms 实际取当前轮速
            rev_s = v / circ
            vl = rev_s + (rng.normal(0.0, plant.enc_noise_rev_s) if plant.enc_noise_rev_s > 0 else 0.0)
            vr = rev_s + (rng.normal(0.0, plant.enc_noise_rev_s) if plant.enc_noise_rev_s > 0 else 0.0)
            # 实际编码器是 50ms 累计增量再除以 CPR/DT
            d_left = round(vl * ctrl.enc_counts_per_rev * ctrl.speed_dt)
            d_right = round(vr * ctrl.enc_counts_per_rev * ctrl.speed_dt)
            ave_speed = (d_left + d_right) / 2.0 / ctrl.enc_counts_per_rev / ctrl.speed_dt
            last_meas_tick_v = ave_speed

            # 当前指令
            if cmd_stop is not None and t >= cmd_stop:
                s_speed_cmd = 0.0
            elif t >= cmd_start:
                s_speed_cmd = speed_cmd
            else:
                s_speed_cmd = 0.0

            # 目标斜坡
            ramp = ctrl.stop_ramp if s_speed_cmd == 0.0 else ctrl.target_ramp
            if speed_target < s_speed_cmd:
                speed_target = min(s_speed_cmd, speed_target + ramp)
            elif speed_target > s_speed_cmd:
                speed_target = max(s_speed_cmd, speed_target - ramp)

            if ctrl.mode == "old":
                # 旧：PID_Update + 超速刹车 + 起步助推
                err0 = speed_target - ave_speed
                if ctrl.ki != 0.0:
                    speed_int = _clamp(speed_int * ctrl.int_leak + err0, ctrl.int_min, ctrl.int_max)
                base = ctrl.kp * err0 + ctrl.ki * speed_int
                # Kd=0；若不为 0 按固件 -Kd*(Actual-Actual1)
                if ctrl.kd != 0.0:
                    base -= ctrl.kd * (ave_speed - prev_meas)
                prev_meas = ave_speed
                out = _clamp(base, ctrl.out_min, ctrl.out_max)

                # brake（EMA 0.6/0.4，过零对齐，同号判定）
                e_fast = speed_target - ave_speed
                if (ave_speed > 0.0 and speed_filt < 0.0) or (ave_speed < 0.0 and speed_filt > 0.0):
                    speed_filt = ave_speed
                speed_filt = speed_filt * 0.6 + ave_speed * 0.4
                e = speed_target - speed_filt
                ae = abs(e)
                if ae > ctrl.brake_db and ((e_fast > 0.0 and e > 0.0) or (e_fast < 0.0 and e < 0.0)):
                    extra = (ae - ctrl.brake_db) * ctrl.brake_kp
                    out += extra if e > 0.0 else -extra
                    out = _clamp(out, ctrl.out_min, ctrl.out_max)

                # 起步助推
                if speed_cmd_last <= 0.05 and s_speed_cmd > 0.05:
                    start_kick = True
                    start_kick_ticks = 0
                if s_speed_cmd <= 0.05:
                    start_kick = False
                speed_cmd_last = s_speed_cmd
                if start_kick:
                    if speed_filt >= ctrl.kick_done or start_kick_ticks >= ctrl.kick_timeout:
                        start_kick = False
                    else:
                        out += ctrl.kick_deg
                        out = min(out, ctrl.out_max)
                        start_kick_ticks += 1

                speed_out = _clamp(out, ctrl.out_min, ctrl.out_max)
                speed_slew = speed_out
                angle_target = _clamp(speed_out, ctrl.out_min, ctrl.out_max)

            else:
                # 新 v2.8.8：滤波反馈 + PI + 积分限速/死区/条件抗饱和 + 输出速率限幅
                # 与 App/control.c 的“速度环 → 角度目标（v2.8.8 匀速算法）”逐行对应
                if (ave_speed > 0.0 and speed_filt < 0.0) or (ave_speed < 0.0 and speed_filt > 0.0) \
                        or (abs(ave_speed) < 0.02 and abs(speed_target) < 0.02):
                    speed_filt = ave_speed
                speed_filt = speed_filt * (1.0 - ctrl.speed_ema) + ave_speed * ctrl.speed_ema
                v_fb = speed_filt

                err = speed_target - v_fb
                if abs(s_speed_cmd) > 0.05:
                    speed_cmd_ticks += 1
                else:
                    speed_cmd_ticks = 0
                # 条件积分 + 积分限幅：大误差也先按 ±SPEED_INT_RATE 限幅，防起步灌满；
                # 起步前 int_warmup_ticks 个周期只让 P 项工作，避免加速阶段积分顶出超调
                if speed_cmd_ticks > ctrl.int_warmup_ticks and abs(err) > ctrl.int_db:
                    e_int = _clamp(err, -ctrl.int_rate, ctrl.int_rate)
                    cand_int = _clamp(speed_int * ctrl.int_leak + e_int, ctrl.int_min, ctrl.int_max)
                else:
                    cand_int = speed_int * ctrl.int_leak
                raw = ctrl.kp * err + ctrl.ki * cand_int
                u_sat = _clamp(raw, ctrl.out_min, ctrl.out_max)
                # 抗饱和：未限幅前朝饱和方向顶住时不接受本拍积分
                sat_hi = raw > ctrl.out_max and err > 0.0
                sat_lo = raw < ctrl.out_min and err < 0.0
                if not (sat_hi or sat_lo):
                    speed_int = cand_int
                # 停车稳定后把积分缓慢放掉，避免停车后残留前倾/后倾
                if abs(s_speed_cmd) < 0.05 and abs(speed_target) < 0.02 and abs(v_fb) < 0.05:
                    speed_int *= 0.9
                speed_cmd_last = s_speed_cmd

                # 输出速率限幅（防角度目标阶跃；只做变化率限制，不改变积分状态）
                delta = u_sat - speed_slew
                if delta > ctrl.angle_slew:
                    delta = ctrl.angle_slew
                elif delta < -ctrl.angle_slew:
                    delta = -ctrl.angle_slew
                speed_slew += delta
                speed_slew = _clamp(speed_slew, ctrl.out_min, ctrl.out_max)
                speed_out = speed_slew
                angle_target = speed_out

            # 记录每 50ms 时刻的测速值记录到最近记录点（用于指标）
            arr_vm[rec_i - 1] = ave_speed if rec_i > 0 else 0.0
            arr_vt[rec_i - 1] = speed_target if rec_i > 0 else 0.0

        # ---------------- 物理步进 1ms -----------------
        # 控制输出是整数 PWM；限幅 ±PWM_LIMIT_TEST
        pwm = _clamp(float(ave_pwm), -ctrl.pwm_limit, ctrl.pwm_limit)
        if pwm >= 0:
            pwm_eff = max(0.0, pwm - plant.deadband_pwm)
        else:
            pwm_eff = -max(0.0, -pwm - plant.deadband_pwm)
        f_des = plant.force_per_pwm * pwm_eff - plant.back_emf_n_per_mps * v
        # 牵引力上限（轮胎附着/电机最大力矩）
        f_max = 3.0 * plant.force_per_pwm * ctrl.pwm_limit
        f_des = _clamp(f_des, -f_max, f_max)
        force_motor += dt / plant.motor_tau * (f_des - force_motor)

        # 阻力/坡度/推脉冲
        drag = plant.drag_viscous * v + plant.drag_coulomb * (1.0 if v > 0.01 else (-1.0 if v < -0.01 else 0.0))
        slope_force = m_tot * plant.gravity * math.sin(math.radians(plant.slope_deg))
        push = 0.0
        if push_time is not None and push_time <= t < push_time + push_dur:
            push = push_force
        f_net = force_motor - drag - slope_force + push

        # 耦合倒立摆方程
        omega_dot = (mgl * math.sin(theta) - plant.pitch_damping * omega - (ml / m_tot) * f_net) / a_eff
        a_mps2 = (f_net - ml * omega_dot) / m_tot
        omega += omega_dot * dt
        theta += omega * dt
        v += a_mps2 * dt

        # 记录
        if k % rec_every == 0 or k == n:
            if rec_i < n_rec:
                arr_t[rec_i] = t
                arr_v[rec_i] = v / circ
                arr_ang[rec_i] = theta * 180.0 / math.pi
                arr_angm[rec_i] = angle_meas
                arr_angc[rec_i] = angle_target
                arr_pwm[rec_i] = pwm
                arr_f[rec_i] = force_motor
                # arr_vm/arr_vt 保留最近一次 50ms 更新值
                if rec_i > 0:
                    arr_vm[rec_i] = arr_vm[rec_i - 1]
                    arr_vt[rec_i] = arr_vt[rec_i - 1]
                rec_i += 1

    # 截断到已记录长度
    sl = slice(0, rec_i)
    res = SimResult(
        t=arr_t[sl], v=arr_v[sl], v_meas=arr_vm[sl], v_target=arr_vt[sl],
        angle_deg=arr_ang[sl], angle_meas_deg=arr_angm[sl],
        angle_cmd_deg=arr_angc[sl], ave_pwm=arr_pwm[sl], force=arr_f[sl],
        fell=fell, fall_time=fall_time,
    )
    res.metrics = compute_metrics(res, target=speed_cmd)
    return res


def compute_metrics(res: SimResult, steady_window: Tuple[float, float] = (8.0, 12.0),
                    target: float = 0.5) -> Dict[str, float]:
    t, v = res.t, res.v
    if len(t) == 0:
        return {"fell": 1.0}
    m = (t >= steady_window[0]) & (t <= steady_window[1])
    if not np.any(m):
        m = t >= 0.6 * t[-1]
    vs = v[m]
    mean_v = float(np.mean(vs))
    std_v = float(np.std(vs))
    err = vs - target
    max_abs_err = float(np.max(np.abs(err))) if len(vs) else float("nan")
    # 上升时间：首次达到 90% 目标（正向 0.45；反向按绝对值）
    if target >= 0:
        idx = np.where(v >= 0.9 * target)[0]
    else:
        idx = np.where(v <= 0.9 * target)[0]
    rise_t = float(t[idx[0]]) if len(idx) else float("nan")
    # 超调（正向按最大值，反向按最负值）
    if target >= 0:
        peak = float(np.max(v))
        overshoot = max(0.0, peak - target)
    else:
        peak = float(np.min(v))
        overshoot = max(0.0, target - peak)
    ang = res.angle_deg[m] if len(res.angle_deg) >= len(t) else res.angle_deg
    max_angle_ss = float(np.max(np.abs(ang))) if len(ang) else float("nan")
    metrics = {
        "fell": 1.0 if res.fell else 0.0,
        "fall_time": float(res.fall_time) if res.fall_time is not None else float("nan"),
        "steady_mean_rev_s": mean_v,
        "steady_std_rev_s": std_v,
        "steady_max_abs_err": max_abs_err,
        "steady_rmse": float(np.sqrt(np.mean(err ** 2))) if len(err) else float("nan"),
        "overshoot_rev_s": overshoot,
        "peak_rev_s": peak,
        "rise_time_s": rise_t,
        "steady_max_angle_deg": max_angle_ss,
        "max_angle_deg": float(np.max(np.abs(res.angle_deg))),
    }
    return metrics


def make_ctrl(fw: Dict[str, float], mode: str) -> SpeedCtrlParams:
    return SpeedCtrlParams.from_fw(fw, mode)


# ============================================================================
# 固定场景 / 蒙特卡洛 / 汇总输出
# ============================================================================

@dataclass
class Scenario:
    name: str
    desc: str
    plant: PlantParams = field(default_factory=PlantParams)
    speed_cmd: float = 0.5
    cmd_stop: Optional[float] = None
    push_time: Optional[float] = None
    push_force: float = 0.0
    theta0_deg: float = 0.0
    t_end: float = 14.0
    seed: int = 0


def fixed_scenarios() -> List[Scenario]:
    base = PlantParams()
    names = [
        ("nominal", "标称：0.5 rev/s 阶跃", base),
        ("weak_motor", "弱电机（推力×0.75）", replace(base, force_per_pwm=base.force_per_pwm * 0.75)),
        ("strong_motor", "强电机（推力×1.3）", replace(base, force_per_pwm=base.force_per_pwm * 1.3)),
        ("high_drag", "高阻力（粘滞0.5/库仑0.06）", replace(base, drag_viscous=0.5, drag_coulomb=0.06)),
        ("low_drag", "低阻力（粘滞0.08/库仑0.01）", replace(base, drag_viscous=0.08, drag_coulomb=0.01)),
        ("heavy_body", "重车身（0.9kg，l=0.11）", replace(base, m_body=0.9, l_com=0.11)),
        ("light_body", "轻车身（0.6kg，l=0.13）", replace(base, m_body=0.6, l_com=0.13)),
        ("angle_bias_+0.6", "姿态零点 +0.6°", replace(base, angle_bias_deg=0.6)),
        ("angle_bias_-0.6", "姿态零点 -0.6°", replace(base, angle_bias_deg=-0.6)),
        ("slope_up_1deg", "上坡 1°", replace(base, slope_deg=1.0)),
        ("slope_down_1deg", "下坡 1°", replace(base, slope_deg=-1.0)),
        ("deadband_3pwm", "电机死区 3 PWM", replace(base, deadband_pwm=3.0)),
        ("encoder_noise", "编码器噪声 0.03 rev/s", replace(base, enc_noise_rev_s=0.03)),
    ]
    out = [Scenario(n, d, p) for n, d, p in names]
    out.append(Scenario("push_forward", "4.0s 前推 0.3N×0.15s", base, push_time=4.0, push_force=0.3))
    out.append(Scenario("push_backward", "4.0s 后拉 0.3N×0.15s", base, push_time=4.0, push_force=-0.3))
    out.append(Scenario("reverse_cmd", "反向 -0.5 rev/s", base, speed_cmd=-0.5))
    return out


def run_scenario(sc: Scenario, fw: Dict[str, float], mode: str) -> Tuple[SimResult, Dict[str, float]]:
    ctrl = make_ctrl(fw, mode)
    res = simulate(sc.plant, ctrl, t_end=sc.t_end, speed_cmd=sc.speed_cmd,
                   cmd_stop=sc.cmd_stop, push_time=sc.push_time, push_force=sc.push_force,
                   push_dur=0.15, theta0_deg=sc.theta0_deg, seed=sc.seed)
    return res, res.metrics


def run_stop_test(fw: Dict[str, float], mode: str) -> Tuple[SimResult, Dict[str, float]]:
    """0.5 rev/s 匀速 6s 后停车，检查是否站稳、速度是否收敛到 0。"""
    ctrl = make_ctrl(fw, mode)
    res = simulate(PlantParams(), ctrl, t_end=14.0, speed_cmd=0.5, cmd_stop=6.0, seed=0)
    m = res.metrics
    tail = res.t >= 12.0
    m["final_speed_mean"] = float(np.mean(res.v[tail])) if np.any(tail) else float("nan")
    m["final_speed_abs_max"] = float(np.max(np.abs(res.v[tail]))) if np.any(tail) else float("nan")
    m["final_angle_abs_max"] = float(np.max(np.abs(res.angle_deg[tail]))) if np.any(tail) else float("nan")
    m["stop_overshoot"] = float(np.max(res.v[res.t >= 6.0])) if np.any(res.t >= 6.0) else float("nan")
    return res, m


def run_monte_carlo(fw: Dict[str, float], n: int = 80, seed: int = 20261231) -> List[Dict[str, object]]:
    """随机拉偏电机/阻力/质量/零点/坡度/噪声/初倾角/脉冲扰动，检验鲁棒性。"""
    rng = np.random.default_rng(seed)
    rows: List[Dict[str, object]] = []
    for i in range(n):
        plant = PlantParams(
            force_per_pwm=0.110 * float(rng.uniform(0.78, 1.28)),
            deadband_pwm=float(rng.uniform(1.5, 2.8)),
            back_emf_n_per_mps=float(rng.uniform(0.18, 0.42)),
            motor_tau=float(rng.uniform(0.003, 0.008)),
            drag_viscous=float(rng.uniform(0.06, 0.45)),
            drag_coulomb=float(rng.uniform(0.008, 0.055)),
            m_body=float(rng.uniform(0.62, 0.88)),
            l_com=float(rng.uniform(0.105, 0.135)),
            angle_bias_deg=float(rng.uniform(-0.4, 0.4)),
            slope_deg=float(rng.uniform(-0.8, 0.8)),
            enc_noise_rev_s=float(rng.uniform(0.0, 0.025)),
            imu_noise_deg=float(rng.uniform(0.01, 0.05)),
        )
        theta0 = float(rng.uniform(-0.4, 0.4))
        push_time = None
        push_force = 0.0
        if rng.random() < 0.35:
            push_time = float(rng.uniform(4.0, 5.0))
            push_force = float(rng.choice([-1.0, 1.0]) * rng.uniform(0.15, 0.35))
        res = simulate(plant, make_ctrl(fw, "new"), t_end=12.0, speed_cmd=0.5,
                       push_time=push_time, push_force=push_force, push_dur=0.15,
                       theta0_deg=theta0, seed=5000 + i)
        m = res.metrics
        mean_v = float(m["steady_mean_rev_s"])
        std_v = float(m["steady_std_rev_s"])
        max_err = float(m["steady_max_abs_err"])
        fell = bool(res.fell)
        passed = (not fell) and abs(mean_v - 0.5) <= 0.03 and std_v <= 0.06 and max_err <= 0.15
        rows.append({
            "case": i, "seed": 5000 + i, "fell": int(fell),
            "steady_mean_rev_s": mean_v, "steady_std_rev_s": std_v,
            "steady_max_abs_err": max_err, "max_angle_deg": float(m["max_angle_deg"]),
            "overshoot_rev_s": float(m["overshoot_rev_s"]), "rise_time_s": float(m["rise_time_s"]),
            "push_force": push_force, "push_time": push_time if push_time is not None else "",
            "theta0_deg": theta0, "angle_bias_deg": plant.angle_bias_deg,
            "slope_deg": plant.slope_deg, "force_per_pwm": plant.force_per_pwm,
            "drag_viscous": plant.drag_viscous, "m_body": plant.m_body,
            "passed": int(passed),
        })
    return rows


def print_table(scenarios: List[Scenario], old_m: List[Dict[str, float]], new_m: List[Dict[str, float]]) -> None:
    print("\n=== 固定工况对比（稳态窗口 8~12s，目标 0.5/-0.5 rev/s）===")
    print(f"{'scenario':<19} {'OLD fell':>8} {'OLD mean':>9} {'OLD std':>8} | {'NEW fell':>8} {'NEW mean':>9} {'NEW std':>8} {'maxErr':>7} {'overshoot':>9} {'rise':>6}")
    for sc, om, nm in zip(scenarios, old_m, new_m):
        print(f"{sc.name:<19} {int(om['fell']):>8d} {om['steady_mean_rev_s']:>+9.3f} {om['steady_std_rev_s']:>8.3f} | "
              f"{int(nm['fell']):>8d} {nm['steady_mean_rev_s']:>+9.3f} {nm['steady_std_rev_s']:>8.3f} "
              f"{nm['steady_max_abs_err']:>7.3f} {nm['overshoot_rev_s']:>9.3f} {nm['rise_time_s']:>6.2f}")


def write_csv(path: Path, rows: List[Dict[str, object]]) -> None:
    if not rows:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    keys = list(rows[0].keys())
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def make_plots(fw: Dict[str, float], old_res: List[SimResult], new_res: List[SimResult],
               scenarios: List[Scenario], mc_rows: List[Dict[str, object]], out_dir: Path) -> List[Path]:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception as exc:  # matplotlib 不可用时只跳过画图
        print(f"[plot] 跳过绘图：{exc}")
        return []
    fig_dir = out_dir / "figures"
    fig_dir.mkdir(parents=True, exist_ok=True)
    saved: List[Path] = []
    idx = {sc.name: i for i, sc in enumerate(scenarios)}
    target = 0.5

    # 1) 标称对比：旧 vs 新（上下分栏，旧环幅度大单独显示）
    i0 = idx["nominal"]
    ro, rn = old_res[i0], new_res[i0]
    fig, (ax0, ax) = plt.subplots(2, 1, figsize=(9, 6.2), sharex=True,
                                  gridspec_kw={"height_ratios": [1, 1.4]})
    ax0.plot(ro.t, ro.v, color="#d62728", lw=1.0, alpha=0.9, label="v2.8.7 old (P + brake + kick)")
    ax0.axhline(target, color="k", ls="--", lw=1.0)
    if ro.fell:
        ax0.axvline(ro.fall_time, color="#d62728", ls=":", lw=1.0)
        ax0.text(ro.fall_time, ax0.get_ylim()[1] * 0.9, f" old fall @ {ro.fall_time:.2f}s",
                 color="#d62728", fontsize=8, va="top")
    ax0.set_ylabel("speed (rev/s)")
    ax0.set_title("Nominal 0.5 rev/s command: old v2.8.7 (top) vs new v2.8.8 (bottom)")
    ax0.grid(alpha=0.3)
    ax0.legend(loc="upper right", fontsize=8)
    ax.plot(rn.t, rn.v, color="#1f77b4", lw=1.8, label="v2.8.8 new (filtered PI + warmup)")
    ax.plot(rn.t, rn.v_target, color="k", ls="--", lw=1.0, label="v target (ramped)")
    ax.axhspan(0.475, 0.525, color="#2ca02c", alpha=0.12, label="±5% band")
    ax.set_ylim(0.0, 0.75)
    ax.set_xlim(0, rn.t[-1])
    ax.set_xlabel("time (s)")
    ax.set_ylabel("speed (rev/s)")
    ax.grid(alpha=0.3)
    ax.legend(loc="lower right", fontsize=8)
    fig.tight_layout()
    p = fig_dir / "fig_nominal_compare.png"
    fig.savefig(p, dpi=150)
    plt.close(fig)
    saved.append(p)

    # 2) 新算法标称细节：速度 / 倾角 / PWM
    fig, axes = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    axes[0].plot(rn.t, rn.v, color="#1f77b4", lw=1.8, label="v actual")
    axes[0].plot(rn.t, rn.v_target, color="k", ls="--", lw=1.0, label="v target (ramped)")
    axes[0].axhspan(0.475, 0.525, color="#2ca02c", alpha=0.12, label="±5% band")
    axes[0].set_ylabel("speed (rev/s)")
    axes[0].set_ylim(0, 0.8)
    axes[0].legend(loc="lower right", fontsize=8)
    axes[0].grid(alpha=0.3)
    axes[0].set_title("v2.8.8 nominal response detail")
    axes[1].plot(rn.t, rn.angle_deg, color="#1f77b4", lw=1.5, label="pitch angle (true)")
    axes[1].plot(rn.t, rn.angle_cmd_deg, color="#ff7f0e", lw=1.2, label="speed-loop angle cmd")
    axes[1].axhline(0, color="k", lw=0.6)
    axes[1].set_ylabel("angle (deg)")
    axes[1].legend(loc="upper right", fontsize=8)
    axes[1].grid(alpha=0.3)
    axes[2].plot(rn.t, rn.ave_pwm, color="#2ca02c", lw=1.2, label="AvePWM")
    axes[2].axhline(0, color="k", lw=0.6)
    axes[2].set_ylabel("PWM")
    axes[2].set_xlabel("time (s)")
    axes[2].set_xlim(0, rn.t[-1])
    axes[2].legend(loc="upper right", fontsize=8)
    axes[2].grid(alpha=0.3)
    fig.tight_layout()
    p = fig_dir / "fig_new_detail.png"
    fig.savefig(p, dpi=150)
    plt.close(fig)
    saved.append(p)

    # 3) 13 类参数变体稳态均值 ± std
    variant_names = [sc.name for sc in scenarios if sc.name not in ("push_forward", "push_backward", "reverse_cmd")]
    means = [new_res[idx[n]].metrics["steady_mean_rev_s"] for n in variant_names]
    stds = [new_res[idx[n]].metrics["steady_std_rev_s"] for n in variant_names]
    fig, ax = plt.subplots(figsize=(9, 5.2))
    y = np.arange(len(variant_names))
    ax.errorbar(means, y, xerr=stds, fmt="o", color="#1f77b4", ecolor="#1f77b4", elinewidth=1.2, capsize=3)
    ax.axvline(0.5, color="k", ls="--", lw=1.0, label="target 0.5")
    ax.axvspan(0.475, 0.525, color="#2ca02c", alpha=0.12, label="±5%")
    ax.set_yticks(y)
    ax.set_yticklabels(variant_names, fontsize=8)
    ax.invert_yaxis()
    ax.set_xlim(0.35, 0.65)
    ax.set_xlabel("steady-state speed mean ± std (rev/s), window 8-12s")
    ax.set_title("v2.8.8 steady speed across 13 plant variants")
    ax.grid(axis="x", alpha=0.3)
    ax.legend(loc="lower right", fontsize=8)
    fig.tight_layout()
    p = fig_dir / "fig_variants_steady.png"
    fig.savefig(p, dpi=150)
    plt.close(fig)
    saved.append(p)

    # 4) 蒙特卡洛散点：mean vs std
    if mc_rows:
        means = np.array([float(r["steady_mean_rev_s"]) for r in mc_rows])
        stds = np.array([float(r["steady_std_rev_s"]) for r in mc_rows])
        passed = np.array([int(r["passed"]) for r in mc_rows])
        fig, ax = plt.subplots(figsize=(7.2, 4.8))
        ax.scatter(means[passed == 1], stds[passed == 1], s=18, color="#2ca02c", alpha=0.75, label="pass")
        if np.any(passed == 0):
            ax.scatter(means[passed == 0], stds[passed == 0], s=28, color="#d62728", marker="x", label="fail")
        ax.axvline(0.47, color="k", ls=":", lw=1.0)
        ax.axvline(0.53, color="k", ls=":", lw=1.0)
        ax.axhline(0.06, color="k", ls="--", lw=1.0, label="std limit 0.06")
        ax.set_xlabel("steady mean speed (rev/s)")
        ax.set_ylabel("steady std (rev/s)")
        ax.set_title(f"Monte Carlo robustness ({len(mc_rows)} cases, pass {int(passed.sum())}/{len(mc_rows)})")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
        fig.tight_layout()
        p = fig_dir / "fig_monte_carlo.png"
        fig.savefig(p, dpi=150)
        plt.close(fig)
        saved.append(p)

    # 5) 停车：6s 去掉指令
    stop_res, stop_m = run_stop_test(fw, "new")
    fig, ax = plt.subplots(figsize=(9, 3.8))
    ax.plot(stop_res.t, stop_res.v, color="#1f77b4", lw=1.6, label="v actual")
    ax.plot(stop_res.t, stop_res.v_target, color="k", ls="--", lw=1.0, label="v target")
    ax.axvline(6.0, color="#d62728", ls=":", lw=1.0, label="stop command @6s")
    ax.set_xlim(0, stop_res.t[-1])
    ax.set_ylim(-0.15, 0.65)
    ax.set_xlabel("time (s)")
    ax.set_ylabel("speed (rev/s)")
    ax.set_title("v2.8.8 stop response (0.5 rev/s -> stop)")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    p = fig_dir / "fig_stop.png"
    fig.savefig(p, dpi=150)
    plt.close(fig)
    saved.append(p)
    return saved


def main() -> None:
    ap = argparse.ArgumentParser(description="BalanceCar 纵向匀速控制物理仿真（v2.8.8）")
    ap.add_argument("--mode", choices=["old", "new"], default="new", help="单次运行时的控制器")
    ap.add_argument("--t", type=float, default=14.0)
    ap.add_argument("--speed", type=float, default=0.5)
    ap.add_argument("--single", action="store_true", help="只跑标称单场景并打印关键时间点")
    ap.add_argument("--no-mc", action="store_true", help="跳过蒙特卡洛")
    ap.add_argument("--n-mc", type=int, default=80)
    ap.add_argument("--mc-seed", type=int, default=20261231)
    ap.add_argument("--plot", action="store_true", help="生成 PNG 图（需 matplotlib）")
    args = ap.parse_args()

    fw = load_firmware_params()
    print("固件速度环参数（读自 App/app_config.h）:")
    for k in ["SPEED_KP", "SPEED_KI", "SPEED_KD", "SPEED_EMA_NEW", "SPEED_INT_WARMUP_TICKS",
              "SPEED_OUT_MAX", "SPEED_INT_MAX", "SPEED_INT_LEAK",
              "SPEED_INT_DB", "SPEED_INT_RATE", "SPEED_ANGLE_SLEW", "SPEED_TARGET_RAMP",
              "SPEED_STOP_RAMP", "SPEED_TRIM_OUT_GUARD"]:
        print(f"  {k} = {fw.get(k)}")
    print("  ANGLE_KP/KD/OutOffset/OUT_MAX =", fw.get("ANGLE_KP"), fw.get("ANGLE_KD"),
          fw.get("ANGLE_OUT_OFFSET"), fw.get("ANGLE_OUT_MAX"))
    print("  编码器计数/转 =", SpeedCtrlParams.from_fw(fw, "new").enc_counts_per_rev)

    if args.single:
        ctrl = make_ctrl(fw, args.mode)
        res = simulate(PlantParams(), ctrl, t_end=args.t, speed_cmd=args.speed)
        print(f"\nmode={args.mode} fell={res.fell} t_fall={res.fall_time}")
        for k, val in res.metrics.items():
            print(f"  {k}: {val:.4f}" if isinstance(val, float) and not math.isnan(val) else f"  {k}: {val}")
        for tt in [0.0, 0.25, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0]:
            if tt > res.t[-1]:
                continue
            i = int(np.argmin(np.abs(res.t - tt)))
            print(f"  t={res.t[i]:.2f} v={res.v[i]:+.3f} vm={res.v_meas[i]:+.3f} vt={res.v_target[i]:+.3f} "
                  f"ang={res.angle_deg[i]:+.2f} cmd={res.angle_cmd_deg[i]:+.2f} pwm={res.ave_pwm[i]:+.0f}")
        return

    scenarios = fixed_scenarios()
    old_res: List[SimResult] = []
    new_res: List[SimResult] = []
    old_m: List[Dict[str, float]] = []
    new_m: List[Dict[str, float]] = []
    # 固定 CPU 随机种子，保证结果可复现
    for sc in scenarios:
        ro, mo = run_scenario(sc, fw, "old")
        rn, mn = run_scenario(sc, fw, "new")
        old_res.append(ro); new_res.append(rn)
        old_m.append(mo); new_m.append(mn)
    print_table(scenarios, old_m, new_m)

    # 固定工况 CSV
    rows_compare: List[Dict[str, object]] = []
    for sc, ro, mo, rn, mn in zip(scenarios, old_res, old_m, new_res, new_m):
        for mode, res, m in [("old_v2.8.7", ro, mo), ("new_v2.8.8", rn, mn)]:
            row: Dict[str, object] = {"scenario": sc.name, "desc": sc.desc, "algorithm": mode,
                                      "speed_cmd": sc.speed_cmd}
            row.update(m)
            rows_compare.append(row)
    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    write_csv(RESULTS_DIR / "scenario_compare.csv", rows_compare)

    # 停车工况
    stop_old, stop_old_m = run_stop_test(fw, "old")
    stop_new, stop_new_m = run_stop_test(fw, "new")
    print("\n=== 停车工况（0.5 rev/s 跑 6s 后 [stop]）===")
    for label, m in [("OLD", stop_old_m), ("NEW", stop_new_m)]:
        print(f"  {label}: fell={int(m['fell'])} final_speed_mean={m['final_speed_mean']:+.4f} "
              f"final_max|v|={m['final_speed_abs_max']:.4f} final_max|angle|={m['final_angle_abs_max']:.2f}° "
              f"stop_overshoot={m['stop_overshoot']:.3f}")
    write_csv(RESULTS_DIR / "stop_compare.csv", [
        {"algorithm": "old_v2.8.7", **stop_old_m},
        {"algorithm": "new_v2.8.8", **stop_new_m},
    ])

    # 蒙特卡洛
    mc_rows: List[Dict[str, object]] = []
    mc_summary: Dict[str, object] = {}
    if not args.no_mc:
        mc_rows = run_monte_carlo(fw, n=args.n_mc, seed=args.mc_seed)
        write_csv(RESULTS_DIR / "monte_carlo.csv", mc_rows)
        n = len(mc_rows)
        n_pass = sum(int(r["passed"]) for r in mc_rows)
        n_fell = sum(int(r["fell"]) for r in mc_rows)
        means = np.array([float(r["steady_mean_rev_s"]) for r in mc_rows])
        stds = np.array([float(r["steady_std_rev_s"]) for r in mc_rows])
        max_errs = np.array([float(r["steady_max_abs_err"]) for r in mc_rows])
        max_angs = np.array([float(r["max_angle_deg"]) for r in mc_rows])
        overs = np.array([float(r["overshoot_rev_s"]) for r in mc_rows])
        mc_summary = {
            "seed": args.mc_seed, "n": n, "passed": n_pass, "pass_rate": n_pass / n if n else 0.0, "fell": n_fell,
            "mean_min": float(means.min()), "mean_max": float(means.max()), "mean_avg": float(means.mean()),
            "std_median": float(np.median(stds)), "std_p95": float(np.percentile(stds, 95)),
            "max_abs_err_p95": float(np.percentile(max_errs, 95)),
            "max_angle_max": float(max_angs.max()), "overshoot_max": float(overs.max()),
            "criteria": "no fall; |mean-0.5|<=0.03; std<=0.06; max|err|<=0.15 (window 8-12s)",
        }
        print("\n=== 蒙特卡洛鲁棒性（v2.8.8）===")
        print(f"  通过 {n_pass}/{n}（{100.0*n_pass/n:.1f}%），摔倒 {n_fell} 次")
        print(f"  稳态均值范围 [{means.min():.3f}, {means.max():.3f}]，平均 {means.mean():.4f}")
        print(f"  稳态 std 中位数 {np.median(stds):.3f}，95%分位 {np.percentile(stds,95):.3f}；"
              f"max|err| 95%分位 {np.percentile(max_errs,95):.3f}")
        print(f"  全程最大倾角 {max_angs.max():.2f}°，最大超调 {overs.max():.3f} rev/s")

    # 汇总 JSON
    summary = {
        "firmware_params": {k: fw.get(k) for k in [
            "SPEED_KP", "SPEED_KI", "SPEED_KD", "SPEED_EMA_NEW", "SPEED_INT_WARMUP_TICKS",
            "SPEED_OUT_MAX", "SPEED_OUT_MIN",
            "SPEED_INT_MAX", "SPEED_INT_MIN", "SPEED_INT_LEAK", "SPEED_INT_DB",
            "SPEED_INT_RATE", "SPEED_ANGLE_SLEW", "SPEED_TARGET_RAMP", "SPEED_STOP_RAMP",
            "SPEED_TRIM_OUT_GUARD", "ANGLE_KP", "ANGLE_KI", "ANGLE_KD", "ANGLE_OUT_OFFSET",
            "ANGLE_OUT_MAX"]},
        "nominal_plant": asdict(PlantParams()),
        "scenarios": {
            sc.name: {
                "desc": sc.desc,
                "old_v2.8.7": old_m[i],
                "new_v2.8.8": new_m[i],
            } for i, sc in enumerate(scenarios)
        },
        "stop_test": {"old_v2.8.7": stop_old_m, "new_v2.8.8": stop_new_m},
        "monte_carlo": mc_summary,
    }
    with (RESULTS_DIR / "summary.json").open("w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)

    if args.plot:
        saved = make_plots(fw, old_res, new_res, scenarios, mc_rows, RESULTS_DIR)
        print("\n[plot] 已生成:", ", ".join(p.name for p in saved))
    print(f"\n结果已写入: {RESULTS_DIR}")


if __name__ == "__main__":
    main()
