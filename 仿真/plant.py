"""
plant.py — 整车灰盒动力学 Plant + 五路灰度扫描 SensorReading / scan。

坐标与符号约定（见 CONTRACT.md）：
  - 世界系 x 前、y 右；航向 psi 顺时针（右转）为正，弧度。
  - 右法向 n_right = (-sin(psi), cos(psi))。
  - 横向偏差 lat_err_mm：正值 = 车在中线右侧。
  - 差速符号：左快右慢 = 右转（omega > 0，psi 增大）。

所有物理量从 PlantParams / SensorParams 入参读取；仅依赖 numpy + 标准库。
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional

import numpy as np

from params import PlantParams, SensorParams

# 固件五路权重（左负右正），与 CtrlParams.track_w / App/app_config.h 一致；
# Plant 不持有 CtrlParams，故此处保留固件默认值作为模块常量。
_TRACK_WEIGHTS = (-2.0, -1.0, 0.0, 1.0, 2.0)

# 模拟量过渡带宽度（mm）：CONTRACT 简化模型约定 |e|<=hw 全黑(900)，
# hw ~ hw+6mm 线性降到 100，其余 100。params.py 暂无对应字段，见交付备注。
_ANALOG_TRANSITION_MM = 6.0
_ANALOG_BLACK = 900.0
_ANALOG_WHITE = 100.0


@dataclass
class SensorReading:
    """一次五路灰度扫描结果。"""

    mask: int                  # bit0=最左 … bit4=最右，1=压黑
    analog: List[float]       # 5 路模拟量 0~1023（越大越黑）
    lat_err_mm: float         # 传感器排中心相对线的横向偏差（+右）
    head_err_deg: float       # 车头航向 - 赛道切线航向（+右/顺时针）
    track_error: float        # 固件口径数字量加权偏差（负=线左，正=线右；无压线=0）
    idx: int                  # 中心线最近点索引（给下次 locate 的 hint）
    curvature: float          # 当前曲率 1/mm（右正）


def _wrap_angle_rad(a: float) -> float:
    """把角度差归一化到 (-pi, pi]。"""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class Plant:
    """整车灰盒模型：平均速度一阶滞后 + 偏航一阶滞后 + 二维差速运动学。"""

    def __init__(self, plant: PlantParams, sensor: SensorParams,
                 x_mm: float = 0.0, y_mm: float = 0.0, psi_deg: float = 0.0):
        self._p = plant
        self._s = sensor

        # 状态（可直接读）
        self.x_mm: float = float(x_mm)
        self.y_mm: float = float(y_mm)
        self.psi_rad: float = math.radians(float(psi_deg))
        self.speed_rev_s: float = 0.0          # 平均输出轴转/秒
        self.omega_dps: float = 0.0           # 偏航角速度（右正），度/秒
        self.left_speed_rev_s: float = 0.0
        self.right_speed_rev_s: float = 0.0

        self._rng = np.random.default_rng(0)

    # ------------------------------------------------------------------
    # 动力学步进
    # ------------------------------------------------------------------
    def step(self, dt_s: float, speed_target_rev_s: float, dif_pwm: float) -> None:
        """1ms 步进。

        前进：dv/dt = (speed_gain*target - v)/speed_tau_s（v 单位 rev/s）。
        偏航：u = 2*trunc(dif_pwm/2)（左右轮 PWM 差，C 向零截断）；
              u_eff = sign(u)*max(0, |u|-deadband)；
              omega_ss = clamp(yaw_gain*u_eff, ±yaw_rate_max)；
              d(omega)/dt = (omega_ss - omega)/yaw_tau。
        运动学：v_mps = v*pi*D/1000；dx=v*cos(psi)dt；dy=v*sin(psi)dt；
              dpsi = omega_rad/s*dt。
        轮速：v_L = v + omega*B/2/1000，v_R = v - omega*B/2/1000（左快=右转），
              再换算回 rev/s；enc_noise_rev_s 为高斯噪声标准差（默认 0）。
        """
        p = self._p
        dt = float(dt_s)

        # ---- 前进通道（一阶跟踪目标平均轮速）----
        v_target = p.speed_gain * float(speed_target_rev_s)
        self.speed_rev_s += dt * (v_target - self.speed_rev_s) / p.speed_tau_s

        # ---- 偏航通道（一阶滞后 + 死区 + 限幅）----
        u = 2 * math.trunc(float(dif_pwm) / 2.0)  # C 语言向零截断
        if u >= 0:
            u_eff = max(0.0, float(u) - p.yaw_deadband_pwm)
        else:
            u_eff = -max(0.0, -float(u) - p.yaw_deadband_pwm)
        omega_ss = p.yaw_gain_dps_per_pwm * u_eff
        omega_ss = max(-p.yaw_rate_max_dps,
                       min(p.yaw_rate_max_dps, omega_ss))
        self.omega_dps += dt * (omega_ss - self.omega_dps) / p.yaw_tau_s

        # ---- 二维运动学 ----
        circ_mm = math.pi * p.wheel_diameter_mm
        v_mps = self.speed_rev_s * circ_mm / 1000.0
        psi = self.psi_rad
        self.x_mm += v_mps * math.cos(psi) * dt * 1000.0
        self.y_mm += v_mps * math.sin(psi) * dt * 1000.0
        omega_rad = self.omega_dps * math.pi / 180.0
        self.psi_rad += omega_rad * dt

        # ---- 左右轮速（rev/s），供编码器模拟 ----
        v_L = v_mps + omega_rad * p.track_width_mm / 2.0 / 1000.0
        v_R = v_mps - omega_rad * p.track_width_mm / 2.0 / 1000.0
        self.left_speed_rev_s = v_L / (circ_mm / 1000.0)
        self.right_speed_rev_s = v_R / (circ_mm / 1000.0)
        if p.enc_noise_rev_s > 0.0:
            self.left_speed_rev_s += self._rng.normal(0.0, p.enc_noise_rev_s)
            self.right_speed_rev_s += self._rng.normal(0.0, p.enc_noise_rev_s)

    # ------------------------------------------------------------------
    # 五路灰度扫描
    # ------------------------------------------------------------------
    def scan(self, track, hint_idx: Optional[int] = None) -> SensorReading:
        """传感器排中心 + 5 路点位逐路 locate；复用 hint 索引避免全局搜索。"""
        s = self._s
        psi = self.psi_rad

        # 传感器排中心（车头前伸 sensor_ahead_mm）
        psx = self.x_mm + s.sensor_ahead_mm * math.cos(psi)
        psy = self.y_mm + s.sensor_ahead_mm * math.sin(psi)
        nx, ny = -math.sin(psi), math.cos(psi)   # 右法向

        center = track.locate(psx, psy, hint_idx)
        hint = center.idx

        es: List[float] = []
        for i in range(5):
            a = (i - 2) * s.sensor_spacing_mm
            px = psx + a * nx
            py = psy + a * ny
            r = track.locate(px, py, hint)
            e = r.lateral_mm
            if s.sensor_noise_mm > 0.0:
                e += self._rng.normal(0.0, s.sensor_noise_mm)
            es.append(e)
            hint = r.idx

        # 数字量压黑判定：|e_i| <= detect_halfwidth_mm → 1（bit0 最左）
        mask = 0
        pressed: List[int] = []
        for i, e in enumerate(es):
            if abs(e) <= s.detect_halfwidth_mm:
                mask |= 1 << i
                pressed.append(i)

        # 模拟量模型：全黑 900 → 过渡带线性 → 白 100
        hw = s.detect_halfwidth_mm
        analog: List[float] = []
        for e in es:
            ae = abs(e)
            if ae <= hw:
                analog.append(_ANALOG_BLACK)
            elif ae <= hw + _ANALOG_TRANSITION_MM:
                frac = 1.0 - (ae - hw) / _ANALOG_TRANSITION_MM
                analog.append(_ANALOG_WHITE + (_ANALOG_BLACK - _ANALOG_WHITE) * frac)
            else:
                analog.append(_ANALOG_WHITE)

        # 固件口径加权偏差：仅统计压黑路；无压线返回 0
        if pressed:
            track_error = sum(_TRACK_WEIGHTS[i] for i in pressed) / len(pressed)
        else:
            track_error = 0.0

        head_err_deg = math.degrees(_wrap_angle_rad(psi - center.heading_rad))

        return SensorReading(
            mask=mask,
            analog=analog,
            lat_err_mm=center.lateral_mm,
            head_err_deg=head_err_deg,
            track_error=track_error,
            idx=center.idx,
            curvature=center.curvature_1_per_mm,
        )


# ---------------------------------------------------------------------------
# 自检
# ---------------------------------------------------------------------------
if __name__ == "__main__":
    from params import default_params
    from track import Track

    ctrl, pp, sp = default_params()
    straight = Track([('S', 1000.0)], ds_mm=1.0)

    # 1) 车在线上：仅中间一路压黑（mask=0b00100=4），lat_err≈0，error=0
    car = Plant(pp, sp, x_mm=0.0, y_mm=0.0, psi_deg=0.0)
    rd = car.scan(straight)
    assert rd.mask == 0b00100, bin(rd.mask)
    assert abs(rd.lat_err_mm) < 1e-6
    assert rd.track_error == 0.0
    print(f"[OK] 线上 mask={bin(rd.mask)}，lat_err={rd.lat_err_mm:.2f}，"
          f"error={rd.track_error:.2f}，analog={[round(v) for v in rd.analog]}")

    # 2) 车偏右 10mm：线在左 → 左数第 2 路(i=1)压黑，mask=0b00010=2，error=-1
    car_r = Plant(pp, sp, x_mm=0.0, y_mm=10.0, psi_deg=0.0)
    rr = car_r.scan(straight)
    assert rr.mask == 0b00010, bin(rr.mask)
    assert rr.track_error < 0.0, rr.track_error
    assert rr.lat_err_mm > 0.0, rr.lat_err_mm
    print(f"[OK] 右偏 10mm：mask={bin(rr.mask)}，lat_err={rr.lat_err_mm:.2f}>0，"
          f"error={rr.track_error:.2f}<0（线在左）")

    # 3) 车偏左 10mm：线在右 → 右数第 2 路(i=3)压黑，mask=0b01000=8，error=+1
    car_l = Plant(pp, sp, x_mm=0.0, y_mm=-10.0, psi_deg=0.0)
    rl = car_l.scan(straight)
    assert rl.mask == 0b01000, bin(rl.mask)
    assert rl.track_error > 0.0
    assert rl.lat_err_mm < 0.0
    print(f"[OK] 左偏 10mm：mask={bin(rl.mask)}，lat_err={rl.lat_err_mm:.2f}<0，"
          f"error={rl.track_error:.2f}>0（线在右）")

    # 4) 右转差速：psi 随步进增大（omega>0），左轮速 > 右轮速
    car_t = Plant(pp, sp, x_mm=0.0, y_mm=0.0, psi_deg=0.0)
    psi0 = car_t.psi_rad
    for _ in range(100):
        car_t.step(0.01, 0.5, 20.0)
    assert car_t.psi_rad > psi0, math.degrees(car_t.psi_rad)
    assert car_t.omega_dps > 0.0
    assert car_t.left_speed_rev_s > car_t.right_speed_rev_s
    print(f"[OK] 右转差速 1s 后 psi={math.degrees(car_t.psi_rad):.2f}° (>0)，"
          f"omega={car_t.omega_dps:.2f}°/s，左/右轮速="
          f"{car_t.left_speed_rev_s:.3f}/{car_t.right_speed_rev_s:.3f} rev/s")

    # 5) 丢线：整车偏离线足够远时 mask=0，track_error=0
    car_off = Plant(pp, sp, x_mm=0.0, y_mm=60.0, psi_deg=0.0)
    ro = car_off.scan(straight)
    assert ro.mask == 0 and ro.track_error == 0.0
    print(f"[OK] 离线 60mm：mask={bin(ro.mask)}，error={ro.track_error:.2f}")

    # 6) 右转圆弧上：曲率为正；车头对齐切线后 head_err≈0
    arc = Track([('A', 200.0, 90.0)], ds_mm=1.0)
    sp_zero = sp.copy(sensor_ahead_mm=0.0)
    probe = arc.locate(0.0, 0.0)
    car_a = Plant(pp, sp_zero, x_mm=0.0, y_mm=0.0,
                   psi_deg=math.degrees(probe.heading_rad))
    ra = car_a.scan(arc)
    assert ra.curvature > 0.0
    assert abs(ra.head_err_deg) < 5.0, ra.head_err_deg
    print(f"[OK] 圆弧曲率={ra.curvature:.5f} 1/mm，head_err={ra.head_err_deg:.2f}°")

    print("plant.py 自检全部通过。")
