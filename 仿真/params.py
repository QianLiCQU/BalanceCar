"""
params.py — 循迹仿真唯一参数中心。

三层来源，优先级从低到高：
  1. 默认值（与固件 App/app_config.h 当前版本一致，改固件后可用 reload_from_header() 重新解析）
  2. App/app_config.h 实际宏值（正则解析，避免代码/固件两头对不上）
  3. 调用方/CLI/JSON/扫描覆盖（dataclasses.replace 或 apply_overrides）

设计原则：模块里不许再写死任何"魔法值"，全部从这里取，方便扫参。
"""
from __future__ import annotations

import dataclasses
import json
import os
import re
from dataclasses import dataclass, field, fields, replace
from typing import Any, Dict, Tuple


@dataclass
class CtrlParams:
    """控制器参数（固件 control.c / tracking.c / app_config.h 同名宏的小写形式）。"""

    # ---- 调度周期（ms）----
    ctrl_angle_div: int = 10
    ctrl_speed_div: int = 50
    ctrl_track_div: int = 100

    # ---- 速度环 / 角度目标（50ms）----
    speed_dt: float = 0.05
    speed_kp: float = 2.0
    speed_ki: float = 0.0
    speed_kd: float = 0.0
    speed_out_max: float = 6.0
    speed_out_min: float = -6.0
    speed_int_max: float = 20.0
    speed_int_min: float = -20.0
    speed_int_leak: float = 0.9
    speed_brake_db: float = 0.3
    speed_brake_kp: float = 3.0
    speed_target_ramp: float = 0.05   # 每 50ms 最多变多少 rev/s
    speed_stop_ramp: float = 0.05
    start_kick_deg: float = 1.5
    start_kick_done: float = 0.15
    start_kick_timeout: int = 20

    # ---- 循迹环（100ms）----
    track_kp: float = 4.0
    track_ki: float = 0.0
    track_kd: float = 0.0
    track_out_max: float = 50.0
    track_out_min: float = -50.0
    track_int_max: float = 20.0
    track_int_min: float = -20.0
    track_diff_sign: int = -1
    track_speed_max: float = 1.5
    track_lost_stop_ticks: int = 3
    track_enabled: int = 1

    # ---- 五路权重 / 路口 / 编码器 ----
    track_w: Tuple[float, float, float, float, float] = (-2.0, -1.0, 0.0, 1.0, 2.0)
    vertex_cross_min: int = 4
    enc_count_per_rev: float = 13.0 * 4.0 * 20.0  # ENC_LINES * ENC_QUAD * MOTOR_REDUCTION

    # ---- 仿真候选开关（不改固件时默认 digital）----
    # "digital" = 现行固件五路数字量加权均值；"analog" = 候选：模拟量加权质心
    error_mode: str = "digital"

    def copy(self, **kw) -> "CtrlParams":
        return replace(self, **kw)


@dataclass
class PlantParams:
    """整车灰盒动力学参数（不含直立环；内环视为已稳定，见 CONTRACT.md）。"""

    wheel_diameter_mm: float = 65.0
    track_width_mm: float = 164.0

    # 前进通道：实际平均轮速一阶跟踪 SpeedPID.Target（转/秒）
    speed_tau_s: float = 0.12
    speed_gain: float = 1.0

    # 转向通道：轮间 PWM 差(Left-Right, 单位=1%占空比) → 稳态偏航角速度
    #   yaw_gain_dps_per_pwm 单位 (deg/s)/PWM%；yaw_tau_s 一阶滞后；
    #   yaw_deadband_pwm 轮间差死区（PWM%）；yaw_rate_max_dps 偏航角速度物理上限
    yaw_gain_dps_per_pwm: float = 3.0
    yaw_tau_s: float = 0.15
    yaw_deadband_pwm: float = 0.0
    yaw_rate_max_dps: float = 400.0

    # 编码器测速噪声（转/秒，高斯标准差）
    enc_noise_rev_s: float = 0.0

    def copy(self, **kw) -> "PlantParams":
        return replace(self, **kw)


@dataclass
class SensorParams:
    """五路灰度传感器安装几何与采样时序。"""

    sensor_ahead_mm: float = 80.0        # 传感器排中心相对轮轴中心的向前伸出量
    sensor_spacing_mm: float = 15.0      # 相邻两路间距（实物待卡尺实测，扫描 10~25）
    detect_halfwidth_mm: float = 9.0     # 单路判黑半宽（=线宽/2；含光斑/阈值影响，扫描 6~16）
    line_width_mm: float = 18.0          # 赛道黑线宽（app_config LINE_WIDTH_MM）
    sample_period_ms: float = 28.0       # 主循环灰度采样周期（TRACK_SAMPLE_PERIOD_MS=20ms + I2C 阻塞 ≈8ms）
    sensor_noise_mm: float = 0.0         # 每路横向读数高斯噪声（mm）

    def copy(self, **kw) -> "SensorParams":
        return replace(self, **kw)


# ---------------------------------------------------------------------------
# 从 App/app_config.h 解析固件宏（只解析存在的；解析失败保留默认值）
# ---------------------------------------------------------------------------

_APP_CONFIG_PATH = os.path.normpath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "App", "app_config.h")
)

# 固件宏名 -> (dataclass 字段名, 类型)
_CTRL_MACRO_MAP = {
    "CTRL_ANGLE_DIV": ("ctrl_angle_div", int),
    "CTRL_SPEED_DIV": ("ctrl_speed_div", int),
    "CTRL_TRACK_DIV": ("ctrl_track_div", int),
    "SPEED_DT": ("speed_dt", float),
    "SPEED_KP": ("speed_kp", float),
    "SPEED_KI": ("speed_ki", float),
    "SPEED_KD": ("speed_kd", float),
    "SPEED_OUT_MAX": ("speed_out_max", float),
    "SPEED_OUT_MIN": ("speed_out_min", float),
    "SPEED_INT_MAX": ("speed_int_max", float),
    "SPEED_INT_MIN": ("speed_int_min", float),
    "SPEED_INT_LEAK": ("speed_int_leak", float),
    "SPEED_BRAKE_DB": ("speed_brake_db", float),
    "SPEED_BRAKE_KP": ("speed_brake_kp", float),
    "SPEED_TARGET_RAMP": ("speed_target_ramp", float),
    "SPEED_STOP_RAMP": ("speed_stop_ramp", float),
    "SPEED_START_KICK_DEG": ("start_kick_deg", float),
    "SPEED_START_KICK_DONE": ("start_kick_done", float),
    "SPEED_START_KICK_TIMEOUT": ("start_kick_timeout", int),
    "TRACK_KP": ("track_kp", float),
    "TRACK_KI": ("track_ki", float),
    "TRACK_KD": ("track_kd", float),
    "TRACK_OUT_MAX": ("track_out_max", float),
    "TRACK_OUT_MIN": ("track_out_min", float),
    "TRACK_INT_MAX": ("track_int_max", float),
    "TRACK_INT_MIN": ("track_int_min", float),
    "TRACK_DIFF_SIGN": ("track_diff_sign", int),
    "TRACK_SPEED_MAX": ("track_speed_max", float),
    "TRACK_LOST_STOP_TICKS": ("track_lost_stop_ticks", int),
    "TRACK_ENABLE_DEFAULT": ("track_enabled", int),
    "VERTEX_CROSS_MIN": ("vertex_cross_min", int),
    "TRACK_W0": ("_w0", float),
    "TRACK_W1": ("_w1", float),
    "TRACK_W2": ("_w2", float),
    "TRACK_W3": ("_w3", float),
    "TRACK_W4": ("_w4", float),
}

_PLANT_MACRO_MAP = {
    "WHEEL_DIAMETER_MM": ("wheel_diameter_mm", float),
    "TRACK_WIDTH_MM": ("track_width_mm", float),
}

_SENSOR_MACRO_MAP = {
    "LINE_WIDTH_MM": ("line_width_mm", float),
    "TRACK_SAMPLE_PERIOD_MS": ("sample_period_ms", float),
}

_DEFINE_RE = re.compile(r"^\s*#define\s+([A-Z0-9_]+)\s+([^\s/]+)")


def _parse_defines(header_path: str) -> Dict[str, str]:
    out: Dict[str, str] = {}
    try:
        with open(header_path, "r", encoding="utf-8", errors="ignore") as f:
            for line in f:
                m = _DEFINE_RE.match(line)
                if m:
                    out[m.group(1)] = m.group(2).strip()
    except OSError:
        pass
    return out


def _to_number(expr: str, typ):
    """支持简单表达式：数字、负号、括号乘法（如 ENC_LINES * ENC_QUAD * MOTOR_REDUCTION）。"""
    s = expr.strip()
    s = re.sub(r"[fFuUlL]+$", "", s)  # 去掉 4.0f / 100u 之类后缀
    try:
        return typ(float(s))
    except ValueError:
        # 允许只含数字和 + - * / ( ) 的表达式，逐个宏递归不安全，这里只做安全字符过滤后 eval
        if re.fullmatch(r"[0-9eE+\-*/().\s]+", s):
            try:
                return typ(eval(s, {"__builtins__": {}}, {}))  # noqa: S307 - 仅数字表达式
            except Exception:
                return None
        return None


def load_from_header(header_path: str = _APP_CONFIG_PATH):
    """返回 (CtrlParams, PlantParams, SensorParams)，以 app_config.h 为准，缺省用默认值。"""
    defs = _parse_defines(header_path)
    ctrl = CtrlParams()
    plant = PlantParams()
    sensor = SensorParams()

    # 简单宏（ENC_* 需要先算）
    env_nums: Dict[str, float] = {}
    for k, v in defs.items():
        n = _to_number(v, float)
        if n is not None:
            env_nums[k] = n
    env_nums.setdefault("ENC_LINES", 13.0)
    env_nums.setdefault("ENC_QUAD", 4.0)
    env_nums.setdefault("MOTOR_REDUCTION", 20.0)

    ctrl_kw: Dict[str, Any] = {}
    w_vals = {}
    for macro, (fname, typ) in _CTRL_MACRO_MAP.items():
        if macro not in defs:
            continue
        val = _to_number(defs[macro], typ)
        if val is None:
            continue
        if fname.startswith("_w"):
            w_vals[fname] = float(val)
        else:
            ctrl_kw[fname] = val
    if len(w_vals) == 5:
        ctrl_kw["track_w"] = tuple(w_vals[f"_w{i}"] for i in range(5))
    ctrl_kw["enc_count_per_rev"] = (
        env_nums.get("ENC_LINES", 13.0)
        * env_nums.get("ENC_QUAD", 4.0)
        * env_nums.get("MOTOR_REDUCTION", 20.0)
    )
    ctrl = replace(ctrl, **ctrl_kw)

    plant_kw = {}
    for macro, (fname, typ) in _PLANT_MACRO_MAP.items():
        if macro in defs:
            val = _to_number(defs[macro], typ)
            if val is not None:
                plant_kw[fname] = val
    plant = replace(plant, **plant_kw)

    sensor_kw = {}
    for macro, (fname, typ) in _SENSOR_MACRO_MAP.items():
        if macro in defs:
            val = _to_number(defs[macro], typ)
            if val is not None:
                sensor_kw[fname] = val
    sensor = replace(sensor, **sensor_kw)
    # 默认判黑半宽随线宽走
    if "detect_halfwidth_mm" not in sensor_kw:
        sensor = replace(sensor, detect_halfwidth_mm=sensor.line_width_mm / 2.0)
    return ctrl, plant, sensor


def default_params(header_path: str = _APP_CONFIG_PATH):
    return load_from_header(header_path)


# ---------------------------------------------------------------------------
# 字典/JSON 覆盖工具（CLI、扫描、批量实验共用）
# ---------------------------------------------------------------------------

def apply_overrides(obj, overrides: Dict[str, Any]):
    """把 dict 中属于该 dataclass 字段的键写进去；未知键忽略并返回列表。"""
    names = {f.name for f in fields(obj)}
    kw = {}
    ignored = []
    for k, v in (overrides or {}).items():
        if k in names:
            f = next(f for f in fields(obj) if f.name == k)
            # 类型转换
            if f.type in ("int", int):
                v = int(round(float(v)))
            elif f.type in ("float", float):
                v = float(v)
            kw[k] = v
        else:
            ignored.append(k)
    return replace(obj, **kw), ignored


def to_dict(obj) -> Dict[str, Any]:
    d = dataclasses.asdict(obj)
    return {k: (list(v) if isinstance(v, tuple) else v) for k, v in d.items()}


def load_json_overrides(path: str) -> Dict[str, Any]:
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def dump_json(obj, path: str) -> None:
    with open(path, "w", encoding="utf-8") as f:
        json.dump(to_dict(obj), f, ensure_ascii=False, indent=2)


if __name__ == "__main__":
    c, p, s = default_params()
    print("CtrlParams:", c)
    print("PlantParams:", p)
    print("SensorParams:", s)
