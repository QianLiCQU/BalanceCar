# -*- coding: utf-8 -*-
"""
controller.py — 固件忠实复刻控制器（子代理 B）

逐行对照固件：
  - App/pid.c      : PID_t / PID_Init / PID_Update（位置式、微分先行、泄漏积分、输出偏移/限幅）
  - App/control.c  : 50ms 速度环（编码器测速 / 目标斜坡 / EMA 平滑 / 同号分段刹车 / 起步助推）、
                     100ms 循迹环（moving 判定 / 压线-静止-丢线三分支 / 丢线计数受控停车）、
                     Control_SetSpeedTarget / Control_StopMove / Control_SetTrackEnable
  - App/tracking.c : Tracking_GetError（压黑路权重均值）/ Tracking_GetMask

仿真约定（见 CONTRACT.md）：
  - 内环直立环视为已稳定，trim 恒 0；AvePWM=0，左右轮 PWM 仅用于符号/幅值观察；
  - 所有参数从 params.CtrlParams 传入，模块内不写死可调参数值；
  - 依赖仅标准库 + params.py。
"""
from __future__ import annotations

import math
from typing import List, Optional

from params import CtrlParams


# 固件 app_config.h: SPEED_CMD_MAX = 3.0f（遥控速度通用上限）。
# CtrlParams 未暴露该字段，契约 CONTRACT.md 明确 set_speed_cmd 限幅 ±3.0，
# 这里按固件常量保留，注释标明出处。
_SPEED_CMD_MAX = 3.0


def _trunc(x: float) -> int:
    """C 语言 int16_t/int 向零截断（Python int() 对负数向零截断，与 C 一致）。"""
    return int(math.trunc(x))


class PID:
    """位置式 PID，语义与 App/pid.c 的 PID_t 完全一致。"""

    def __init__(self, kp: float = 0.0, ki: float = 0.0, kd: float = 0.0,
                 out_max: float = 0.0, out_min: float = 0.0, out_offset: float = 0.0,
                 int_max: float = 0.0, int_min: float = 0.0, int_leak: float = 1.0):
        self.Kp = float(kp)
        self.Ki = float(ki)
        self.Kd = float(kd)
        self.OutMax = float(out_max)
        self.OutMin = float(out_min)
        self.OutOffset = float(out_offset)
        self.ErrorIntMax = float(int_max)
        self.ErrorIntMin = float(int_min)
        self.IntLeak = float(int_leak)
        # 运行状态（PID_Init 清零）
        self.Target = 0.0
        self.Actual = 0.0
        self.Actual1 = 0.0
        self.Out = 0.0
        self.Error0 = 0.0
        self.Error1 = 0.0
        self.ErrorInt = 0.0

    def init(self) -> None:
        """对应 PID_Init：清空所有运行状态。"""
        self.Target = 0.0
        self.Actual = 0.0
        self.Actual1 = 0.0
        self.Out = 0.0
        self.Error0 = 0.0
        self.Error1 = 0.0
        self.ErrorInt = 0.0

    def update(self, target: float, actual: float) -> float:
        """对应 PID_Update。返回 Out。"""
        # 误差传递
        self.Error1 = self.Error0
        self.Error0 = target - actual

        # 积分：仅 Ki≠0 时累加（IntLeak<1 为泄漏积分），否则积分清零
        if self.Ki != 0.0:
            self.ErrorInt = self.ErrorInt * self.IntLeak + self.Error0
            if self.ErrorInt > self.ErrorIntMax:
                self.ErrorInt = self.ErrorIntMax
            if self.ErrorInt < self.ErrorIntMin:
                self.ErrorInt = self.ErrorIntMin
        else:
            self.ErrorInt = 0.0

        # 位置式 PID：微分先行（Kd 作用于实际值变化，避免目标微分冲击）
        self.Out = (self.Kp * self.Error0
                    + self.Ki * self.ErrorInt
                    - self.Kd * (actual - self.Actual1))

        # 输出偏移（克服电机死区）；Out==0 时不加减
        if self.Out > 0.0:
            self.Out += self.OutOffset
        elif self.Out < 0.0:
            self.Out -= self.OutOffset

        # 输出限幅
        if self.Out > self.OutMax:
            self.Out = self.OutMax
        if self.Out < self.OutMin:
            self.Out = self.OutMin

        # 实际值传递
        self.Actual1 = actual
        self.Actual = actual
        return self.Out


class Controller:
    """固件控制核心的纯 Python 复刻，供 1ms 仿真引擎 tick 调用。"""

    def __init__(self, p: CtrlParams, speed_cmd_init: float = 0.0):
        self.p = p

        # ---- 三环 PID ----
        self.SpeedPID = PID(
            kp=p.speed_kp, ki=p.speed_ki, kd=p.speed_kd,
            out_max=p.speed_out_max, out_min=p.speed_out_min, out_offset=0.0,
            int_max=p.speed_int_max, int_min=p.speed_int_min, int_leak=p.speed_int_leak,
        )
        self.TrackPID = PID(
            kp=p.track_kp, ki=p.track_ki, kd=p.track_kd,
            out_max=p.track_out_max, out_min=p.track_out_min, out_offset=0.0,
            int_max=p.track_int_max, int_min=p.track_int_min, int_leak=1.0,
        )
        # 角度环（仿真中环内视为已稳定，仅保留 Target/Out 两个观测位；trim 恒 0）
        self.AnglePID = PID()

        # ---- 固件 static / 全局状态 ----
        # 速度指令链（control.c s_speedCmd / s_speedCmdLast / s_stopMoveReq / s_steerPWM）
        self._speed_cmd = 0.0
        self._speed_cmd_last = 0.0
        self._stop_move_req = 0
        self._steer_pwm = 0

        # 起步助推（s_startKick / s_startKickTicks / s_speedFilt）
        self._speed_filt = 0.0
        self._start_kick = 0
        self._start_kick_ticks = 0

        # 循迹状态（s_trackEnabled / s_trackReq / s_trackLostTicks / s_trackLostStopDone）
        self._track_enabled = int(p.track_enabled)
        self._track_req = 0  # 0=无 1=开启 2=关闭
        self._lost_ticks = 0
        self._lost_stop_done = 0

        # 传感器采样保持（set_sensor 注入，两次采样间保持旧值）
        self._mask = 0
        self._analog: Optional[List[float]] = None
        self._online = True

        # 速度观测（Speed_Update 每 50ms 刷新）
        self.left_speed = 0.0
        self.right_speed = 0.0
        self.ave_speed = 0.0

        # PWM 合成输出（AvePWM 仿真恒 0）
        self.dif_pwm = 0
        self.left_pwm = 0
        self.right_pwm = 0

        # 调度计数：初值 0，首个 50ms/100ms 在 t=50/100ms 触发（与固件 ++cntSpeed 一致）
        self._cnt_speed = 0
        self._cnt_track = 0

        # 观测统计
        self.stop_calls = 0
        self.track_active_ticks = 0
        self._moving = False
        self._track_error = 0.0

        if speed_cmd_init != 0.0:
            self.set_speed_cmd(speed_cmd_init)

    # ------------------------------------------------------------------ 外部注入

    def set_sensor(self, mask: int, analog: Optional[List[float]] = None,
                   online: bool = True) -> None:
        """保存最新一次灰度采样；读失败保持上次值（online=False 时固件按离线处理）。"""
        self._mask = int(mask)
        if analog is not None:
            self._analog = [float(a) for a in analog]
        self._online = bool(online)

    def set_speed_cmd(self, v_rev_s: float) -> float:
        """对应 Control_SetSpeedTarget：NaN/Inf 视为 0；先限幅 ±3.0，循迹启用时再限
        TRACK_SPEED_MAX；新 go 指令（|v|>0.05）允许丢线停车后再触发一次。返回实际限幅值。"""
        t = v_rev_s
        if not math.isfinite(t):
            t = 0.0
        if abs(t) > 0.05:
            self._lost_stop_done = 0
        lim = _SPEED_CMD_MAX
        if self._track_enabled and lim > self.p.track_speed_max:
            lim = self.p.track_speed_max
        if t > lim:
            t = lim
        if t < -lim:
            t = -lim
        self._speed_cmd = t
        return t

    def stop_move(self) -> None:
        """对应 Control_StopMove：清速度指令与手动转向，置受控停车请求（下个 50ms 分支复位）。"""
        self._speed_cmd = 0.0
        self._steer_pwm = 0
        self._stop_move_req = 1

    def set_track_enable(self, en: bool) -> None:
        """对应 Control_SetTrackEnable：只置请求位，在下一个 100ms 分支生效。"""
        self._track_req = 1 if en else 2

    # ------------------------------------------------------------------ 只读属性

    @property
    def speed_target(self) -> float:
        """SpeedPID.Target（斜坡后，转/秒）—— Plant.step 的前进输入。"""
        return self.SpeedPID.Target

    @property
    def angle_target(self) -> float:
        """AnglePID.Target（度）；trim 仿真恒 0。"""
        return self.AnglePID.Target

    @property
    def track_out(self) -> float:
        return self.TrackPID.Out

    @property
    def track_error(self) -> float:
        return self._track_error

    @property
    def track_actual(self) -> float:
        return self.TrackPID.Actual

    @property
    def track_enabled(self) -> int:
        return self._track_enabled

    @property
    def mask(self) -> int:
        return self._mask

    @property
    def online(self) -> bool:
        return self._online

    @property
    def moving(self) -> bool:
        return self._moving

    @property
    def lost_ticks(self) -> int:
        return self._lost_ticks

    # ------------------------------------------------------------------ 主循环

    def tick(self, dt_ms: int = 1, enc_left_rev_s: float = 0.0,
             enc_right_rev_s: float = 0.0) -> None:
        """推进 1ms；内部自维护 cntSpeed/cntTrack 计数。dt_ms 契约要求仅为 1。"""
        steps = max(1, int(dt_ms))
        for _ in range(steps):
            self._tick_once(enc_left_rev_s, enc_right_rev_s)

    def _tick_once(self, enc_left: float, enc_right: float) -> None:
        p = self.p

        self._cnt_speed += 1
        if self._cnt_speed >= p.ctrl_speed_div:
            self._cnt_speed = 0
            self._speed_step(enc_left, enc_right)

        self._cnt_track += 1
        if self._cnt_track >= p.ctrl_track_div:
            self._cnt_track = 0
            self._track_step()

        # PWM 合成（固件 Motor_Output：AvePWM + DifPWM/2，int16 向零截断）
        self.left_pwm = _trunc(self.dif_pwm / 2.0)
        self.right_pwm = _trunc(-self.dif_pwm / 2.0)

    # ------------------------------------------------------------ 50ms 速度环

    def _speed_step(self, enc_left: float, enc_right: float) -> None:
        p = self.p
        cpr = p.enc_count_per_rev

        # 编码器增量：固件 Encoder_GetDelta 为 50ms 内累计脉冲；
        # 仿真用 round(v * CPR * dt) 模拟计数，再 / CPR / dt 还原测量速度。
        d_left = round(enc_left * cpr * p.speed_dt)
        d_right = round(enc_right * cpr * p.speed_dt)
        self.left_speed = d_left / cpr / p.speed_dt
        self.right_speed = d_right / cpr / p.speed_dt
        self.ave_speed = (self.left_speed + self.right_speed) / 2.0

        # stop 请求在 50ms 分支统一复位（control.c 588~598 行）
        if self._stop_move_req:
            self._stop_move_req = 0
            self._speed_filt = self.ave_speed   # EMA 对齐到当前速度，不留下旧方向
            self._start_kick = 0
            self._start_kick_ticks = 0
            self._speed_cmd_last = 0.0
            self.SpeedPID.ErrorInt = 0.0
            self.SpeedPID.Out = 0.0
            self.dif_pwm = 0

        # RunFlag 仿真恒 1（已启动、已静止站立）

        # 目标速度斜坡：指令为 0 用 STOP_RAMP，否则 TARGET_RAMP；逐拍最多 ramp。
        ramp = p.speed_stop_ramp if self._speed_cmd == 0.0 else p.speed_target_ramp
        target = self.SpeedPID.Target
        if target < self._speed_cmd:
            target += ramp
            if target > self._speed_cmd:
                target = self._speed_cmd
        elif target > self._speed_cmd:
            target -= ramp
            if target < self._speed_cmd:
                target = self._speed_cmd
        self.SpeedPID.Target = target

        # 速度环
        self.SpeedPID.Actual = self.ave_speed
        self.SpeedPID.update(self.SpeedPID.Target, self.ave_speed)

        # 超速分段刹车（EMA 平滑 + 过零对齐 + 同号判定）
        e_fast = self.SpeedPID.Target - self.ave_speed
        if ((self.ave_speed > 0.0 and self._speed_filt < 0.0) or
                (self.ave_speed < 0.0 and self._speed_filt > 0.0)):
            self._speed_filt = self.ave_speed
        self._speed_filt = self._speed_filt * 0.6 + self.ave_speed * 0.4
        e = self.SpeedPID.Target - self._speed_filt
        ae = abs(e)
        if ae > p.speed_brake_db and (
                (e_fast > 0.0 and e > 0.0) or (e_fast < 0.0 and e < 0.0)):
            extra = (ae - p.speed_brake_db) * p.speed_brake_kp
            self.SpeedPID.Out += extra if e > 0.0 else -extra
            if self.SpeedPID.Out > p.speed_out_max:
                self.SpeedPID.Out = p.speed_out_max
            if self.SpeedPID.Out < p.speed_out_min:
                self.SpeedPID.Out = p.speed_out_min

        # 前进起步助推
        if self._speed_cmd_last <= 0.05 and self._speed_cmd > 0.05:
            self._start_kick = 1
            self._start_kick_ticks = 0
        if self._speed_cmd <= 0.05:
            self._start_kick = 0
        self._speed_cmd_last = self._speed_cmd

        if self._start_kick:
            if (self._speed_filt >= p.start_kick_done or
                    self._start_kick_ticks >= p.start_kick_timeout):
                self._start_kick = 0  # 已起起来 / 超时：撤助推
            else:
                # 固件此处仅上限幅（control.c 731~732 行），忠实复刻
                self.SpeedPID.Out += p.start_kick_deg
                if self.SpeedPID.Out > p.speed_out_max:
                    self.SpeedPID.Out = p.speed_out_max
                self._start_kick_ticks += 1

        # 角度目标 = 速度环输出 + trim（仿真 trim 恒 0），限幅
        angle_cmd = self.SpeedPID.Out
        if angle_cmd > p.speed_out_max:
            angle_cmd = p.speed_out_max
        if angle_cmd < p.speed_out_min:
            angle_cmd = p.speed_out_min
        self.AnglePID.Target = angle_cmd

    # ------------------------------------------------------------ 100ms 循迹环

    def _digital_error(self) -> float:
        """对应 Tracking_GetError：压黑路权重均值；无压线返回 0。"""
        w = self.p.track_w
        s = 0.0
        cnt = 0
        for i in range(5):
            if self._mask & (1 << i):
                s += w[i]
                cnt += 1
        return s / cnt if cnt > 0 else 0.0

    def _analog_error(self) -> tuple[float, float]:
        """模拟量加权质心。返回 (error, energy)；
        m_i = clip((analog_i - 100)/800, 0, 1)；energy=Σm_i；energy≈0 视为丢线。"""
        if self._analog is None:
            return 0.0, 0.0
        w = self.p.track_w
        ms = []
        for a in self._analog:
            m = (a - 100.0) / 800.0
            if m < 0.0:
                m = 0.0
            if m > 1.0:
                m = 1.0
            ms.append(m)
        energy = sum(ms)
        if energy <= 1e-9:
            return 0.0, 0.0
        num = sum(w[i] * ms[i] for i in range(5))
        # 符号与固件数字量口径一致：线在右（右侧 m 大）→ error>0（Organizer 修正：原式多了一个负号）
        return num / energy, energy

    def _track_step(self) -> None:
        p = self.p

        # 蓝牙 [line,1/0] 请求在 100ms 分支统一生效（control.c 796~812 行）
        if self._track_req == 1:
            self._track_req = 0
            self._track_enabled = 1
            self.TrackPID.init()
            self._lost_ticks = 0
            self._lost_stop_done = 0
        elif self._track_req == 2:
            self._track_req = 0
            self._track_enabled = 0
            self.TrackPID.init()
            self._lost_ticks = 0
            self._lost_stop_done = 0
            self.dif_pwm = self._steer_pwm

        # RunFlag 仿真恒 1
        if not self._track_enabled:
            # 循迹关闭：旁路，仅保留手动转向差速
            self.TrackPID.Out = 0.0
            self.dif_pwm = self._steer_pwm
            self._lost_ticks = 0
            self._lost_stop_done = 0
            self._moving = False
            return

        # 离线时固件 mask=0（Tracking_IsOnline() ? GetMask() : 0）
        if not self._online:
            mask_eff = 0
        else:
            mask_eff = self._mask

        # moving 判定（control.c 829~831 行）
        self._moving = (abs(self._speed_cmd) > 0.05 or
                         abs(self.SpeedPID.Target) > 0.05 or
                         abs(self.ave_speed) > 0.10)

        # 偏差与"是否压线/有能量"判定
        if p.error_mode == "analog":
            error, energy = self._analog_error()
            present = energy > 1e-9
        else:
            error = self._digital_error()
            present = mask_eff != 0
        self._track_error = error

        if present and self._moving:
            # 正常循迹差速
            self._lost_ticks = 0
            self._lost_stop_done = 0
            self.TrackPID.Actual = error
            self.TrackPID.update(0.0, error)
            d = self.TrackPID.Out * p.track_diff_sign
            if d > p.track_out_max:
                d = p.track_out_max
            if d < p.track_out_min:
                d = p.track_out_min
            d += float(self._steer_pwm)
            if d > p.track_out_max:
                d = p.track_out_max
            if d < p.track_out_min:
                d = p.track_out_min
            self.dif_pwm = _trunc(d)
            self.track_active_ticks += 1
        elif present:
            # 压线但车静止：不扭轮，只保持待命
            self.TrackPID.init()
            self.dif_pwm = self._steer_pwm
            self._lost_ticks = 0
            self._lost_stop_done = 0
        else:
            # 丢线/离线：撤掉循迹差速，连续丢线达阈值后受控停车
            self.TrackPID.init()
            self.dif_pwm = self._steer_pwm
            if not self._moving:
                self._lost_ticks = 0
                self._lost_stop_done = 0
            else:
                if self._lost_ticks < 250:
                    self._lost_ticks += 1
                if self._lost_ticks >= p.track_lost_stop_ticks:
                    if not self._lost_stop_done:
                        self.stop_move()
                        self._lost_stop_done = 1
                        self.stop_calls += 1


# --------------------------------------------------------------------------- 自检

def _self_test() -> None:
    from params import CtrlParams

    # ---- 1) PID 微分先行 / 积分清零 / 限幅 ----
    pid = PID(kp=2.0, ki=0.0, kd=1.0, out_max=6.0, out_min=-6.0,
              out_offset=0.0, int_max=20.0, int_min=-20.0, int_leak=0.9)
    pid.update(1.0, 0.0)                       # e=1, 实际变化 0 → Out=2
    assert abs(pid.Out - 2.0) < 1e-9, pid.Out
    pid.update(1.0, 0.5)                       # e=0.5, dActual=0.5 → Out=1 - 0.5=0.5
    assert abs(pid.Out - 0.5) < 1e-9, pid.Out
    # 限幅：大误差 + 高 Kp → OutMax
    pid2 = PID(kp=10.0, ki=0.0, kd=0.0, out_max=6.0, out_min=-6.0)
    pid2.update(10.0, 0.0)
    assert pid2.Out == 6.0
    # Ki=0 时积分恒 0
    assert pid2.ErrorInt == 0.0
    print("[1] PID 微分先行/限幅/Ki=0 积分清零：OK")

    # ---- 2) 速度斜坡：50ms 拍内 Target 逐拍逼近指令 ----
    c = Controller(CtrlParams())
    c.set_speed_cmd(1.0)
    for _ in range(50):
        c.tick(1, 0.0, 0.0)
    assert abs(c.speed_target - 0.05) < 1e-9, c.speed_target   # 一拍 ramp=0.05
    for _ in range(50):
        c.tick(1, c.speed_target, c.speed_target)
    assert abs(c.speed_target - 0.10) < 1e-9, c.speed_target
    print("[2] 速度斜坡逐拍逼近：OK")

    # ---- 3) 刹车同号判定：超速后退误差同号，追加刹车 ----
    c = Controller(CtrlParams())
    c.set_speed_cmd(0.0)
    # 两轮实际 2.0 rev/s（滑行超速）：Target=0，e_fast=-2，e≈-0.8，同号负
    for _ in range(50):
        c.tick(1, 2.0, 2.0)
    # 基础 P=-2*2=-4；追加 (0.8-0.3)*3=1.5 → Out≈-5.5（低于基础 P 范围）
    assert c.SpeedPID.Out < -4.0, c.SpeedPID.Out
    # 未超死区（|e|≤DB）时刹车不插手，Out 只含基础 P
    c2 = Controller(CtrlParams())
    c2.set_speed_cmd(0.0)
    for _ in range(50):
        c2.tick(1, 0.1, 0.1)          # 低速扰动，误差在死区内
    assert c2.SpeedPID.Out >= -0.3, c2.SpeedPID.Out
    print("[3] 超速刹车同号判定/追加力度/死区不插手：OK")

    # ---- 4) 起步助推触发与撤除 ----
    c = Controller(CtrlParams())
    c.set_speed_cmd(0.0)
    for _ in range(50):
        c.tick(1, 0.0, 0.0)
    c.set_speed_cmd(0.5)          # 0→正指令，下一拍触发 kick
    for _ in range(50):
        c.tick(1, 0.0, 0.0)
    assert c._start_kick == 1
    kick_out = c.SpeedPID.Out
    assert kick_out > 0.0, kick_out
    # 平滑速度起来到 ≥DONE → 撤助推（两拍后 EMA 越过 0.15）
    for _ in range(50):
        c.tick(1, 0.3, 0.3)
    for _ in range(50):
        c.tick(1, 0.3, 0.3)
    assert c._start_kick == 0
    print("[4] 起步助推触发/速度起来撤除：OK")

    # ---- 5) 循迹方向符号：error>0（线在右）→ dif_pwm>0 ----
    c = Controller(CtrlParams())
    c.set_speed_cmd(0.5)
    c.set_sensor(mask=0b10000)    # 最右一路压黑，权重 +2 → error=+2
    # 跑到第一个 100ms 循迹拍
    for _ in range(100):
        c.tick(1, c.speed_target, c.speed_target)
    assert c.track_error > 0
    assert c.dif_pwm > 0, c.dif_pwm
    print("[5] 循迹方向符号（error>0 → dif_pwm>0）：OK")

    # ---- 6) 丢线 3 拍触发 stop_move，stop_calls=1 ----
    c = Controller(CtrlParams())
    c.set_speed_cmd(0.5)
    c.set_sensor(mask=0)
    for _ in range(100):
        c.tick(1, 0.5, 0.5)
    assert c.lost_ticks == 1, c.lost_ticks
    for _ in range(100):
        c.tick(1, 0.5, 0.5)
    assert c.lost_ticks == 2
    for _ in range(100):
        c.tick(1, 0.5, 0.5)
    assert c.lost_ticks == 3
    assert c.stop_calls == 1, c.stop_calls
    assert c._speed_cmd == 0.0
    # 再次丢线在新 go 指令前不会重复停车
    assert c._lost_stop_done == 1
    print("[6] 丢线 3 拍触发受控停车且 stop_calls=1：OK")

    # ---- 7) 时序计数：500ms 内速度环 10 拍、循迹环 5 拍 ----
    c = Controller(CtrlParams())
    c.set_speed_cmd(0.5)
    c.set_sensor(mask=0b00100)
    n_speed = 0
    n_track = 0
    for i in range(500):
        before_s = c._cnt_speed
        before_t = c._cnt_track
        c.tick(1, 0.3, 0.3)
        if c._cnt_speed == 0 and before_s != 0:
            n_speed += 1
        if c._cnt_track == 0 and before_t != 0:
            n_track += 1
    assert n_speed == 10, n_speed
    assert n_track == 5, n_track
    print("[7] 500ms 调度时序（速度环 10 / 循迹环 5）：OK")

    print("\n全部自检通过。")


if __name__ == "__main__":
    _self_test()
