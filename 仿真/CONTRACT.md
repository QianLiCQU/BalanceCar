# 循迹物理仿真 · 模块接口契约（OrganizerAgent 定稿，子代理按此实现）

本目录仿真对象：BalanceCar v2.7 循迹闭环（五路数字量加权误差 → 10Hz TrackPID → DifPWM → 左右轮差速）。
约束：**所有物理量、控制器参数都从 `params.py` 的数据类传入，禁止在模块内写死单一"魔法值"**；
每个字段都要有默认值（来自固件/实测）且可被 CLI / JSON / 扫描覆盖。

## 文件分工

| 文件 | 负责人 | 内容 |
|---|---|---|
| `params.py` | Organizer | 唯一参数中心：`CtrlParams` / `PlantParams` / `SensorParams`（dataclass），从 `App/app_config.h` 读初值 + JSON/字典覆盖 |
| `track.py` | 子代理 A | 赛道中心线几何 `Track`、`LocateResult`、`build_track(segments)` |
| `plant.py` | 子代理 A | 整车灰盒动力学 `Plant` + 五路灰度扫描 `scan_sensors()` |
| `controller.py` | 子代理 B | 固件忠实复刻：`PID_t`、`Controller`（速度环 50ms + 循迹环 100ms + 左右轮混控） |
| `metrics.py` / `viz.py` | 子代理 C | 指标计算（纯 numpy 数组输入）+ SVG 绘图/报告表格（读 CSV） |
| `scenarios.py` / `sim.py` / `run.py` / `sweep.py` | Organizer | 场景库、1ms 闭环引擎、CLI、扫描与报告整合 |

## 坐标与符号约定（全局统一，不许各自另立）

- 单位：长度 mm、时间 s（`tick()` 用 ms）、角度内部用度/弧度按参数名后缀 `_deg`/`_rad`。
- 世界系：x 前、y 右；航向 `psi` 以 **顺时针（向右转）为正**，从 +x 起算（弧度）。
  - 前进：`dx = v*cos(psi)`，`dy = v*sin(psi)`，`dpsi = omega`（omega 顺时针为正，rad/s）。
  - 右转（顺时针）→ `omega > 0` → `psi` 增大。
- 车体右法向：`n_right = (-sin(psi), cos(psi))`。
- 传感器排中心（车头前伸 `sensor_ahead_mm`）：`P_s = (x + L*cos(psi), y + L*sin(psi))`。
   第 i 路（i=0 最左 … 4 最右）位置：`P_i = P_s + a_i * n_right`，`a_i = (i-2) * sensor_spacing_mm`。
- 横向偏差 `lat_err_mm`：传感器排中心相对赛道中心线的横向偏移，**正值 = 车在线的右侧**。
- 循迹偏差 `track_error`（固件 `Tracking_GetError()`）：压黑路的权重均值，`w=(-2,-1,0,1,2)`，
  **负 = 线在左，正 = 线在右**。所以车偏右时 `track_error < 0`。
- 差速符号：`track_error > 0`（线在右）→ 需右转 → `DifPWM > 0` → 左轮 PWM 增大、右轮减小。
  固件 `TrackPID.Out = Kp*(0-error) < 0`，乘 `TRACK_DIFF_SIGN=-1` 得 `DifPWM > 0`。
- 电机混控（固件 `Motor_Output`）：`LeftPWM = AvePWM + int(DifPWM/2)`，`RightPWM = AvePWM - int(DifPWM/2)`，
  C 语言 int16 截断和整数除法 `/2` 向零截断，必须逐位复刻。
  轮间 PWM 差 `pwm_diff = LeftPWM - RightPWM = 2 * int_trunc(DifPWM/2)`。

## `params.py` 数据结构（已写好，直接 import，不要改字段名）

```python
@dataclass CtrlParams     # 控制器参数（固件同名小写）
    ctrl_angle_div=10, ctrl_speed_div=50, ctrl_track_div=100
    speed_dt=0.05
    speed_kp=2.0, speed_ki=0.0, speed_kd=0.0,
    speed_out_max=6.0, speed_out_min=-6.0, speed_int_max=20.0, speed_int_min=-20.0, speed_int_leak=0.9
    speed_brake_db=0.3, speed_brake_kp=3.0, speed_target_ramp=0.05, speed_stop_ramp=0.05
    start_kick_deg=1.5, start_kick_done=0.15, start_kick_timeout=20
    track_kp=4.0, track_ki=0.0, track_kd=0.0,
    track_out_max=50.0, track_out_min=-50.0, track_int_max=20.0, track_int_min=-20.0,
    track_diff_sign=-1, track_speed_max=1.5, track_lost_stop_ticks=3, track_enabled=1
    track_w=(-2.0,-1.0,0.0,1.0,2.0), vertex_cross_min=4
    enc_count_per_rev=1040.0
    error_mode="digital"          # "digital"=现行固件；"analog"=候选方案（模拟量加权质心）

@dataclass PlantParams
    wheel_diameter_mm=65.0, track_width_mm=164.0
    speed_tau_s=0.12, speed_gain=1.0          # 前进：实际均值速度一阶跟踪速度环 Target
    yaw_gain_dps_per_pwm=3.0                  # 稳态偏航角速度 (deg/s) / 每 1% 轮间 PWM 差
    yaw_tau_s=0.15, yaw_deadband_pwm=0.0, yaw_rate_max_dps=400.0
    enc_noise_rev_s=0.0

@dataclass SensorParams
    sensor_ahead_mm=80.0, sensor_spacing_mm=15.0
    detect_halfwidth_mm=9.0                   # 单路判黑半宽（线宽 18mm → 9mm；等效光斑/阈值可扫参）
    line_width_mm=18.0, sample_period_ms=28.0
    sensor_noise_mm=0.0
```

## `track.py` 接口（子代理 A）

```python
@dataclass
class LocateResult:
    idx: int            # 最近中心线采样点索引
    s_mm: float         # 沿赛道里程
    lateral_mm: float   # 点到中心线的有符号横向距离：点在中线右侧为正
    heading_rad: float  # 该处赛道切线航向（顺时针为正，与 psi 同系）
    curvature_1_per_mm: float  # 曲率，右转为正（1/mm）

class Track:
    def __init__(self, segments: list[tuple], ds_mm: float = 1.0, closed: bool = False):
        """segments 依次拼接，从 (0,0)、heading=0（+x）开始：
           ('S', length_mm)                 直线
           ('A', radius_mm, angle_deg)      圆弧；angle_deg>0 = 右转（顺时针），<0 = 左转
           closed=True 时首尾相接（需给完整闭合赛道），nearest 需跨首尾搜索。"""
    total_length_mm: float
    def locate(self, x_mm: float, y_mm: float, hint_idx: int | None = None) -> LocateResult:
        """找最近中心线点。hint_idx 为上次索引时只在其附近窗口搜索（快速），
           首次或距离明显异常时全局搜索。曲线段上的 lateral 用最近点切线法向计算；
           对于线端头以外的点，lateral 取到端点的欧氏距离（正负按端头切线判定，保证 |lateral| 单调增大）。"""

def build_track(segments, ds_mm=1.0, closed=False) -> Track   # 便捷函数
```

实现提示：预计算采样点数组 `xs, ys, hs, s, kappa`（numpy），`locate` 用向量化窗口计算。
性能目标：单次 `locate` 窗口模式 < 30 µs。

## `plant.py` 接口（子代理 A）

```python
@dataclass
class SensorReading:
    mask: int                 # bit0=最左 … bit4=最右，1=压黑（与固件 Tracking_GetMask 一致）
    analog: list[float]       # 5 路模拟量 0~1023（越大越黑），用于 error_mode="analog" 实验
    lat_err_mm: float         # 传感器排中心相对线的横向偏差（+右）
    head_err_deg: float       # 车头航向 - 赛道切线航向（+右/顺时针）
    track_error: float        # 固件口径数字量加权偏差（负=线左，正=线右；无压线=0）
    idx: int                  # 中心线最近点索引（给下次 locate 的 hint）
    curvature: float          # 当前曲率 1/mm（右正）

class Plant:
    def __init__(self, plant: PlantParams, sensor: SensorParams,
                 x_mm: float = 0.0, y_mm: float = 0.0, psi_deg: float = 0.0):
    # 状态（可直接读）
    x_mm, y_mm, psi_rad, speed_rev_s (平均, 输出轴转/秒), omega_dps (偏航角速度, 右正)
    left_speed_rev_s, right_speed_rev_s   # 由 speed ± omega 换算，供编码器
    def step(self, dt_s: float, speed_target_rev_s: float, dif_pwm: float) -> None:
        """1ms 步进：
           前进：dv/dt = (speed_gain*speed_target_rev_s - v)/speed_tau_s   （v 单位 rev/s）
           偏航：u = 2*int_trunc(dif_pwm/2)（即左右轮 PWM 差，C 截断）；
                 u_eff = sign(u)*max(0, |u|-yaw_deadband_pwm)；
                 omega_ss_dps = clamp(yaw_gain_dps_per_pwm*u_eff, ±yaw_rate_max_dps)；
                 d(omega_dps)/dt = (omega_ss_dps - omega_dps)/yaw_tau_s
           运动学：v_mps = speed_rev_s*pi*D/1000；dx=v*cos(psi)dt; dy=v*sin(psi)dt; dpsi=omega_rad/s*dt。
           左右轮速：v_L = v_mps + omega*B/2/1000, v_R = v_mps - omega*B/2/1000（左快右慢=右转）
           再换算回 rev/s；enc_noise_rev_s 是高斯噪声标准差（默认 0 不加）。"""
    def scan(self, track: Track, hint_idx: int | None = None) -> SensorReading:
        """按 SensorParams 扫描：传感器排中心 + 5 路点位；每路调用 track.locate 得 e_i（传感器在线的右侧为正）。
           压黑判定：|e_i| <= detect_halfwidth_mm → 1（sensor_noise_mm 可加高斯扰动到 e_i）。
           模拟量模型：analog = 100 + 800*clip(1 - (|e_i|-line_w/2)/spot_w, 0, 1)? 简化：
             全黑区 |e|<=hw → 900；过渡带 |e|<=hw+6mm 线性 900→100；其余 100。（足够 analog 质心实验）
           同时用最近中心线点算 lat_err_mm（= 排中心 lateral，正=车在右）、head_err_deg、
           track_error（按固件权重求压黑路均值，无压线返回 0, 与 firmware 一致）、idx、curvature。"""
```

注意：`Plant.step` 中 `dif_pwm` 已是固件 `DifPWM`（int 值或等值 float），截断向零用 `int()` 或 `math.trunc`。

## `controller.py` 接口（子代理 B）

逐行对照 `App/pid.c`、`App/control.c`（50ms 速度环/刹车/起步助推/斜坡，100ms 循迹环/丢线保护）、`App/tracking.c`（加权偏差/路口判定）实现，**不得简化掉整数截断、限幅顺序、EMA 过零对齐、刹车同号判定、丢线计数复位条件**。

```python
class PID:
    def __init__(self, kp=0, ki=0, kd=0, out_max=0, out_min=0, out_offset=0,
                 int_max=0, int_min=0, int_leak=1.0)
    def init(self) -> None
    def update(self, target: float, actual: float) -> float   # 返回 Out，语义与 pid.c 完全一致

class Controller:
    def __init__(self, p: CtrlParams, speed_cmd_init: float = 0.0):
        # 初始：RunFlag=1（已启动、已静止站立），s_speedCmd=0，各 PID 清零；track_enabled=p.track_enabled
    # 外部注入（模拟主循环/蓝牙）：
    def set_sensor(self, mask: int, analog: list[float] | None = None,
                   online: bool = True) -> None    # 保存最新一次采样
    def set_speed_cmd(self, v_rev_s: float) -> float   # 同 Control_SetSpeedTarget：限幅 ±3.0，且循迹启用时再限 TRACK_SPEED_MAX；返回实际限幅值
    def stop_move(self) -> None                    # 同 Control_StopMove：s_speedCmd=0，s_stopMoveReq=1（在下一个 50ms 分支复位）
    # 主循环：
    def tick(self, dt_ms: int = 1, enc_left_rev_s: float = 0.0, enc_right_rev_s: float = 0.0) -> None:
        """推进 1ms，内部自维护 cntSpeed/cntTrack 计数（初值使首个 50ms/100ms 在 t=50/100ms 触发）：
           - 每 50ms：用输入轮速换算编码器脉冲增量 d = round(v*ENC_CPR*0.05)（用 round 模拟计数），
             得 LeftSpeed/RightSpeed/AveSpeed；处理 s_stopMoveReq；目标斜坡；SpeedPID（Kp=2,out±6）；
             EMA s_speedFilt（0.6/0.4，过零对齐）；超速刹车（死区/同号判定）；起步助推；
             组合出 AnglePID.Target = clamp(SpeedPID.Out [+kick], ±out_max)（trim 仿真恒 0）。
           - 每 100ms：按固件逻辑处理 s_trackReq（可直接支持 set_track_enable）、moving 判定、
             压线/丢线分支、TrackPID.Actual=error、PID_Update、d=Out*TRACK_DIFF_SIGN、限幅、加 s_steerPWM(=0)、
             int16 截断得 DifPWM；丢线计数达 TRACK_LOST_STOP_TICKS → 调 stop_move()（记录 stop_calls）。
             error_mode="digital"：error=加权压黑路均值（与 Tracking_GetError 同）；
             error_mode="analog"：error = -Σ(w_i * m_i)/Σ m_i，m_i=clip((analog_i-100)/800,0,1)（候选方案，仅对比用）。
             另外：mask==0 或 offline 时 TrackPID.init()（与固件一致）。"""
    # 只读状态：
    dif_pwm: int            # 当前 DifPWM（int16 截断后的值）
    left_pwm: int, right_pwm: int   # 以 AvePWM=0 混控（±PWM_LIMIT 不触发）仅用于符号/幅值观察；实际 yaw 用 dif_pwm
    ave_speed, left_speed, right_speed
    speed_target            # SpeedPID.Target（斜坡后，转/秒）—— Plant.step 的前进输入
    angle_target            # AnglePID.Target（度）
    track_out, track_error, track_actual, track_enabled
    mask, online, moving, lost_ticks, stop_calls, track_active_ticks
```

补充：`Controller.set_track_enable(en)`（设置请求位，在下一个 100ms 分支生效）。
`Controller.tick` 的 `dt_ms` 只支持 1（若有子步请循环内部处理并保证时序与固件 1ms 一致）。
`set_sensor` 在两次采样间保持旧 mask（与固件"读失败保持上次 TrackSensor"精神一致）。

## `metrics.py` / `viz.py` 接口（子代理 C）

仿真引擎输出两类 CSV（UTF-8）：

1) 时间序列 `series_<name>.csv` 表头（每行一个采样，1ms~10ms 皆可）：
```
t_s,x_mm,y_mm,psi_deg,lat_err_mm,head_err_deg,speed_rev_s,speed_target_rev_s,omega_dps,dif_pwm,track_out,track_error,sensor_mask,lost
```
2) 扫描汇总 `sweep.csv` 表头：
```
config_id,scenario,track_kp,track_ki,track_kd,track_out_max,track_div_ms,speed_cap_rev_s,
yaw_gain_dps_per_pwm,yaw_tau_s,yaw_deadband_pwm,sensor_ahead_mm,sensor_spacing_mm,detect_halfwidth_mm,sample_period_ms,
t_max_s,max_abs_lat_mm,rmse_lat_mm,mean_abs_lat_mm,max_head_err_deg,lost_ratio,lost_events,
pwm_sat_ratio,steer_flips,stop_triggered,completed,settled,score,pass
```

要求：
- `metrics.py`：`compute_metrics(series: dict[str, np.ndarray], meta: dict) -> dict`，`meta` 至少含 `t_max_s, speed_cap_rev_s, scenario_total_len_mm, start_delay_s`（缺省容错）。指标定义：
  - `max_abs_lat_mm`：从车辆开始运动（speed_rev_s>0.05 首次）起全程 max|lat_err_mm|；
  - `rmse_lat_mm`、`mean_abs_lat_mm`：同上时间窗；
  - `max_head_err_deg`：同上 max|head_err_deg|；
  - `lost_ratio`：运动窗口内 `sensor_mask==0` 的时间占比；`lost_events`：0→非0 丢线次数；
  - `pwm_sat_ratio`：track_out 绝对值 ≥ 0.95*max|track_out| 的采样占比（若 track_out 恒 0 记 1.0）；
  - `steer_flips`：dif_pwm 符号变化次数（去抖：忽略 0 值，符号由 + 变 - 或 - 变 + 计一次）；
  - `stop_triggered`：meta 里的 stop_calls>0（或 lost 后速度目标归零）；`completed`：meta 的 completed；
  - `settled`：结尾 1s 平均 |lat_err| < settle_tol（meta 可配，默认 max(5mm, 0.5*line)）且未丢线；
  - `score`：越大越好还是越小越好请统一为**越小越好**：`score = 2.0*(max_abs_lat/50)^2 + 1.0*(rmse/20)^2 + 0.5*(max_head_err/20)^2 + 5.0*lost_ratio + 5.0*(1 if stop_triggered or not completed else 0) + 0.5*pwm_sat_ratio + 0.02*steer_flips`（单位 mm/deg，纯启发式，写在函数 docstring 里）；
  - `pass`：`completed and not stop_triggered and max_abs_lat_mm < max_lat_limit(meta, 默认 35mm) and lost_ratio < 0.02 and pwm_sat_ratio < 0.5`。
- `viz.py`：
  - 用 matplotlib（若环境有）或自绘 SVG；**当前环境没有 matplotlib 且装不上，请直接写零依赖 SVG**（纯文本，含坐标轴、网格、图例、中文/英文标注均可，字体用 sans-serif）。若想同时出 PNG 可调用 Pillow 但非必须。
  - `plot_timeseries(csv_path, out_svg, title="")`：2×2 子图（lat_err_mm、head_err_deg、speed & target、dif_pwm & track_out），可选 `shade_lost=True` 把 lost=1 区间涂灰。
  - `plot_track(csv_path, out_svg, track_xy=None, title="")`：xy 轨迹图（若给 track_xy=(xs,ys) 画中心线）。
  - `plot_sweep_heatmap(sweep_csv, x_col, y_col, metric_col, out_svg, scenario=None, agg="max", title="")`：透视表格点（多行同格取 agg），色阶填色+数值标注。
  - `plot_robust_bars(sweep_csv, group_col, metric_col, out_svg, title="")`：按组（如 track_kp）画 min/median/max 或 pass 率柱状。
  - `sweep_markdown_table(sweep_csv, out_md_path=None, top_n=15)`：按 score 排序的 markdown 表格字符串（含主要参数与指标），返回字符串。
- 只读输入 CSV，不依赖 `sim.py` / `plant.py` / `controller.py` 内部。

## 验收

- 各模块必须能 `python -c "import xxx"` 通过，并附带各自的自检（`if __name__ == "__main__":` 打印 2~3 条断言结果）。
- 不修改 `params.py`；如发现契约有歧义或缺口，在最终回复里明确提出（Organizer 负责整合修改）。
- 输出文件只写自己负责的文件，严禁改他人文件或工程源码（App/ Core/ 等）。
