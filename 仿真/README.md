# BalanceCar 循迹物理仿真（v2.7 对照）

纯 Python（numpy + 标准库）的循迹闭环物理仿真：**不写死参数**，控制器默认值实时读自
`../App/app_config.h`，所有几何/动力学量都在 `params.py` 里可被 CLI/JSON/扫描覆盖。

## 快速开始（在 `仿真/` 目录下运行）

```powershell
cd C:\Users\1\Desktop\电赛\工程\BalanceCar\仿真

# 1) 查看场景
python run.py --list

# 2) 用固件当前参数跑单个场景（可临时覆盖参数）
python run.py --scenario arc_R500_90
python run.py --scenario arc_R500_90 --set track_kp=16 --set track_kd=4 --plot

# 3) 用推荐参数跑全部场景并出图
python run.py --scenario all --set track_kp=16 --set track_kd=4 --set track_speed_max=1.0 --plot --outdir results/runs_rec

# 4) 复现全部扫描 + 细节图 + 汇总图（32 核约 1 分钟）
python sweep.py all
python make_figures.py
```

## 文件说明

| 文件 | 作用 |
|---|---|
| `params.py` | 唯一参数中心：`CtrlParams`（控制器）/ `PlantParams`（整车灰盒）/ `SensorParams`（传感器几何与采样）；自动解析 `../App/app_config.h` |
| `track.py` | 赛道中心线几何：直线/圆弧/闭环，最近点 + 有符号横向偏差 + 曲率 |
| `plant.py` | 整车动力学（前进一阶 + 偏航一阶 + 死区/饱和 + 运动学）与五路灰度扫描（数字 mask + 模拟量） |
| `controller.py` | 固件 faithful 复刻：`PID`、速度环 50ms（斜坡/EMA/刹车/起步助推）、循迹环 100ms（加权偏差/丢线保护）、左右轮混控（C 截断） |
| `metrics.py` | 指标计算：`max_abs_lat_mm` / `rmse_lat_mm` / `lost_ratio` / `pwm_sat_ratio` / `steer_flips` / `score` / `pass` 等 |
| `viz.py` | 零依赖 SVG 绘图：时间序列、轨迹、热力图、柱状图、markdown 表 |
| `scenarios.py` | 12 个测试场景（直线初始偏差、航向偏差、R800/R500/R350 圆弧、S 弯、直角弯、闭合椭圆、丢线保护、1.5 转/秒压力） |
| `sim.py` | 1ms 闭环引擎（每 20~28ms 灰度采样 → 1ms 控制器 → 1ms 被控对象） |
| `sweep.py` | 批量扫描：`baseline` / `kp` / `speed_kp` / `period_kd` / `sensor` / `analog` / `geometry` / `corner` / `corner_radius` / `robust` / `detail` / `all` |
| `make_figures.py` | 从 `results/` CSV 生成报告汇总图 `results/figures/*.svg`（配套 PNG 在 `results/figures/png/`） |
| `results/` | 全部扫描 CSV、代表工况时间序列 CSV/JSON、SVG/PNG 图、`recommended_box.json` |
| `CONTRACT.md` | 模块接口与坐标/符号约定（给二次开发/子代理协作用） |
| `仿真报告.md` | 结论、推荐参数箱、实车步骤、假设与局限 |

## 参数覆盖示例

`--set` 可覆盖三个 dataclass 的任意字段，如：
`--set sensor_spacing_mm=12 --set detect_halfwidth_mm=7 --set yaw_gain_dps_per_pwm=2.5 --set sample_period_ms=30`
或写 JSON 文件用 `--config my_overrides.json`。
用 `CtrlParams.error_mode=analog` 可对比"模拟量加权质心"候选方案。
