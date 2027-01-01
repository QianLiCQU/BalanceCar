/**
 * @file    app_config.h
 * @brief   电赛 H 题平衡车 · 全局可调参数（所有要"上车实测调"的量都集中在这里）
 * @note    改参数只改这一个文件，不用翻代码。带【实测】标注的必须到车上实测后填入。
 */
#ifndef __APP_CONFIG_H
#define __APP_CONFIG_H

#include <stdint.h>

/* ===================== 控制周期（沿用实验室成熟配置，别轻易改） ===================== */
#define CTRL_TIMEBASE_MS      1     // 定时器时基 1ms（TIM6 更新中断；TIM4 已改作 PWMB 载波）
#define CTRL_ANGLE_DIV        10    // 姿态解算+角度环分频：每 10ms 一次（100Hz）
#define CTRL_SPEED_DIV        50    // 速度环+传感器采样+状态机分频：每 50ms 一次（20Hz）
#define CTRL_TRACK_DIV       100    // 循迹环分频：每 100ms 一次（10Hz）
                                    //   外环必须慢于内环：100:20:10 = 5:1:2 的级差
                                    //   循迹与速度同跑 20Hz 会让速度环的动态漏进循迹环，两个环打架
#define ANGLE_DT              0.01f // 角度环积分时间（秒）= 10ms
#define SPEED_DT              0.05f // 速度环积分时间（秒）= 50ms
#define TRACK_DT              0.10f // 循迹环时间（秒）= 100ms（Ki 非 0 时按此折算增益）

/* ===================== 姿态解算（互补滤波）===================== */
#define GYRO_LSB_PER_DPS      (32768.0f / 2000.0f)  // 陀螺仪 ±2000°/s 量程的刻度
#define COMPLEMENT_ALPHA      0.01f   // 互补滤波系数：越大越信加速度计，越小越信陀螺仪
#define GYRO_Y_OFFSET         0       // 【实测】陀螺仪 Y 轴零漂（原始值），静止时读 GY 填入
#define ANGLE_CENTER_OFFSET   0.4f    // 【实测】机械中心角（度）：12-14 车自寻平衡点 A≈+0.4，offset 0.8-0.4=0.4
#define FALL_ANGLE_LIMIT      50.0f   // 倒地保护角度（度），超过则停机
#define ZERO_TEACH_MAX_SPAN_DEG 15.0f // v2.8.4：示教1s内原始角度峰峰值超过此值判手抖/未扶稳，拒绝保存
                                      //   10°→15°：手扶平衡点微调时给更大余量
#define ZERO_TEACH_MAX_SLOPE_DPS 15.0f // v2.8.4：手扶时允许的缓慢倾斜速度（°/s），超过判甩动/未扶稳
                                      //   8°→15°：慢速摆位不再误报 HOLD STILL；真实倾斜速度会用回归扣除
#define ZERO_TEACH_MAX_RESIDUAL_DPS 5.0f // v2.8.4：扣掉真实倾斜后，陀螺Y残余零漂超过此值判异常，拒绝保存

/* ===================== IMU 松动/异常检测（v2.6）===================== */
/* MPU6050 松动时可能：I2C 偶发失败、角度跳动、振动噪声。
   读失败连续 IMU_ERR_LIMIT 拍（10ms/拍）→ ImuFaultFlag=1 并硬停；
   加速度模长异常或相邻角度跳变 → ImuNoisyFlag=1（冻结慢自整定，不硬停）。
   这些阈值先按保守初值，实车可用遥测观察后调整。 */
#define IMU_ERR_LIMIT         5       // 连续读失败 5×10ms=50ms → 判定故障
#define IMU_ACCEL_MIN_G       0.50f   // 加速度模长合法下限（g），±2g 量程 1g≈16384 LSB
#define IMU_ACCEL_MAX_G       1.50f   // 加速度模长合法上限（g）
#define IMU_ANGLE_JUMP_DEG    5.0f    // 10ms 内角度跳变超过此值 → 噪声标志（5°/10ms=500°/s）
#define IMU_GYRO_NOISY_DPS    250.0f  // 陀螺角速度超过此值（快速甩动/振动）→ 噪声标志，冻结慢自整定
#define IMU_NOISY_HOLD        5       // 触发后保持 5×10ms=50ms

/* ===================== 电机 / 编码器（25GA370，按你实物填）===================== */
#define ENC_LINES             13.0f   // 【实测】编码器线数（电机尾部磁铁一圈的脉冲基数）
#define ENC_QUAD              4.0f    // 编码器 4 倍频
#define MOTOR_REDUCTION       20.0f   // 【实测】减速箱减速比（看电机型号后缀/问客服）
// 输出轴一圈的编码器计次 = ENC_LINES × ENC_QUAD × MOTOR_REDUCTION
#define ENC_COUNT_PER_REV     (ENC_LINES * ENC_QUAD * MOTOR_REDUCTION)

/* ===================== 车身几何 ===================== */
#define WHEEL_DIAMETER_MM     65.0f   // 【实测】轮径（mm），决定里程换算
#define TRACK_WIDTH_MM        164.0f  // 轮距（mm）——已实测 164
#define WHEEL_CIRC_MM         (3.1415926f * WHEEL_DIAMETER_MM)

/* ===================== 平衡环（角度环 PID）===================== */
/* 初值参考实验室 F103 版，到车上再调；OutOffset 用于克服电机死区 */
#define ANGLE_KP              8.0f   // 2026-12-14 落地首试：立得住但大倾斜救不回（输出打满），5→8
#define ANGLE_KI              0.0f    // 先关积分：角度环用 PD + OutOffset 补死区即可
                                      //   开积分会在"车身前倾/后仰一点点"时慢慢累积，表现为
                                      //   车一点点加速跑掉；确需消静差再给 0.02~0.05
#define ANGLE_KD              7.0f   // 2026-12-14 出现概率性发散振荡，6.5→7.0 加阻尼储备
#define ANGLE_OUT_MAX         100.0f
#define ANGLE_OUT_MIN        (-100.0f)
#define ANGLE_OUT_OFFSET      3.0f    // 【实测】死区补偿：2/2.5 均发散，3 稳定（仅原地小抖），定稿
#define ANGLE_INT_MAX         600.0f
#define ANGLE_INT_MIN        (-600.0f)

/* ===================== 常规速度环（站立 / 手动 go / 转弯 / 循迹；v2.8.7 稳定版）=====================
   v2.8.8 曾把整套速度环（包括站立）改成强滤波 PI + ±4° 输出 + 2s 起步预热；
   实车反馈“站不稳、走着也容易倒”。v2.8.9 回退：常规站立/手动模式完全恢复
   v2.8.7 已验证稳定的“纯 P + 超速分段刹车 + 前进起步助推”，不改角度环/直立姿态控制。
   v2.8.12 起循迹前进也与手动 go 共用本速度环；v2.8.13 只在转弯时按偏差把速度“目标”临时放宽，环路本身不变。 */
#define SPEED_KP              2.0f   // v1.9/v2.8.7：常规环比例（站立最稳）
#define SPEED_KI              0.0f   // 常规环不打积分；配平由慢速 trim 负责
#define SPEED_KD              0.0f
#define SPEED_OUT_MAX         6.0f   // 常规环输出限幅（度）
#define SPEED_OUT_MIN        (-6.0f)
#define SPEED_INT_MAX         20.0f
#define SPEED_INT_MIN        (-20.0f)
#define SPEED_INT_LEAK        0.9f   // 积分泄漏系数（Ki=0 时不起作用）
#define SPEED_BRAKE_DB        0.3f   // v2.0 分段刹车死区：误差≤0.3转/s 时刹车不插手（站立区安静）
#define SPEED_BRAKE_KP        3.0f   // v2.1 4→3：配合平滑判定，点头更柔和
#define SPEED_TARGET_RAMP     0.05f  // 目标速度斜坡：每50ms最多变化0.05转/s（=1转/s²）
#define SPEED_STOP_RAMP       0.05f  // 受控停车斜坡：命令为0时每50ms最多降0.05转/s
#define SPEED_CMD_MAX         3.0f   // 遥控速度指令通用上限（转/秒）；循迹模式下另受 TRACK_SPEED_MAX 限制
/* 前进起步助推（v2.4）：配合常规环使用，只作用于手动指令的 0→正 起步 */
#define SPEED_START_KICK_DEG        1.5f   // 起步附加倾角（度）
#define SPEED_START_KICK_DONE       0.15f  // 平滑速度超过此值认为已起步（转/秒）
#define SPEED_START_KICK_TIMEOUT    20     // 最长助推拍数（50ms/拍 → 1.0s）

/* ===================== 循迹直行匀速环（v2.8.12 起已停用，宏保留供旧仿真脚本读取）=====================
   已确认手动 [go,0.5] 好用：v2.8.12 起 [line,1] 自动前进与手动 go,0.5 完全共用上方 SPEED_* 常规速度环，
   固件中不再引用任何 TRKSPD_* 宏；下面数值仅保留给 speed_sim.py 的旧算法对照读取，不代表当前固件行为。
#define TRKSPD_KP               2.0f
#define TRKSPD_KI               0.04f
#define TRKSPD_EMA_NEW          0.50f
#define TRKSPD_INT_WARMUP_TICKS 40u
#define TRKSPD_OUT_MAX          4.0f
#define TRKSPD_OUT_MIN         (-4.0f)
#define TRKSPD_INT_MAX          10.0f
#define TRKSPD_INT_MIN         (-10.0f)
#define TRKSPD_INT_LEAK         0.98f
#define TRKSPD_INT_DB           0.02f
#define TRKSPD_INT_RATE         0.15f
#define TRKSPD_ANGLE_SLEW       0.20f
#define TRKSPD_TARGET_RAMP      0.04f
#define TRKSPD_STOP_RAMP        0.05f
#define TRKSPD_BRAKE_DB         0.30f
#define TRKSPD_BRAKE_KP         3.0f

/* ===================== 重心/配平慢速自整定（v2.6） =====================
   固定零点/固定 offset 对重心变化无适应：纯 P 速度环必须靠稳态速度误差换取配平角，
   电池一挪方向就会从“前冲”变“后冲”。这里新增 s_angleTrim 慢偏置（度），
   只在零速命令且不饱和、IMU 正常、角度不大时慢慢学，叠加到角度目标上。
   不恢复旧 SPEED_KI（历史 0.1 泄漏积分曾极限环），它是独立、限幅、慢速的配平补偿。
   安全：默认关闭（v2.6：未实车验证前保持原手感）；[trim,1] 开启，
   [trim,0] 关闭学习并在运行中缓慢回零；停机时立即清零；重新示教零点也会清零。 */
#define SPEED_TRIM_ENABLE      1       // v2.8.9：用户要求 trim 默认自动开启（上电即学习；蓝牙 [trim,0] 仍可关闭）
#define SPEED_TRIM_KI          0.05f   // deg / (rev/s) / 50ms 更新
#define SPEED_TRIM_RATE        0.015f  // 每 50ms 最多变化 0.015°（=0.3°/s，很慢）
#define SPEED_TRIM_MAX         2.5f    // 偏置限幅（度），覆盖 ±1~2° 重心偏置并留余量
#define SPEED_TRIM_DEADBAND    0.08f   // 速度误差死区（rev/s），小抖动不学
#define SPEED_TRIM_E_MAX       1.0f    // 误差超过此值（大瞬态）不学
#define SPEED_TRIM_OUT_GUARD   5.7f    // 常规速度环输出 ±6° 饱和前不学（v2.8.7 恢复）
#define SPEED_TRIM_ANGLE_MAX   15.0f   // 车身倾角超过此值（可能正在倒）不学
#define SPEED_TRIM_ZERO_RATE   0.05f   // 关闭自整定时每 50ms 最多回零 0.05°（1°/s），避免阶跃带倒

/* ===================== 转向/循迹环（差速）===================== */
/* 用循迹偏差算差速；这里是"循迹纠偏"的小增益环。
   v2.7：闭环默认不启用（TRACK_ENABLE_DEFAULT=0），蓝牙 [line,1] 打开、[line,0] 关闭；
   关闭时 control.c 直接令 DifPWM = s_steerPWM，完全旁路循迹环，手动前进/后退/转弯与 v2.6 相同。 */
#define TRACK_ENABLE_DEFAULT  0       // v2.8：默认关闭，先保持手动前进/后退/转弯的稳定手感
/* v2.8：按物理仿真推荐的“鲁棒参数箱”落地（不是死值，全部可在线改）
   仿真结论（6 种对象不确定性变体 × 6 类常规赛道，36/36 通过）：
     TRACK_KP 14~18（首测 16）、TRACK_KD 4~8（首测 4）、速度 0.8~1.0 转/秒（首测 0.8）
   速度 >=1.2 转/秒鲁棒性显著下降；1.0 转/秒要求 Kd>=4，因此默认就带一点阻尼。
   实车可蓝牙 [slider,TrackKp,x] / [slider,TrackKd,x] / [slider,TrackSpeedMax,x] 在线微调。 */
/* v2.8.11：实车反馈“开循迹后微调找线会明显提速”，根因是 TRACK_KP=21 太猛 + 旧 pivot
   把外侧轮额外补到 2*AvePWM+rev（超出平均速度，非线性下平均前进速度变大）。
   v2.8.13：外层方向混控改为“外侧不补、内侧减速/反转”（TRACK_BRAKE_STEER_ENABLE=1，默认开启）；
   速度环/直立环仍是与手动 go 完全相同的那套，只在黑线偏离正下方（|偏差| > TRACK_TURN_ERR_START）
   时把速度目标逐步降到 0，让车先慢下来原地转，回正后再按原速度斜坡慢慢加速回 0.5。
   参数全部可在 app_config.h 调，TrackKp/TrackKd/TrackOutMax 仍可蓝牙 slider 在线改。 */
#define TRACK_KP              12.0f   // v2.8.11：21→12，直道微调不再一下打满差速
#define TRACK_KI              0.0f    // 位置环不加积分：弯道上会滞后 + 出弯超调
#define TRACK_KD              2.0f    // v2.8.11：4→2，减小传感器跳变时的差速尖峰
#define TRACK_OUT_MAX         40.0f   // v2.8.13：32→40，对齐手动 [turn,±40] 原地转的差速量级；目标降到0时闭环平衡约两侧 ±20 PWM
#define TRACK_OUT_MIN        (-40.0f)
#define TRACK_DIFF_SLEW       6.0f    // v2.8.11：循迹差速每 100ms 最多变化 6 PWM（平滑找线）
#define TRACK_STEER_OFFSET    3.0f    // v2.8.15：非零偏差时差速附加偏置 +3 PWM：中心过渡 6→9，偏左/右一路 12→15
#define TRACK_STEER_OFFSET_MIN_ERR 0.05f // 偏差绝对值超过此值才加偏置，正中心(e=0)保持差速0
#define TRACK_BRAKE_STEER_ENABLE 1    // v2.8.13：1=循迹时外侧不补、内侧减速/反转（默认开）；0=回退对称差速混控
#define TRACK_TURN_ERR_START  0.25f   // |偏差|≤此值视为线在正下方，速度目标不降（偏差范围约 0~2）
#define TRACK_TURN_ERR_END    1.00f   // |偏差|≥此值（中心传感器已丢、只剩偏侧传感器）速度目标降到 0，慢速原地转
#define TRACK_TURN_SCALE_DOWN 0.40f   // 转弯降速比例每 100ms 最多下降 0.40（较快收油，约 0.25s 到 0）
#define TRACK_TURN_SCALE_UP   0.10f   // 回正后速度比例每 100ms 最多回升 0.10（约 1s 恢复到 0.5，再叠加速度目标斜坡慢加速）
/* 旧 pivot 补力已取消（保留宏名仅作历史参考，不再使用） */
#define TRACK_PIVOT_START     30.0f
#define TRACK_PIVOT_REVERSE   25.0f
#define TRACK_INT_MAX         20.0f
#define TRACK_INT_MIN        (-20.0f)
#define TRACK_SPEED_MAX       1.05f   // v2.8.4：0.8→1.05 转/秒（约 +1/3，约 0.21m/s），正常循迹稍快
#define TRACK_SPEED_MAX_LIMIT 1.30f   // v2.8.4：循迹速度上限的运行时安全上限（原 1.0 会限制提速；仿真 >=1.2 余量变窄，慎调）
#define TRACK_SPEED_MAX_MIN   0.2f    // v2.8：运行时最低速度上限
#define TRACK_AUTO_SPEED      0.5f    // v2.8.7：自动循迹速度 0.6→0.5 转/秒；仅 K1 运动模式下接受
#define TRACK_PERSISTENT_ENABLE 1     // v2.8.14：1=开启循迹后一直保持循迹模式（丢线不自动停车/不因顶点任务完成而退出）；0=旧版行为
#define TRACK_LOST_STOP_TICKS 3       // v2.8.14 已停用：丢线不再自动 Control_StopMove/退出循迹，仅保留历史宏
#define TRACK_LOST_HOLD_MS    250u    // v2.8.17：丢线保持上一拍舵量 250ms 后再进入原地慢转搜索（50ms控制分支计时，支持50ms粒度；0=立即搜索）
#define TRACK_LOST_DIR_ERR      0.25f // 丢线前记住的偏差方向阈值：|偏差|≥此值记住该找线方向，≤此值认为原本走直
#define TRACK_LOST_SEARCH_DIFF 40.0f  // 丢线后朝最后见到黑线的方向原地慢转搜索（PWM 差速量；目标0时约两侧 ±20，同手动 turn±40）
#define TRACK_LOST_STRAIGHT_SCALE 0.15f // 原本走直时丢线（如断线小间隙）：以 0.5×0.15=0.075 转/秒慢爬直行等待重新压线
#define TRACK_STUCK_ENABLE     1      // v2.8.18：回正后低速卡住/前后抖动检测与一次小助推（默认开）
#define TRACK_STUCK_WIN_N      8      // 速度滑动平均窗口 8×50ms=400ms（可改 6~10 对应300~500ms）
#define TRACK_STUCK_CENTER_ERR 0.25f  // 回正判定：|偏差|≤此值且至少有压线
#define TRACK_STUCK_TARGET_MIN 0.20f  // 速度目标（SpeedPID.Target）恢复到≥0.20转/秒才参与判断，避免刚回正目标还低时误触发
#define TRACK_STUCK_AVG_MAX    0.06f  // 窗口平均速度绝对值<0.06转/秒视为没有净前进（前后抖动正负抵消）
#define TRACK_STUCK_CONFIRM_MS 400u   // 连续满足卡住条件400ms后触发一次助推
#define TRACK_STUCK_KICK_DEG   1.0f   // 助推倾角（度）：1.0~1.5可调，只在检测到卡住时短时叠加
#define TRACK_STUCK_KICK_GOOD_MS 1000u // v2.8.19：助推期间窗口平均速度连续>0满1s才撤助推（中途≤0则重新计时）
#define TRACK_STUCK_KICK_MAX_MS 2000u // 单次助推安全超时2000ms（必须大于 GOOD_MS）
#define TRACK_STUCK_COOLDOWN_MS 1500u // 助推结束后的冷却时间，防止抖动时频繁加力
#define TRACK_SAMPLE_PERIOD_MS 20     // v2.7：主循环灰度采样周期（约 28ms/次含 I2C 耗时）

/* 差速方向：非循迹/关闭 BRAKE_STEER 时 LeftPWM=Ave+DifPWM/2，RightPWM=Ave-DifPWM/2；
   v2.8.13 循迹开启且 TRACK_BRAKE_STEER_ENABLE=1 时：Dif>0 → Left=Ave, Right=Ave-Dif；
   Dif<0 → Left=Ave+Dif, Right=Ave（外侧不补，内侧减速/反转，左右差速幅值仍为 |Dif|）。
   v2.7 按符号链推导曾取 -1；v2.8 实车验证发现方向反了：
     车在线右侧时本应左转，原来反而右转（向黑线外侧跑），另一侧同理。
   实车实测把符号取反即可：改为 (+1)。若以后重新安装灰度排/电机线，需再用低速确认。 */
#define TRACK_DIFF_SIGN       (+1)

/* ===================== PWM 输出 ===================== */
#define PWM_MAX               100     // 对应 CubeMX 里 ARR=100，占空比 0~100
#define PWM_MIN              (-100)

/* ===================== 保守调试开关（上车第一阶段） ===================== */
/* MOTOR_OUTPUT_ENABLE = 0：电机完全不出力，只跑传感器/编码器/显示。
   用于接线确认、编码器方向与极性核对，推车时不可能乱转。
   0 → 确认 V、L、R 都正常后再改 1，才允许出 PWM。 */
#define MOTOR_OUTPUT_ENABLE   1   // 2026-12-08 编码器/零偏已标定，开电机做方向验证（限幅 10%）
/* 出 PWM 时的硬限幅（占空比 %）：正式跑车再改回 PWM_MAX */
#define PWM_LIMIT_TEST        70  // 2026-12-14 50 限幅下大倾斜救不回，提到 70 增加恢复力矩

/* ===================== 循迹（五路灰度）===================== */
/* 5 路加权求偏差：左负右正（或按你模块实际方向调符号） */
#define TRACK_W0             (-2.0f)  // 最左一路权重
#define TRACK_W1             (-1.0f)
#define TRACK_W2              0.0f
#define TRACK_W3              1.0f
#define TRACK_W4              2.0f    // 最右一路权重
#define TRACK_BLACK_LEVEL     1       // 【实测】压黑线时的逻辑电平（数字版）或阈值判断
#define LINE_WIDTH_MM         18.0f   // 赛道黑线宽 1.8cm

/* ===================== 顶点 / 路口判定（三条件"与"）===================== */
#define VERTEX_CROSS_MIN      4       // 十字路口特征：≥4 路同时压黑线
#define VERTEX_DIST_TOL_MM    60.0f   // 里程容差：距理论顶点里程在 ±60mm 内才算
#define VERTEX_YAW_TOL_DEG    45.0f   // 航向容差（度），陀螺仪 Z 积分里程/角度校核

/* ===================== 电池电压检测 ===================== */
#define BAT_DIV_RATIO         (10.0f / (47.0f + 10.0f))  // 分压比 R6/(R5+R6)
#define BAT_LOW_VOLT          9.6f    // 低压报警阈值（3S 锂电，单节 3.2V 就要回充电）
#define BAT_FULL_VOLT         12.6f

/* ===================== 蓝牙速度遥测（v2.3，v2.6 扩展）===================== */
/* 收到 [go,...] 后开始每 BT_TELEM_PERIOD_MS 发一帧；[stop] 后再保持 BT_TELEM_STOP_HOLD_MS
   后自动关（[telem,1] 手动常开并扩展字段，[telem,0] 关闭）。
   普通行驶帧（原 v2.3 短帧，约 35ms@9600）：
     T:毫秒时间戳,V:平均速度(转/秒),A:倾角(度),F:RunFlag FallFlag
   慢自整定开启或 [telem,1] 手动遥测时自动扩展（约 80ms@9600）：
     T,V,A,S:斜坡后速度目标,C:角度目标,P:平均PWM,F,I:ImuFault ImuNoisy,
     B:慢自整定偏置(度),Z:trim启用 trim顶限幅
   例：T:12345,V:+0.62,A:+3.1,S:+0.50,C:+1.2,P:+45,F:10,I:00,B:+0.00,Z:10 */
#define BT_TELEM_PERIOD_MS    200     // 遥测周期 ms（5Hz）
#define BT_TELEM_TX_TIMEOUT   150     // 发送超时 ms（9600 波特下扩展帧约 80 字节约 83ms）
#define BT_TELEM_STOP_HOLD_MS 2000    // 收到 stop 后继续发遥测 2s，便于观察减速/反向/回零过程

#endif /* __APP_CONFIG_H */
