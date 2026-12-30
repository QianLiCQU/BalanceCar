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

/* ===================== 速度环 PID ===================== */
#define SPEED_KP              2.0f   // v1.9：回到v1.5定稿值（站立最稳）
#define SPEED_KI              0.0f   // v1.9：泄漏积分实验否决（v1.8仍振荡+单边漂移）——根因指向卡滞轮机械不对称，积分清零
#define SPEED_KD              0.0f
#define SPEED_OUT_MAX         6.0f   // 2026-12-22 4→6：提升抗推恢复力（a=g·tan6°≈1.03m/s²），Ki 已压低不会猛冲
#define SPEED_OUT_MIN        (-6.0f)
#define SPEED_INT_MAX         20.0f  // v1.8：配合泄漏积分收紧（Ki0.1×20=2°上限）
#define SPEED_INT_MIN        (-20.0f)
#define SPEED_INT_LEAK        0.9f   // 积分泄漏系数（Ki=0时不起作用，保留待用）
#define SPEED_BRAKE_DB        0.3f   // v2.0 分段刹车死区：速度误差≤0.3转/s 时刹车不插手（站立区安静）
#define SPEED_BRAKE_KP        3.0f   // v2.1 4→3：配合平滑判定，点头更柔和
#define SPEED_TARGET_RAMP     0.05f  // 目标速度斜坡：每50ms最多变化0.05转/s（=1转/s²加速度指令）
#define SPEED_STOP_RAMP       0.05f  // 受控停车斜坡：命令为0时每50ms最多降0.05转/s（1转/s²）
                                      // 与物理组仿真一致；保留斜坡，不直接清 Target 造成急刹
#define SPEED_CMD_MAX         3.0f   // 遥控速度指令通用上限（转/秒）；循迹模式下另受 TRACK_SPEED_MAX 限制

/* ===================== 重心/配平慢速自整定（v2.6） =====================
   固定零点/固定 offset 对重心变化无适应：纯 P 速度环必须靠稳态速度误差换取配平角，
   电池一挪方向就会从“前冲”变“后冲”。这里新增 s_angleTrim 慢偏置（度），
   只在零速命令且不饱和、IMU 正常、角度不大时慢慢学，叠加到角度目标上。
   不恢复旧 SPEED_KI（历史 0.1 泄漏积分曾极限环），它是独立、限幅、慢速的配平补偿。
   安全：默认关闭（v2.6：未实车验证前保持原手感）；[trim,1] 开启，
   [trim,0] 关闭学习并在运行中缓慢回零；停机时立即清零；重新示教零点也会清零。 */
#define SPEED_TRIM_ENABLE      0       // v2.6 默认关闭，上车先保持 v2.4/v2.5 站立手感；
                                      // 需要用时蓝牙发 [trim,1] 或改这里为 1（实车验证后再考虑默认开）
#define SPEED_TRIM_KI          0.05f   // deg / (rev/s) / 50ms 更新
#define SPEED_TRIM_RATE        0.015f  // 每 50ms 最多变化 0.015°（=0.3°/s，很慢）
#define SPEED_TRIM_MAX         2.5f    // 偏置限幅（度），覆盖 ±1~2° 重心偏置并留余量
#define SPEED_TRIM_DEADBAND    0.08f   // 速度误差死区（rev/s），小抖动不学
#define SPEED_TRIM_E_MAX       1.0f    // 误差超过此值（大瞬态）不学
#define SPEED_TRIM_OUT_GUARD   5.7f    // 速度环输出接近 ±6° 饱和时不学（抗饱和）
#define SPEED_TRIM_ANGLE_MAX   15.0f   // 车身倾角超过此值（可能正在倒）不学
#define SPEED_TRIM_ZERO_RATE   0.05f   // 关闭自整定时每 50ms 最多回零 0.05°（1°/s），避免阶跃带倒

/* 前进起步助推（v2.4）：静摩擦/电机死区偶尔让起步时 1~2° 的倾角指令不够，
   表现为原地平衡不滚、手推一下才开始匀速走。收到 go 的瞬间额外加一份前倾角，
   速度一起来（>DONE）或超时（1s）就撤掉，只作用于前进方向，站立/匀速不受影响 */
#define SPEED_START_KICK_DEG        1.5f   // 起步附加倾角（度）
#define SPEED_START_KICK_DONE       0.15f  // 平滑速度超过此值认为已起步（转/秒）
#define SPEED_START_KICK_TIMEOUT    20     // 最长助推拍数（50ms/拍 → 1.0s）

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
#define TRACK_KP              16.0f   // v2.8：仿真推荐区间 14~18，首测 16
#define TRACK_KI              0.0f    // 位置环不加积分：弯道上会滞后 + 出弯超调
#define TRACK_KD              4.0f    // v2.8：仿真推荐区间 4~8，首测 4（超前校正/阻尼，补偿 100ms 周期滞后）
#define TRACK_OUT_MAX         50.0f   // 差速修正量限幅（仿真保持 50；可用 [slider,TrackOutMax,x] 改 20~80）
#define TRACK_OUT_MIN        (-50.0f)
#define TRACK_INT_MAX         20.0f
#define TRACK_INT_MIN        (-20.0f)
#define TRACK_SPEED_MAX       1.05f   // v2.8.4：0.8→1.05 转/秒（约 +1/3，约 0.21m/s），正常循迹稍快
#define TRACK_SPEED_MAX_LIMIT 1.30f   // v2.8.4：循迹速度上限的运行时安全上限（原 1.0 会限制提速；仿真 >=1.2 余量变窄，慎调）
#define TRACK_SPEED_MAX_MIN   0.2f    // v2.8：运行时最低速度上限
#define TRACK_AUTO_SPEED      0.6f    // v2.8.6：[line,1] 自动循迹速度（转/秒）；仅 K1 运动模式下接受
#define TRACK_LOST_STOP_TICKS 3       // v2.8：循迹模式连续丢线 3×100ms=300ms → Control_StopMove() 受控停车
#define TRACK_LOST_HOLD_TICKS 1       // v2.8：丢线首拍(100ms)保持上一拍舵量，桥接传感器瞬时盲区/抖动；0=立即撤舵
#define TRACK_SAMPLE_PERIOD_MS 20     // v2.7：主循环灰度采样周期（约 28ms/次含 I2C 耗时）

/* 差速方向：control.c 里 LeftPWM=Ave+DifPWM/2，RightPWM=Ave-DifPWM/2。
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
