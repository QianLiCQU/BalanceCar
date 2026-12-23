/**
 * @file    control.h
 * @brief   平衡车控制核心：姿态解算 + 串级三环 + 循迹差速 + 巡线状态机 + 顶点检测
 */
#ifndef __CONTROL_H
#define __CONTROL_H

#include "pid.h"
#include <stdint.h>

/* 运行状态（v2.2：中断/主循环共享，加 volatile） */
extern volatile uint8_t  RunFlag;        // 1=PID运行 0=停止
extern volatile uint8_t  FallFlag;       // 1=倒地

/* 姿态 */
extern float Angle;             // 互补滤波后的俯仰角（度）
extern float AngleAcc;          // 加速度计算的俯仰角
extern float Yaw;               // 航向角（度，Z 轴积分）

/* 速度（输出轴 转/秒） */
extern float LeftSpeed, RightSpeed;
extern float AveSpeed, DifSpeed;

/* PWM */
extern int16_t LeftPWM, RightPWM;
extern int16_t AvePWM,  DifPWM;

/* 编码器原始脉冲（50ms 周期内的增量，屏幕诊断用） */
extern int16_t LeftDeltaDbg, RightDeltaDbg;

/* 里程（mm，编码器累计） */
extern float Odometer;

/* 三环 PID（main/OLED/蓝牙 调参用） */
extern PID_t AnglePID;
extern PID_t SpeedPID;
extern PID_t TrackPID;

/* 巡线状态机 */
typedef enum
{
    CAR_IDLE = 0,   // 待命（未启动）
    CAR_RUN,        // 循迹行进中
    CAR_VERTEX,     // 到达顶点（声光提示瞬间）
    CAR_DONE,       // 任务完成，停车
} CarState_e;
extern volatile CarState_e CarState;
extern volatile uint8_t    TaskID;        // 当前任务 1~4
extern volatile uint8_t    VertexCount;   // 已过的顶点数

void Control_Init(void);        // 上电初始化（给 PID 装初值）
void Control_GyroCalibrate(void); // 陀螺仪零偏自动标定（调用期间车必须静止，约 1 秒）
void Control_AngleTeachZero(void); // 角度零点一键示教（K1 长按，手扶平衡点静止 1 秒）
float Control_GetZeroTrim(void);   // 读取当前示教零点补偿值（OLED 显示用）
void Control_Start(void);       // 启动（清 PID + RunFlag=1）
void Control_Stop(void);        // 停止（RunFlag=0，电机停）
void Control_Loop(void);        // 1ms 调用一次（在 TIM6 中断回调里）

/* 遥控（蓝牙） */
void Control_SetSpeedTarget(float t); // 速度目标（转/秒），正=前进 负=后退
void Control_SetSteer(int16_t d);     // 转向差速偏移，正/负=左右
void Control_StopMove(void);          // 停车：速度目标与转向清零

#endif
