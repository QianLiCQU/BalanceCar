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
extern volatile uint8_t  ImuFaultFlag;   // v2.5：IMU 连续读失败，已硬停
extern volatile uint8_t  ImuNoisyFlag;   // v2.5：IMU 加速度/角度异常（仅冻结慢自整定）
extern volatile uint8_t  ImuInitFailFlag;// v2.6：开机 MPU 初始化/标定失败，禁止启动（需复位重试）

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
uint8_t Control_GyroCalibrate(void); // 陀螺仪零偏自动标定（静止约 1 秒）；返回 1=成功
uint8_t Control_AngleTeachZero(void); // 角度零点一键示教（K1 长按，手扶平衡点静止 1 秒）；1=成功
float Control_GetZeroTrim(void);   // 读取当前示教零点补偿值（OLED 显示用）
uint8_t Control_GetZeroLoaded(void);   // v2.8.1：上电是否从 Flash 成功恢复过零点
uint8_t Control_GetZeroTeachErr(void); // v2.8.1：最近一次示教失败原因 1=采样不足 2=不稳 3=超范围 4=保存失败
void Control_Start(void);       // 启动（清 PID + RunFlag=1）
void Control_Stop(void);        // 停止（RunFlag=0，电机停）
void Control_Loop(void);        // 1ms 调用一次（在 TIM6 中断回调里）

/* 遥控（蓝牙） */
float Control_SetSpeedTarget(float t); // 速度目标（转/秒），正=前进 负=后退；返回实际限幅后的值
void Control_SetSteer(int16_t d);     // 转向差速偏移，正/负=左右
void Control_StopMove(void);          // 停车：速度目标与转向清零

/* v2.6 重心/配平慢速自整定（PR #1 合并） */
float   Control_GetAngleTrim(void);     // 当前配平偏置（度）
uint8_t Control_GetTrimEnabled(void);   // 是否启用
uint8_t Control_GetTrimClamped(void);   // 是否顶到限幅
void    Control_SetTrimEnable(uint8_t en); // 1=开启（运行中保留偏置，停机时清零重学）；0=关闭并渐退回零

/* v2.7 循迹模式（默认关；[line,1] 开 / [line,0] 关） */
void    Control_SetTrackEnable(uint8_t en); // 1=启用差速循迹，0=旁路循迹（仅保留手动 turn）
uint8_t Control_GetTrackEnabled(void);      // 当前是否启用循迹

/* v2.8 循迹参数在线可调（供蓝牙 [slider,...] 使用，越界自动夹紧/拒绝） */
void    Control_SetTrackSpeedMax(float v);      // 循迹模式速度上限（0.2~1.0 转/秒）
float   Control_GetTrackSpeedMax(void);
void    Control_SetTrackOutMax(float v);        // 差速限幅（20~80）
void    Control_SetTrackLostHoldTicks(uint8_t n); // 丢线保持时间（0~10，每单位100ms；默认由 TRACK_LOST_HOLD_MS=250ms 控制）

#endif
