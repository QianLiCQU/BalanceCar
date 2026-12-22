/**
 * @file    pid.h
 * @brief   位置式 PID（含积分限幅、微分先行、输出偏移/限幅）
 *          与实验室平衡车教程同款封装，直接移植。
 */
#ifndef __PID_H
#define __PID_H

typedef struct
{
    /* 参数（调参改这里） */
    float Kp;
    float Ki;
    float Kd;

    float OutMax;       // 输出限幅
    float OutMin;
    float OutOffset;    // 输出偏移（克服电机死区，角度环用）
    float ErrorIntMax;  // 积分限幅
    float ErrorIntMin;
    float IntLeak;      // 积分泄漏系数(0~1)：1=普通积分；<1 时每拍自动漏掉一部分，
                        // 防积分攒出持续振荡（速度环用，2026-12-22 v1.8 新增）

    /* 状态（运行时自动维护，初始化/启停时清零） */
    float Target;       // 目标值
    float Actual;       // 实际值
    float Actual1;      // 上次实际值（微分先行用）
    float Out;          // 输出值
    float Error0;       // 本次误差
    float Error1;       // 上次误差
    float ErrorInt;     // 误差积分
} PID_t;

void PID_Init(PID_t *p);
void PID_Update(PID_t *p);

#endif
