/**
 * @file    pid.c
 * @brief   位置式 PID 实现（移植自实验室平衡车教程）
 */
#include "pid.h"

/** 初始化/启停时调用：清空所有运行状态，避免遗留参数影响本次启动 */
void PID_Init(PID_t *p)
{
    p->Target   = 0;
    p->Actual   = 0;
    p->Actual1  = 0;
    p->Out      = 0;
    p->Error0   = 0;
    p->Error1   = 0;
    p->ErrorInt = 0;
}

/** 一步完成 PID 计算与状态更新（在控制周期里调用） */
void PID_Update(PID_t *p)
{
    /* 误差传递 */
    p->Error1 = p->Error0;
    p->Error0 = p->Target - p->Actual;

    /* 积分（仅 Ki≠0 时累加；IntLeak<1 时为泄漏积分，每拍漏掉一部分防振荡） */
    if (p->Ki != 0)
    {
        p->ErrorInt = p->ErrorInt * p->IntLeak + p->Error0;
        if (p->ErrorInt > p->ErrorIntMax) p->ErrorInt = p->ErrorIntMax;
        if (p->ErrorInt < p->ErrorIntMin) p->ErrorInt = p->ErrorIntMin;
    }
    else
    {
        p->ErrorInt = 0;
    }

    /* 位置式 PID：微分先行（Kd 作用于实际值变化，避免目标突变引起微分冲击） */
    p->Out = p->Kp * p->Error0
           + p->Ki * p->ErrorInt
           - p->Kd * (p->Actual - p->Actual1);

    /* 输出偏移（克服电机死区） */
    if (p->Out > 0) p->Out += p->OutOffset;
    if (p->Out < 0) p->Out -= p->OutOffset;

    /* 输出限幅 */
    if (p->Out > p->OutMax) p->Out = p->OutMax;
    if (p->Out < p->OutMin) p->Out = p->OutMin;

    /* 实际值传递 */
    p->Actual1 = p->Actual;
}
