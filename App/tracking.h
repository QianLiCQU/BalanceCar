/**
 * @file    tracking.h
 * @brief   五路灰度循迹：读传感器、算偏差、判路口
 */
#ifndef __TRACKING_H
#define __TRACKING_H

#include <stdint.h>

extern volatile uint8_t TrackSensor[5];   // 5 路状态（1=压黑线 0=离线），从左到右 0~4。v2.2：主循环写/中断读，加 volatile
extern uint16_t TrackAnalog[5];  // 5 路模拟值 0~1023（越大越黑）
extern uint8_t TrackBuf[10];     // 最近一次读到的 10 个原始字节（调试用）
extern uint8_t TrackDigital;     // 0x1A 数字状态原始字节（bit0~4，0=压黑线）
extern uint8_t TrackAnOK;        // 模拟值读取是否成功
extern uint8_t TrackRaw;         // 0x0C 寄存器原始值（调试用）
extern uint8_t TrackRaw2;        // 0x02 寄存器原始值（调试用）
extern uint8_t TrackOK;          // 0x0C 读取是否成功（1=成功）
extern uint8_t TrackOK2;         // 0x02 读取是否成功（1=成功）
extern uint8_t TrackErr;         // HAL 返回码 0=OK 1=ERROR 2=BUSY 3=TIMEOUT
extern uint8_t TrackErrC;        // I2C 错误位图（1=BERR 2=ARLO 4=AF 32=TIMEOUT）

void    Tracking_Init(void);
void    Tracking_Update(void);   // 读 5 路，刷新 TrackSensor[]
uint8_t Tracking_IsOnline(void); // 模块是否在线（I2C 有应答且近期读取成功）
uint8_t Tracking_GetMask(void);  // 五路压黑位图：bit0~4 对应左→右，1=压黑线
float   Tracking_GetError(void); // 加权偏差：负=线偏左，正=线偏右；无压线返回 0
uint8_t Tracking_IsCross(void);  // 路口/顶点特征：≥VERTEX_CROSS_MIN 路同时压线

#endif
