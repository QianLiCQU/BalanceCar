/**
  ******************************************************************************
  * @file    oled.h
  * @brief   SSD1306 128x64 OLED 驱动（软件 I2C：PC6=SCL, PC7=SDA）
  ******************************************************************************
  * 使用方式：
  *   OLED_Init();  OLED_Clear();
  *   OLED_Printf(0, 0, "A:%+05.1f", Angle);   // x 像素, y 像素（8 的倍数）
  *   OLED_Update();                           // 刷屏
  ******************************************************************************
  */
#ifndef __OLED_H
#define __OLED_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

void OLED_Init(void);
void OLED_Clear(void);
void OLED_Update(void);
void OLED_Printf(uint8_t x, uint8_t y, const char *fmt, ...);
void OLED_ShowString(uint8_t x, uint8_t y, const char *str);
void OLED_SetPixel(uint8_t x, uint8_t y, uint8_t on);

#ifdef __cplusplus
}
#endif

#endif /* __OLED_H */
