/**
  ******************************************************************************
  * @file    main.h
  * @brief   引脚定义与全局声明 —— BalanceCarXY2 平衡车主板
  *          MCU: STM32F407ZGT6 (LQFP144)
  ******************************************************************************
  * 引脚分配（与 PCB 网络一一对应）
  *   TB6612:  AIN1=PB13  AIN2=PB12  BIN1=PA8  BIN2=PB15  STBY=PB1
  *   PWM:     PWMA=PE13(TIM1_CH3)   PWMB=PD13(TIM4_CH2)
  *   编码器:  ENC_LA=PA15(TIM2_CH1) ENC_LB=PA1(TIM2_CH2)
  *            ENC_RA=PA6(TIM3_CH1)  ENC_RB=PA7(TIM3_CH2)
  *   I2C1:    SCL=PB6  SDA=PB7   (MPU6050)
  *   I2C2:    SCL=PB10 SDA=PB11  (五路灰度)
  *   USART2:  TX=PA2  RX=PA3     (蓝牙 HC-05, 9600)
  *   USART1:  TX=PA9  RX=PA10    (调试口, 115200)
  *   ADC1:    BAT_ADC=PA4 (IN4)
  *   OLED:    SCL=PC6  SDA=PC7   (软件 I2C, 开漏)
  *   LED:     LED1=PF6 LED2=PE5 LED3=PE6
  *   BUZ=PE3  KEY1=PC0
  *   SWD:     PA13(SWDIO) PA14(SWCLK)
  ******************************************************************************
  */
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

/* ============================ 外设句柄 ============================ */
extern ADC_HandleTypeDef  hadc1;
extern I2C_HandleTypeDef  hi2c1;
extern I2C_HandleTypeDef  hi2c2;
extern TIM_HandleTypeDef  htim1;
extern TIM_HandleTypeDef  htim2;
extern TIM_HandleTypeDef  htim3;
extern TIM_HandleTypeDef  htim4;
extern TIM_HandleTypeDef  htim6;
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;

/* ============================ 引脚宏 ============================ */
/* 电机驱动 TB6612 */
#define AIN1_Pin            GPIO_PIN_13
#define AIN1_GPIO_Port      GPIOB
#define AIN2_Pin            GPIO_PIN_12
#define AIN2_GPIO_Port      GPIOB
#define BIN1_Pin            GPIO_PIN_8
#define BIN1_GPIO_Port      GPIOA
#define BIN2_Pin            GPIO_PIN_15
#define BIN2_GPIO_Port      GPIOB
#define STBY_Pin            GPIO_PIN_1
#define STBY_GPIO_Port      GPIOB

/* 蜂鸣器 */
#define BUZ_Pin             GPIO_PIN_3
#define BUZ_GPIO_Port       GPIOE

/* LED */
#define LED1_Pin            GPIO_PIN_6
#define LED1_GPIO_Port      GPIOF
#define LED2_Pin            GPIO_PIN_5
#define LED2_GPIO_Port      GPIOE
#define LED3_Pin            GPIO_PIN_6
#define LED3_GPIO_Port      GPIOE

/* 按键 */
#define KEY1_Pin            GPIO_PIN_0
#define KEY1_GPIO_Port      GPIOC

/* OLED 软件 I2C */
#define OLED_SCL_Pin        GPIO_PIN_6
#define OLED_SCL_GPIO_Port  GPIOC
#define OLED_SDA_Pin        GPIO_PIN_7
#define OLED_SDA_GPIO_Port  GPIOC

/* ============================ 接口函数 ============================ */
void Error_Handler(void);
void MX_GPIO_Init(void);
void MX_TIM_Init(void);
void MX_I2C_Init(void);
void MX_ADC_Init(void);
void MX_USART_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
