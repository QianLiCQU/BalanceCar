/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   普通 GPIO 初始化（电机方向 / STBY / 蜂鸣器 / LED / 按键 / OLED 软I2C）
  ******************************************************************************
  */
#include "gpio.h"

void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* 时钟 */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();

  /* 上电默认电平：先写 ODR 再配输出，避免插电瞬间误动作 */
  HAL_GPIO_WritePin(GPIOB, AIN1_Pin | AIN2_Pin | BIN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, BIN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, STBY_Pin, GPIO_PIN_SET);      /* TB6612 使能 */
  HAL_GPIO_WritePin(GPIOE, BUZ_Pin, GPIO_PIN_SET);       /* 蜂鸣器高电平不响 */
  HAL_GPIO_WritePin(GPIOF, LED1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOE, LED2_Pin | LED3_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOC, OLED_SCL_Pin | OLED_SDA_Pin, GPIO_PIN_SET);

  /* --- 电机方向：PB13(AIN1) PB12(AIN2) PA8(BIN1) PB15(BIN2) --- */
  GPIO_InitStruct.Pin   = AIN1_Pin | AIN2_Pin | BIN2_Pin;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  GPIO_InitStruct.Pin   = BIN1_Pin;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* --- STBY --- */
  GPIO_InitStruct.Pin   = STBY_Pin;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* --- 蜂鸣器 --- */
  GPIO_InitStruct.Pin   = BUZ_Pin;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* --- LED1(PF6) / LED2(PE5) / LED3(PE6) --- */
  GPIO_InitStruct.Pin   = LED1_Pin;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  GPIO_InitStruct.Pin   = LED2_Pin | LED3_Pin;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* --- 按键 K1：PC0 输入上拉（按下接地） --- */
  GPIO_InitStruct.Pin  = KEY1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* --- OLED 软件 I2C：PC6=SCL PC7=SDA，开漏 + 内部上拉 --- */
  GPIO_InitStruct.Pin   = OLED_SCL_Pin | OLED_SDA_Pin;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull  = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
}
