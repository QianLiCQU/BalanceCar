/**
  ******************************************************************************
  * @file    i2c.c
  * @brief   I2C1 (PB6/PB7, MPU6050) + I2C2 (PB10/PB11, 五路灰度)
  ******************************************************************************
  * 注意：PB10/PB11 在 F407 数据手册中标注 FT（5V 容忍），
  *       灰度模块 5V 供电 + 5V 上拉是允许的用法（I2C 开漏总线）。
  ******************************************************************************
  */
#include "i2c.h"

I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;

static void I2C_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* PB6 = I2C1_SCL, PB7 = I2C1_SDA (AF4, 开漏) */
  GPIO_InitStruct.Pin       = GPIO_PIN_6 | GPIO_PIN_7;
  GPIO_InitStruct.Mode      = GPIO_MODE_AF_OD;
  GPIO_InitStruct.Pull      = GPIO_PULLUP;
  GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* PB10 = I2C2_SCL, PB11 = I2C2_SDA (AF4, 开漏) */
  GPIO_InitStruct.Pin       = GPIO_PIN_10 | GPIO_PIN_11;
  GPIO_InitStruct.Mode      = GPIO_MODE_AF_OD;
  GPIO_InitStruct.Pull      = GPIO_PULLUP;
  GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF4_I2C2;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

void MX_I2C_Init(void)
{
  I2C_GPIO_Init();

  __HAL_RCC_I2C1_CLK_ENABLE();
  hi2c1.Instance             = I2C1;
  hi2c1.Init.ClockSpeed      = 400000;
  hi2c1.Init.DutyCycle       = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1     = 0;
  hi2c1.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2     = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK) { Error_Handler(); }

  __HAL_RCC_I2C2_CLK_ENABLE();
  hi2c2.Instance             = I2C2;
  hi2c2.Init.ClockSpeed      = 100000;   /* 灰度模块内部是 MCU 软 I2C 从机，400k 撑不住 */
  hi2c2.Init.DutyCycle       = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1     = 0;
  hi2c2.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2     = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK) { Error_Handler(); }
}

/* 循迹模块 I2C2 异常时的总线恢复：
 * 从机若在传输中途卡住并拉住 SDA/SCL，HAL 的 I2C 会一直等 BUSY 直到超时。
 * 这里把 PB10/PB11 临时切成开漏 GPIO，发 9 个 SCL 脉冲 + 一个 STOP，
 * 再把引脚切回 I2C2 复用并重置 I2C2 外设。只碰 I2C2，不影响 I2C1(MPU6050)。 */
void I2C2_BusRecover(void)
{
  GPIO_InitTypeDef gi = {0};

  HAL_I2C_DeInit(&hi2c2);              /* 关 I2C2 外设，释放对 PB10/PB11 的控制 */

  __HAL_RCC_GPIOB_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10 | GPIO_PIN_11, GPIO_PIN_SET);
  gi.Pin   = GPIO_PIN_10 | GPIO_PIN_11;
  gi.Mode  = GPIO_MODE_OUTPUT_OD;
  gi.Pull  = GPIO_PULLUP;
  gi.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOB, &gi);

  /* 9 个时钟脉冲：让卡在半字节的从机把 SDA 放掉 */
  for (uint8_t i = 0; i < 9; i++)
  {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
    HAL_Delay(1);
  }

  /* 补一个 STOP：SCL 高时 SDA 由低变高 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
  HAL_Delay(1);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_RESET);
  HAL_Delay(1);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_SET);
  HAL_Delay(1);

  /* 还原为 I2C2 开漏复用功能 */
  gi.Mode      = GPIO_MODE_AF_OD;
  gi.Pull      = GPIO_PULLUP;
  gi.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
  gi.Alternate = GPIO_AF4_I2C2;
  HAL_GPIO_Init(GPIOB, &gi);

  HAL_I2C_Init(&hi2c2);
}
