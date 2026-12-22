/**
  ******************************************************************************
  * @file    main.c
  * @brief   BalanceCarXY2 平衡车主程序
  *          MCU: STM32F407ZGT6 @ 168MHz   编译: Keil MDK-ARM V5
  ******************************************************************************
  * 运行逻辑：
  *   TIM6 1ms 中断 → Control_Loop()（姿态解算 100Hz / 速度环 20Hz / 循迹 10Hz）
  *   主循环        → 按键启停 / 电池电压 / OLED 刷屏 / 蓝牙调参
  ******************************************************************************
  */
#include "main.h"
#include "app_config.h"
#include "pid.h"
#include "control.h"
#include "mpu6050.h"
#include "motor.h"
#include "encoder.h"
#include "tracking.h"
#include "battery.h"
#include "oled.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

/* ===== 编码器隔离诊断开关（测完务必改回 0 再烧）=====
 * 置 1：MX_TIM_Init 把 PA15/PA1/PA6/PA7 配成 AF 之后，立刻覆盖成 ANALOG。
 *       ANALOG 模式断开施密特触发器与上下拉，四根线对 MCU 完全高阻，
 *       TIM2/TIM3 也拿不到信号 —— 此时万用表量 J_M1 背面焊点，
 *       看到的就是编码器自己的真实输出，与软件无关。
 */
#define ENC_ISO_TEST   0

/* ------------------------- 私有变量 ------------------------- */
static uint8_t  oledDiv  = 0;
static char     btRxBuf[64];
static uint8_t  btRxFlag = 0;
static uint8_t  btRxByte = 0;
static uint16_t btRxCnt  = 0;
static uint16_t batDiv   = 0;
static float    batVolt  = 12.0f;

/* ------------------------- 私有函数声明 ------------------------- */
static void    SystemClock_Config(void);
static void    BT_Parse(char *pkt);
static void    I2C_Diag(void);

/* ===================== 临时诊断：I2C 总线扫描 ===================== */
/* 上电后自动扫描 I2C1 / I2C2 上所有 7 位地址，400kHz 一遍、100kHz 一遍，
   结果打在 OLED 上各停 4 秒，之后正常进主循环。           */
static void I2C_Diag(void)
{
  uint8_t a, n1, n2;
  char s1[28], s2[28], tmp[8];
  uint8_t pass;

  for (pass = 0; pass < 2; pass++)
  {
    if (pass == 1)
    {   /* 降到 100kHz 再扫一次，用于判断上拉电阻是否够 */
      HAL_I2C_DeInit(&hi2c1);  hi2c1.Init.ClockSpeed = 100000;  HAL_I2C_Init(&hi2c1);
      HAL_I2C_DeInit(&hi2c2);  hi2c2.Init.ClockSpeed = 100000;  HAL_I2C_Init(&hi2c2);
    }

    n1 = 0;  n2 = 0;
    strcpy(s1, "I2C1:");
    strcpy(s2, "I2C2:");

    for (a = 1; a < 127; a++)
    {
      if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(a << 1), 1, 2) == HAL_OK)
      {
        sprintf(tmp, " %02X", a);  strcat(s1, tmp);
        if (++n1 >= 4) break;
      }
    }
    for (a = 1; a < 127; a++)
    {
      if (HAL_I2C_IsDeviceReady(&hi2c2, (uint16_t)(a << 1), 1, 2) == HAL_OK)
      {
        sprintf(tmp, " %02X", a);  strcat(s2, tmp);
        if (++n2 >= 4) break;
      }
    }
    if (!n1) strcat(s1, " none");
    if (!n2) strcat(s2, " none");

    OLED_Clear();
    OLED_ShowString(0,  0, pass ? "100k scan" : "400k scan");
    OLED_ShowString(0, 16, s1);
    OLED_ShowString(0, 32, s2);
    OLED_ShowString(0, 48, (!n1 && !n2) ? "BOTH NONE" : "found");
    OLED_Update();
    HAL_Delay(800);            /* 2026-12-22 4000→800ms：开机等待从8秒缩到1.6秒 */
  }
}

/* =============================== main =============================== */
int main(void)
{
  HAL_Init();

  SystemClock_Config();          /* HSE 8MHz → PLL → 168MHz */

  /* 外设初始化 */
  MX_GPIO_Init();
  MX_TIM_Init();

#if ENC_ISO_TEST
  /* ---- 编码器隔离诊断：把四根编码器线从 MCU 上彻底摘掉 ---- */
  {
    GPIO_InitTypeDef gi = {0};
    gi.Pin  = GPIO_PIN_15 | GPIO_PIN_1 | GPIO_PIN_6 | GPIO_PIN_7;
    gi.Mode = GPIO_MODE_ANALOG;      /* 断开施密特触发器与上下拉，最高阻 */
    gi.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &gi);
    while (1) { }                    /* 停在这里，后面任何代码都不再碰引脚 */
  }
#endif

  MX_I2C_Init();
  MX_ADC_Init();
  MX_USART_Init();

  /* 应用层初始化 */
  OLED_Init();                   /* SSD1306 软件 I2C（提前，供 I2C 自检显示） */
  I2C_Diag();                    /* 临时诊断：I2C 总线扫描 */

  Motor_Init();                  /* PWMA/PWMB 启动（TIM1_CH3 / TIM4_CH2） */
  Encoder_Init();                /* TIM2 / TIM3 编码器模式 */
  MPU6050_Init();                /* I2C1 初始化 6050 */
  Tracking_Init();
  Control_Init();                /* 三环 PID 装初值 */

  /* 陀螺仪零偏自动标定：屏幕上提示保持静止，采样 1 秒（此刻 TIM6 还没启动，无干扰） */
  OLED_Clear();
  OLED_ShowString(0, 0,  "GYRO CAL...");
  OLED_ShowString(0, 16, "KEEP STILL!");
  OLED_Update();
  Control_GyroCalibrate();
  OLED_Clear();
  OLED_ShowString(0, 0,  "CAL OK");
  OLED_Update();

  /* 蓝牙：开 USART2 单字节接收中断 */
  HAL_UART_Receive_IT(&huart2, &btRxByte, 1);

  /* 蜂鸣器默认高（不响），LED 全灭 */
  HAL_GPIO_WritePin(BUZ_GPIO_Port, BUZ_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_RESET);

  /* 启动 1ms 控制时基 */
  HAL_TIM_Base_Start_IT(&htim6);

  /* --------------------------- 主循环 --------------------------- */
  while (1)
  {
    /* ---- 按键：K1 短按 = 启停；K1 长按(≥2s 且处于停止状态) = 角度零点示教 ---- */
    {
      static uint8_t  k1WasDown   = 0;
      static uint32_t k1PressTick = 0;
      uint8_t  k1Down = (HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_RESET);

      if (k1Down && !k1WasDown) { k1PressTick = HAL_GetTick(); }   /* 按下沿：计时 */
      if (!k1Down && k1WasDown)                                    /* 松开沿：按时长分派 */
      {
        uint32_t dt = HAL_GetTick() - k1PressTick;
        if (dt >= 2000 && !RunFlag)
        {
          /* 长按示教零点：手扶车身停在真实平衡点，采样 1 秒 */
          OLED_Clear();
          OLED_ShowString(0, 0,  "ZERO TEACH...");
          OLED_ShowString(0, 16, "HOLD BALANCE!");
          OLED_Update();
          Control_AngleTeachZero();
          OLED_Clear();
          OLED_Printf(0, 0,  "ZERO OK");
          OLED_Printf(0, 16, "trim:%+06.2f", Control_GetZeroTrim());
          OLED_Update();
        }
        else if (dt >= 30)
        {
          if (!RunFlag) { Control_Start(); } else { Control_Stop(); }
        }
      }
      k1WasDown = k1Down;
    }

    /* ---- 电池电压：每 200 次主循环测一次 ---- */
    if (++batDiv >= 200)
    {
      batDiv = 0;
      batVolt = Battery_GetVoltage();
      if (batVolt < BAT_LOW_VOLT)
      {
        HAL_GPIO_TogglePin(LED3_GPIO_Port, LED3_Pin);
      }
    }

    /* ---- OLED 降频刷新（约每 40 次主循环）---- */
    if (++oledDiv >= 40)
    {
      oledDiv = 0;
      Tracking_Update();          /* 真正去 I2C2 读灰度模块（之前漏了这句） */
      OLED_Clear();
      OLED_Printf(0,  0, "A:%+05.1f T:%+04.1f", Angle, AnglePID.Target);
      OLED_Printf(0, 16, "V:%+05.2f S:%+04.2f", AveSpeed, SpeedPID.Target);
      /* 第三行：左右 PWM 输出 + 运行/倒地标志（编码器寄存器已验证，功成身退） */
      OLED_Printf(0, 32, "P:%+4d/%+4d F%d%d",
                  (int)LeftPWM, (int)RightPWM, (int)RunFlag, (int)FallFlag);
      /* 第二行：TIM2 计数器 / 四根引脚电平 / TIM3 计数器 */
      OLED_Printf(0, 48, "C1:%05d L%d%d%d%d C2:%05d",
                  (int)(TIM2->CNT & 0xFFFF),
                  (GPIOA->IDR & GPIO_PIN_15) ? 1 : 0,   /* 左 A */
                  (GPIOA->IDR & GPIO_PIN_1)  ? 1 : 0,   /* 左 B */
                  (GPIOA->IDR & GPIO_PIN_6)  ? 1 : 0,   /* 右 A */
                  (GPIOA->IDR & GPIO_PIN_7)  ? 1 : 0,   /* 右 B */
                  (int)(TIM3->CNT & 0xFFFF));
      OLED_Update();
    }

    /* ---- 运行指示灯 ---- */
    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, RunFlag ? GPIO_PIN_SET : GPIO_PIN_RESET);

    /* ---- 蓝牙调参包 ---- */
    if (btRxFlag)
    {
      BT_Parse(btRxBuf);
      btRxFlag = 0;
    }
  }
}

/* =============================== 系统时钟 =============================== */
static void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /* HSE 8MHz，PLL: M=8 N=336 P=2 Q=7 → SYSCLK 168MHz */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM       = 8;
  RCC_OscInitStruct.PLL.PLLN       = 336;
  RCC_OscInitStruct.PLL.PLLP       = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ       = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) { Error_Handler(); }

  RCC_ClkInitStruct.ClockType      = (RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                                      RCC_CLOCKTYPE_PCLK1  | RCC_CLOCKTYPE_PCLK2);
  RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;      /* HCLK  = 168MHz */
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;        /* PCLK1 =  42MHz */
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;        /* PCLK2 =  84MHz */
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) { Error_Handler(); }

  /* RevZ 及以上版本芯片支持 ART 预取 */
  if (HAL_GetREVID() >= 0x1001)
  {
    __HAL_FLASH_PREFETCH_BUFFER_ENABLE();
  }
}

/* =============================== 中断回调 =============================== */
/** TIM6 更新中断：1ms，控制主循环 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    Control_Loop();
  }
}

/** USART2 单字节接收：遇 ']' 收齐一帧 */
/** 指令帧合法字符白名单：字母/数字/ , + - . _ */
static uint8_t BT_CharOK(uint8_t c)
{
  if (c >= 'a' && c <= 'z') { return 1; }
  if (c >= 'A' && c <= 'Z') { return 1; }
  if (c >= '0' && c <= '9') { return 1; }
  if (c == ',' || c == '+' || c == '-' || c == '.' || c == '_') { return 1; }
  return 0;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    /* 宽松帧收集：白名单字符一律收（不要求必须以 '[' 开头——
       串口空闲后第一个字节易丢，'[' 丢了整条指令照样能解析），
       乱码字符清空重来，']' 结束一帧。 */
    if (btRxByte == '[')
    {
      btRxCnt = 0;
      btRxBuf[btRxCnt++] = (char)btRxByte;
    }
    else if (btRxByte == ']')
    {
      if (btRxCnt > 0)
      {
        btRxBuf[btRxCnt] = '\0';
        btRxFlag = 1;
      }
      btRxCnt = 0;
    }
    else if (BT_CharOK(btRxByte))
    {
      if (btRxCnt < sizeof(btRxBuf) - 1)
      {
        btRxBuf[btRxCnt++] = (char)btRxByte;
      }
    }
    /* 乱码字节：直接跳过（2026-12-22 由"整帧丢弃"改为"忽略"——
       电机噪声打坏一个字节不再杀掉整条指令，strstr 解析容忍帧内杂音） */
    HAL_UART_Receive_IT(&huart2, &btRxByte, 1);
  }
}

/** USART 错误回调：清标志并重新挂接收，避免一次噪声就断流 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    btRxCnt = 0;
    HAL_UART_Receive_IT(&huart2, &btRxByte, 1);
  }
}

/* =============================== 辅助函数 =============================== */
/** 蓝牙回显：指令执行后回发 OK，手机端可直接确认收到 */
static void BT_Ack(const char *msg)
{
  HAL_UART_Transmit(&huart2, (uint8_t *)msg, (uint16_t)strlen(msg), 50);
}

/** 蓝牙指令解析：关键词检索式（容忍帧首 '[' 丢失），执行后回显。
 *  支持：[go,±速度] / [turn,±差速] / [stop] / [slider,名字,值] / [task,编号] */
static void BT_Parse(char *pkt)
{
  char *p;
  char  ack[40];

  if ((p = strstr(pkt, "go,")) != NULL)
  {
    /* [go,+1.5] 前进 1.5 转/秒；负值后退 */
    float v = (float)atof(p + 3);
    Control_SetSpeedTarget(v);
    snprintf(ack, sizeof(ack), "OK go %+0.2f\r\n", (double)v);
    BT_Ack(ack);
  }
  else if ((p = strstr(pkt, "turn,")) != NULL)
  {
    /* [turn,+20] 转向差速偏移，正/负=左右；[turn,0] 回正 */
    int d = atoi(p + 5);
    Control_SetSteer((int16_t)d);
    snprintf(ack, sizeof(ack), "OK turn %d\r\n", d);
    BT_Ack(ack);
  }
  else if (strstr(pkt, "stop") != NULL)
  {
    Control_StopMove();
    BT_Ack("OK stop\r\n");
  }
  else if ((p = strstr(pkt, "slider,")) != NULL)
  {
    /* [slider,AngleKp,5.2] */
    char *name = strtok(p + 7, ",");
    char *val  = strtok(NULL, "]");
    float v;
    if (name == NULL || val == NULL) { return; }
    v = (float)atof(val);

    if      (!strcmp(name, "AngleKp"))  { AnglePID.Kp = v; }
    else if (!strcmp(name, "AngleKi"))  { AnglePID.Ki = v; }
    else if (!strcmp(name, "AngleKd"))  { AnglePID.Kd = v; }
    else if (!strcmp(name, "SpeedKp"))  { SpeedPID.Kp = v; }
    else if (!strcmp(name, "SpeedKi"))  { SpeedPID.Ki = v; }
    else if (!strcmp(name, "SpeedKd"))  { SpeedPID.Kd = v; }
    else if (!strcmp(name, "TrackKp"))  { TrackPID.Kp = v; }
    else if (!strcmp(name, "Offset"))   { AnglePID.OutOffset = v; }

    snprintf(ack, sizeof(ack), "OK %s %0.2f\r\n", name, (double)v);
    BT_Ack(ack);
  }
  else if ((p = strstr(pkt, "task,")) != NULL)
  {
    TaskID = (uint8_t)atoi(p + 5);
    snprintf(ack, sizeof(ack), "OK task %d\r\n", (int)TaskID);
    BT_Ack(ack);
  }
}

/* =============================== 错误处理 =============================== */
void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
  while (1)
  {
  }
}
#endif
