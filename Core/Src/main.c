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
#include <math.h>

/* ===== 编码器隔离诊断开关（测完务必改回 0 再烧）=====
 * 置 1：MX_TIM_Init 把 PA15/PA1/PA6/PA7 配成 AF 之后，立刻覆盖成 ANALOG。
 *       ANALOG 模式断开施密特触发器与上下拉，四根线对 MCU 完全高阻，
 *       TIM2/TIM3 也拿不到信号 —— 此时万用表量 J_M1 背面焊点，
 *       看到的就是编码器自己的真实输出，与软件无关。
 */
#define ENC_ISO_TEST   0

/* ------------------------- 私有变量 ------------------------- */
static uint8_t  oledDiv  = 0;
static uint16_t batDiv   = 0;
static float    batVolt  = 12.0f;
static uint32_t trackTick = 0;   /* v2.7：灰度采样节拍（独立于 OLED/BT 阻塞） */
/* v2.6 遥测开关（继承 PR #1）：
   - 收到 go：开；收到 stop：再保持 BT_TELEM_STOP_HOLD_MS（默认 2s）后自动关，
     这样能观察减速/反向过程；
   - 手动 [telem,1] 常开（不被 stop 自动关），[telem,0] 关闭。
   普通 go/stop 遥测发短帧（约 35ms@9600）；[telem,1] 或开启慢自整定时发扩展帧。 */
static uint8_t  btTelemOn = 0;
static uint8_t  btTelemManual = 0;
static uint8_t  btTelemStopHold = 0;
static uint32_t btTelemStopTick = 0;
static uint32_t btTelemLastTick = 0;

/* ------------------------- 蓝牙接收环形缓冲（v2.2） -------------------------
   USART2 中断只负责把字节塞进环形缓冲；主循环 BT_Poll() 取字节、切帧、解析。
   v2.2 重做原因：之前"指令要发很多次"——①错误回调里把没收完的半条指令清掉了
   （电机噪声触发一次 ORE，整帧就没了）②帧只在收到 ']' 时才提交，']' 被噪声
   打掉同样整帧丢 ③主循环忙（OLED刷屏/BT_Ack 阻塞发回显）期间无缓冲 ④TIM6
   控制中断优先级比 USART2 高，最长可挡 1~2ms，9600 波特下会丢字节。
   现在：环形缓冲 + 空闲超时成帧 + 错误回调不清帧 + UART 中断最高优先级。 */
#define BT_RING_SIZE    64
#define BT_IDLE_FLUSH_MS 30     /* 字节流静止 30ms 视为一帧结束（']'丢了也能解析） */

static volatile uint8_t  btRing[BT_RING_SIZE];
static volatile uint8_t  btRingHead = 0;
static volatile uint8_t  btRingTail = 0;
static volatile uint32_t btLastRxTick = 0;
static uint8_t           btRxByte = 0;

/* ------------------------- 私有函数声明 ------------------------- */
static void    SystemClock_Config(void);
static void    BT_Parse(char *pkt);
static void    BT_Poll(void);
static void    BT_Telemetry(void);

/* =============================== main =============================== */
int main(void)
{
  HAL_Init();

  /* v2.2：SysTick 提到最高优先级（0）。HAL 的 I2C 超时靠 HAL_GetTick() 计时，
     原来 SysTick=15 比 TIM6(0) 低 → 在控制中断里读 MPU 若总线卡死，超时永远
     不触发、整机冻结。现在 SysTick 能打断 TIM6，超时正常生效。 */
  HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);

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
  OLED_Init();                   /* SSD1306 软件 I2C */
  /* v2.2：已删除开机 I2C 扫描 I2C_Diag()——当初为排查上拉电阻而写，
     两台设备早已确认；它还会把 I2C1 留在 100kHz（MPU 读 4 倍慢）。
     删掉后 I2C1 按设计 400kHz 运行，开机也快约 1.6 秒。 */

  Motor_Init();                  /* PWMA/PWMB 启动（TIM1_CH3 / TIM4_CH2） */
  Encoder_Init();                /* TIM2 / TIM3 编码器模式 */
  uint8_t mpuReady = MPU6050_Init();  /* v2.6：I2C1 初始化 6050，返回 1=成功 */
  Tracking_Init();
  Control_Init();                /* 三环 PID 装初值 */

  /* 陀螺仪零偏自动标定：屏幕上提示保持静止，采样 1 秒（此刻 TIM6 还没启动，无干扰）
     v2.6：MPU 初始化失败或标定有效样本不足 → 置 ImuInitFailFlag，禁止启动（复位再试） */
  OLED_Clear();
  if (!mpuReady)
  {
    OLED_ShowString(0, 0,  "MPU INIT ERR");
    OLED_ShowString(0, 16, "FIX MPU / WIRING");
    OLED_Update();
    ImuInitFailFlag = 1;
    ImuFaultFlag = 1;
    HAL_Delay(1200);
  }
  else
  {
    OLED_ShowString(0, 0,  "GYRO CAL...");
    OLED_ShowString(0, 16, "KEEP STILL!");
    OLED_Update();
    uint8_t calOk = Control_GyroCalibrate();   /* 有效样本不足会返回 0 */
    OLED_Clear();
    if (calOk)
    {
      OLED_ShowString(0, 0,  "CAL OK");
      /* v2.8.1：开机显示从 Flash 恢复的零点，断电上电核对是否记住 */
      OLED_Printf(0, 16, "Z:%+05.2f %s", Control_GetZeroTrim(),
                  Control_GetZeroLoaded() ? "OK" : "--");
    }
    else
    {
      OLED_ShowString(0, 0,  "CAL ERR");
      OLED_ShowString(0, 16, "CHECK MPU/STILL");
    }
    OLED_Update();
    if (!calOk)
    {
      ImuInitFailFlag = 1;
      ImuFaultFlag = 1;
    }
    HAL_Delay(calOk ? 700 : 800);
  }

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
          uint8_t zeroOk = Control_AngleTeachZero();   /* v2.6：样本不足不写 Flash */
          OLED_Clear();
          if (zeroOk)
          {
            OLED_Printf(0, 0,  "ZERO OK");
            OLED_Printf(0, 16, "trim:%+06.2f", Control_GetZeroTrim());
            OLED_ShowString(0, 32, "FLASH VERIFIED");
          }
          else
          {
            uint8_t err = Control_GetZeroTeachErr();
            OLED_ShowString(0, 0, "ZERO ERR");
            if (err == 1)      { OLED_ShowString(0, 16, "MPU/STILL"); }
            else if (err == 2) { OLED_ShowString(0, 16, "HOLD STILL"); }
            else if (err == 3) { OLED_ShowString(0, 16, "TILT RANGE"); }
            else               { OLED_ShowString(0, 16, "FLASH FAIL"); }
            OLED_ShowString(0, 32, "ZERO UNCHANGED");
          }
          OLED_Update();
          HAL_Delay(1200);   /* v2.8.1：让示教结果/失败原因留在屏幕上看清再回主界面 */
        }
        else if (dt >= 30)
        {
          if (!RunFlag) { Control_Start(); }
          else
          {
            Control_Stop();
            /* v2.8.6：关闭 K1 后不保留运动指令与自动遥测 */
            btTelemOn = 0;
            btTelemManual = 0;
            btTelemStopHold = 0;
          }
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

    /* ---- v2.7：灰度采样独立定时（约 20ms 触发一次，含 I2C 阻塞约 28ms/次），
               不受 OLED 刷新或蓝牙阻塞影响，给 100ms 循迹环更新鲜的偏差 ---- */
    {
      uint32_t nowTick = HAL_GetTick();
      if ((nowTick - trackTick) >= TRACK_SAMPLE_PERIOD_MS)
      {
        trackTick = nowTick;
        Tracking_Update();
      }
    }

    /* ---- OLED 降频刷新（约每 40 次主循环）---- */
    if (++oledDiv >= 40)
    {
      oledDiv = 0;
      OLED_Clear();
      OLED_Printf(0,  0, "A:%+05.1f T:%+04.1f", Angle, AnglePID.Target);
      OLED_Printf(0, 16, "V:%+05.2f S:%+04.2f", AveSpeed, SpeedPID.Target);
      /* 第三行：左右 PWM 输出 + 运行/倒地标志（编码器寄存器已验证，功成身退） */
      OLED_Printf(0, 32, "P:%+4d/%+4d F%d%d",
                  (int)LeftPWM, (int)RightPWM, (int)RunFlag, (int)FallFlag);
      /* 第四行（v2.6）：IMU 故障/噪声优先，其次 trim 顶限幅提醒，其余显示循迹状态 */
      if (ImuInitFailFlag || ImuFaultFlag)
        OLED_ShowString(0, 48, "IMU FAULT - FIX");
      else if (ImuNoisyFlag)
        OLED_ShowString(0, 48, "IMU NOISY/LOOSE");
      else if (Control_GetTrimEnabled() && Control_GetTrimClamped())
        OLED_Printf(0, 48, "TRIM:%+05.2f!", Control_GetAngleTrim());
      else if (Control_GetTrackEnabled())
      {
        /* v2.7：循迹模式显示五位压线位图(十六进制) + 当前加权偏差，布线/调参一眼看清 */
        if (Tracking_IsOnline())
          OLED_Printf(0, 48, "TRK:%02X E%+4.1f", Tracking_GetMask(), Tracking_GetError());
        else
          OLED_Printf(0, 48, "TRK:OFF E%d C%02X", TrackErr, TrackErrC);
      }
      else if (Tracking_IsOnline())
        OLED_Printf(0, 48, "TRK:ON D%02X E%d", TrackDigital, TrackErr);
      else
        OLED_Printf(0, 48, "TRK:OFF E%d C%02X", TrackErr, TrackErrC);
      OLED_Update();
    }

    /* ---- 运行指示灯 ---- */
    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, RunFlag ? GPIO_PIN_SET : GPIO_PIN_RESET);

    /* ---- 蓝牙指令：取字节→切帧→解析（环形缓冲 + 空闲超时成帧）---- */
    BT_Poll();

    /* ---- 蓝牙速度遥测：go 后每 200ms 发一帧带时间戳的数据，stop 停（v2.3）---- */
    BT_Telemetry();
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
    /* v2.2：只把字节塞进环形缓冲（满了丢新字节，64 字节远不会满） */
    uint8_t next = (uint8_t)((btRingHead + 1) % BT_RING_SIZE);
    if (next != btRingTail)
    {
      btRing[btRingHead] = btRxByte;
      btRingHead = next;
    }
    btLastRxTick = HAL_GetTick();
    HAL_UART_Receive_IT(&huart2, &btRxByte, 1);
  }
}

/** USART 错误回调：清标志并重新挂接收，避免一次噪声就断流。
 *  v2.2：不再清接收缓冲——一声噪声只坏一个字节，不再抹掉正在收的半条指令 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    HAL_UART_Receive_IT(&huart2, &btRxByte, 1);
  }
}

/* =============================== 辅助函数 =============================== */
/** 帧里是否有"可以执行的内容"：含 stop 或任一数字。
 *  用于空闲超时提交时过滤半截帧（比如只剩 "go," 没有数值，不执行） */
static uint8_t BT_HasArg(const char *s)
{
  if (strstr(s, "stop") != NULL) { return 1; }
  while (*s)
  {
    if (*s >= '0' && *s <= '9') { return 1; }
    s++;
  }
  return 0;
}

/** 蓝牙接收轮询（主循环每圈调用）：
 *  1) 从环形缓冲搬字节拼帧：'[' 开始新帧，']' / 换行 提交一帧，其它白名单字符拼入；
 *  2) 空闲超时兜底：30ms 没新字节就把当前缓冲当一帧提交（']' 被噪声打掉也不丢指令）。 */
static void BT_Poll(void)
{
  static char    cmdBuf[64];
  static uint8_t cmdLen = 0;
  uint8_t c;

  while (btRingTail != btRingHead)
  {
    c = btRing[btRingTail];
    btRingTail = (uint8_t)((btRingTail + 1) % BT_RING_SIZE);

    if (c == '[')
    {
      cmdLen = 0;                       /* 新帧开始：丢掉没拼完的旧残片 */
    }
    else if (c == ']' || c == '\n' || c == '\r')
    {
      if (cmdLen > 0)
      {
        cmdBuf[cmdLen] = '\0';
        BT_Parse(cmdBuf);
        cmdLen = 0;
      }
    }
    else if (BT_CharOK(c))
    {
      if (cmdLen < sizeof(cmdBuf) - 1) { cmdBuf[cmdLen++] = (char)c; }
    }
    /* 其它杂字节：跳过（帧内杂音不影响解析） */
  }

  /* 空闲超时提交：']' 丢了也能成帧 */
  if (cmdLen > 0 && (HAL_GetTick() - btLastRxTick) >= BT_IDLE_FLUSH_MS)
  {
    if (BT_HasArg(cmdBuf))
    {
      cmdBuf[cmdLen] = '\0';
      BT_Parse(cmdBuf);
    }
    cmdLen = 0;
  }
}

/** 蓝牙回显：指令执行后回发 OK，手机端可直接确认收到 */
static void BT_Ack(const char *msg)
{
  HAL_UART_Transmit(&huart2, (uint8_t *)msg, (uint16_t)strlen(msg), 50);
}

/** v2.6：slider 参数校验——拒绝 NaN/Inf、负增益和明显失控的超大值。
 *  返回 1=已写入，0=拒绝（调用者回 ERR）。 */
static uint8_t BT_Finite(float v)
{
  return isfinite(v) ? 1u : 0u;
}

static uint8_t BT_SetSlider(const char *name, float v)
{
  if (name == NULL || !BT_Finite(v)) { return 0; }

  if (!strcmp(name, "AngleKp"))
  {
    if (v < 0.1f || v > 20.0f) { return 0; }
    AnglePID.Kp = v;  return 1;
  }
  if (!strcmp(name, "AngleKi"))
  {
    if (v < 0.0f || v > 0.05f) { return 0; }
    AnglePID.Ki = v;  return 1;
  }
  if (!strcmp(name, "AngleKd"))
  {
    if (v < 0.0f || v > 20.0f) { return 0; }
    AnglePID.Kd = v;  return 1;
  }
  if (!strcmp(name, "SpeedKp"))
  {
    if (v < 0.1f || v > 6.0f) { return 0; }
    SpeedPID.Kp = v;  return 1;
  }
  if (!strcmp(name, "SpeedKi"))
  {
    /* 历史上速度环 Ki=0.1 会极限环；这里只允许很小范围 */
    if (v < 0.0f || v > 0.05f) { return 0; }
    SpeedPID.Ki = v;  return 1;
  }
  if (!strcmp(name, "SpeedKd"))
  {
    if (v < 0.0f || v > 2.0f) { return 0; }
    SpeedPID.Kd = v;  return 1;
  }
  if (!strcmp(name, "TrackKp"))
  {
    /* v2.8：仿真鲁棒区间 14~18，上限放宽到 24 便于在线细调 */
    if (v < 0.0f || v > 24.0f) { return 0; }
    TrackPID.Kp = v;  return 1;
  }
  if (!strcmp(name, "TrackKd"))
  {
    /* v2.8：仿真鲁棒区间 4~8（1.0 转/秒时 Kd 不能为 0） */
    if (v < 0.0f || v > 12.0f) { return 0; }
    TrackPID.Kd = v;  return 1;
  }
  if (!strcmp(name, "TrackSpeedMax"))
  {
    /* v2.8：循迹速度上限，0.2~1.0 转/秒（仿真首测 0.8，鲁棒上限 1.0） */
    if (v < TRACK_SPEED_MAX_MIN || v > TRACK_SPEED_MAX_LIMIT) { return 0; }
    Control_SetTrackSpeedMax(v);  return 1;
  }
  if (!strcmp(name, "TrackOutMax"))
  {
    /* v2.8：差速限幅，仿真默认 50，允许 20~80 在线微调 */
    if (v < 20.0f || v > 80.0f) { return 0; }
    Control_SetTrackOutMax(v);  return 1;
  }
  if (!strcmp(name, "TrackHold"))
  {
    /* v2.8.17：蓝牙 TrackHold 单位为100ms；编译默认 TRACK_LOST_HOLD_MS=250ms（50ms粒度），
       滑块范围 0~10 对应 0~1000ms */
    if (v < 0.0f || v > 10.0f) { return 0; }
    Control_SetTrackLostHoldTicks((uint8_t)(v + 0.5f));  return 1;
  }
  if (!strcmp(name, "Offset"))
  {
    if (v < 0.0f || v > 6.0f) { return 0; }
    AnglePID.OutOffset = v;  return 1;
  }
  return 0;
}

/** 蓝牙速度遥测（v2.3，v2.6 合并 PR #1 扩展）：
 *  - 普通行驶发短帧（约 35ms@9600）：T,V,A,F
 *  - [telem,1] 手动常开或开启慢自整定时，自动发扩展帧（约 80ms@9600）：
 *    T,V,A,S,C,P,F,I,B,Z
 *  - 收到 [stop] 后非手动模式再保持 BT_TELEM_STOP_HOLD_MS 便于观察减速过程再关。
 *  阻塞发送期间 TIM6 控制中断与 USART2 接收中断照常工作，指令字节进环形缓冲。 */
static void BT_Telemetry(void)
{
  char     buf[128];
  uint32_t now = HAL_GetTick();

  if (!btTelemOn) { return; }
  if (btTelemStopHold && !btTelemManual &&
      (now - btTelemStopTick) >= BT_TELEM_STOP_HOLD_MS)
  {
    btTelemOn = 0;
    btTelemStopHold = 0;
    return;
  }
  if ((now - btTelemLastTick) < BT_TELEM_PERIOD_MS) { return; }
  btTelemLastTick = now;               /* 固定 200ms 节拍，不随发送阻塞漂移 */

  if (btTelemManual || Control_GetTrimEnabled())
  {
    snprintf(buf, sizeof(buf),
             "T:%lu,V:%+.2f,A:%+.1f,S:%+.2f,C:%+.1f,P:%+d,F:%d%d,I:%d%d,B:%+.2f,Z:%d%d\r\n",
             (unsigned long)now, (double)AveSpeed, (double)Angle,
             (double)SpeedPID.Target, (double)AnglePID.Target, (int)AvePWM,
             (int)RunFlag, (int)FallFlag, (int)ImuFaultFlag, (int)ImuNoisyFlag,
             (double)Control_GetAngleTrim(),
             (int)Control_GetTrimEnabled(), (int)Control_GetTrimClamped());
  }
  else
  {
    snprintf(buf, sizeof(buf), "T:%lu,V:%+.2f,A:%+.1f,F:%d%d\r\n",
             (unsigned long)now, (double)AveSpeed, (double)Angle,
             (int)RunFlag, (int)FallFlag);
  }
  HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)strlen(buf),
                    BT_TELEM_TX_TIMEOUT);
}

/** 蓝牙指令解析：关键词检索式（容忍帧首 '[' 丢失），执行后回显。
 *  支持：[go,±速度] / [turn,±差速] / [stop] / [trim,0|1] / [telem,0|1] /
 *        [slider,名字,值] / [task,编号] */
static void BT_Parse(char *pkt)
{
  char *p;
  char  ack[40];

  if ((p = strstr(pkt, "go,")) != NULL)
  {
    /* v2.8.6：必须先按 K1 启动运动模式，才接受运动指令 */
    if (!RunFlag) { BT_Ack("ERR NOT RUN\r\n"); return; }
    /* [go,+1.5] 前进 1.5 转/秒；负值后退 */
    float v = (float)atof(p + 3);
    float applied = Control_SetSpeedTarget(v);   /* v2.6：回显实际限幅后的值 */
    btTelemOn = 1;                      /* 收到 go 开始发遥测 */
    btTelemStopHold = 0;
    btTelemLastTick = HAL_GetTick() - BT_TELEM_PERIOD_MS;  /* 首帧立即发 */
    snprintf(ack, sizeof(ack), "OK go %+0.2f\r\n", (double)applied);
    BT_Ack(ack);
  }
  else if ((p = strstr(pkt, "turn,")) != NULL)
  {
    /* v2.8.6：运动指令只在 K1 启动后接受 */
    if (!RunFlag) { BT_Ack("ERR NOT RUN\r\n"); return; }
    /* [turn,+20] 转向差速偏移，正/负=左右；[turn,0] 回正 */
    int d = atoi(p + 5);
    if (d > 40)  { d = 40; }
    if (d < -40) { d = -40; }
    Control_SetSteer((int16_t)d);
    snprintf(ack, sizeof(ack), "OK turn %d\r\n", d);
    BT_Ack(ack);
  }
  else if ((p = strstr(pkt, "line,")) != NULL)
  {
    /* v2.8.6：[line,1] 仅在 K1 启动后接受：自动以 TRACK_AUTO_SPEED(0.6) 前进；
       [line,0] 关闭循迹并受控停车。停止状态不记忆 line 指令。 */
    int en = atoi(p + 5);
    if (en && !RunFlag) { BT_Ack("ERR NOT RUN\r\n"); return; }
    Control_SetTrackEnable(en ? 1u : 0u);
    if (en)
    {
      /* v2.8.6：自动循迹不需要定时蓝牙遥测，保持静默（需要时再发 [telem,1]） */
      btTelemOn = 0;
      btTelemManual = 0;
      btTelemStopHold = 0;
    }
    snprintf(ack, sizeof(ack), "OK line %d\r\n", en ? 1 : 0);
    BT_Ack(ack);
  }
  else if ((p = strstr(pkt, "trim,")) != NULL)
  {
    /* [trim,1] 开启慢自整定（停机清零重学，运行中保留当前偏置）；[trim,0] 关闭并渐退回零 */
    int en = atoi(p + 5);
    Control_SetTrimEnable(en ? 1u : 0u);
    snprintf(ack, sizeof(ack), "OK trim %d\r\n", en ? 1 : 0);
    BT_Ack(ack);
  }
  else if ((p = strstr(pkt, "telem,")) != NULL)
  {
    /* [telem,1] 常开遥测并扩展字段（站立诊断用）；[telem,0] 关闭 */
    int en = atoi(p + 6);
    if (en)
    {
      btTelemOn = 1;
      btTelemManual = 1;
      btTelemStopHold = 0;
      btTelemLastTick = HAL_GetTick() - BT_TELEM_PERIOD_MS;
      BT_Ack("OK telem 1\r\n");
    }
    else
    {
      btTelemOn = 0;
      btTelemManual = 0;
      btTelemStopHold = 0;
      BT_Ack("OK telem 0\r\n");
    }
  }
  else if (strstr(pkt, "stop") != NULL)
  {
    Control_StopMove();
    /* v2.6：不再立刻关遥测；非手动模式下再保持 2s 后自动关，方便观察 stop 后过程 */
    if (btTelemOn && !btTelemManual)
    {
      btTelemStopHold = 1;
      btTelemStopTick = HAL_GetTick();
    }
    BT_Ack("OK stop\r\n");
  }
  else if ((p = strstr(pkt, "slider,")) != NULL)
  {
    /* [slider,AngleKp,5.2]：v2.6 加 finite/范围校验，非法值不写并回 ERR */
    char *name = strtok(p + 7, ",");
    char *val  = strtok(NULL, "]");
    float v;
    if (name == NULL || val == NULL) { BT_Ack("ERR slider\r\n"); return; }
    v = (float)atof(val);
    if (BT_SetSlider(name, v))
    {
      snprintf(ack, sizeof(ack), "OK %s %0.2f\r\n", name, (double)v);
    }
    else
    {
      snprintf(ack, sizeof(ack), "ERR %s %0.2f\r\n", name, (double)v);
    }
    BT_Ack(ack);
  }
  else if ((p = strstr(pkt, "task,")) != NULL)
  {
    int t = atoi(p + 5);
    if (t < 1) { t = 1; }
    if (t > 4) { t = 4; }
    TaskID = (uint8_t)t;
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
