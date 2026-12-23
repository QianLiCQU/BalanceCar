/**
 * @file    control.c
 * @brief   控制核心实现：姿态解算 + 串级三环 + 循迹差速 + 状态机 + 顶点检测
 *          结构移植自实验室平衡车教程（1ms 时基，10ms 姿态/角度环，50ms 速度/状态机，
 *          100ms 循迹环），并加入教程没有的：循迹差速环、巡线状态机、顶点检测、声光提示。
 *
 * 控制链路（串级，括号内为执行周期）：
 *   循迹偏差 ─►[循迹环 TrackPID 100ms]─► DifPWM ─┐
 *   编码器速度─►[速度环 SpeedPID 50ms]─► 角度目标 ─►[角度环 AnglePID 10ms]─► AvePWM ─┴► 左右轮 PWM
 */
#include "control.h"
#include "app_config.h"
#include "mpu6050.h"
#include "motor.h"
#include "encoder.h"
#include "tracking.h"
#include "main.h"          // CubeMX 生成的引脚宏（LED/BUZ 用，Label 需与之对应）
#include <math.h>

/* ---------------- 全局变量定义 ---------------- */
/* v2.2：中断(Control_Loop)与主循环共享的变量加 volatile，防编译器缓存旧值 */
volatile uint8_t  RunFlag = 0;
volatile uint8_t  FallFlag = 0;

float Angle = 0, AngleAcc = 0, Yaw = 0;
float LeftSpeed = 0, RightSpeed = 0, AveSpeed = 0, DifSpeed = 0;
int16_t LeftPWM = 0, RightPWM = 0, AvePWM = 0, DifPWM = 0;

static volatile int16_t s_steerPWM = 0;    /* 遥控转向差速偏移（蓝牙下发），叠加在循迹差速上 */
static volatile float   s_speedCmd = 0;    /* 遥控速度指令（蓝牙下发），经斜坡后给速度环 */
int16_t LeftDeltaDbg = 0, RightDeltaDbg = 0;   /* 屏幕显示：本周期编码器原始脉冲 */
float Odometer = 0;

PID_t AnglePID, SpeedPID, TrackPID;

volatile CarState_e CarState = CAR_IDLE;
volatile uint8_t    TaskID = 1;
volatile uint8_t    VertexCount = 0;

/* ---------------- 本地参数 ---------------- */
#define GYRO_Z_OFFSET     0         // 【实测】陀螺仪 Z 轴零漂（Yaw 用），静止时读 GZ 填入
#define VERTEX_MIN_GAP_MM 150.0f    // 相邻顶点最小里程间隔（防同一顶点重复触发），可按赛道调
#define VERTEX_BEEP_MS    300       // 顶点声光提示时长

/* 开机自动标定的陀螺仪零偏（静止 1s 平均值），叠加在手工常量之上。
   2026-12-14 加入：GYRO_Y_OFFSET 一直为 0 没标定过，D 项会带着零漂跑；
   每次上电自动测，比手工填常量省事也更准。 */
static float s_gyroYBias = 0.0f;
static float s_gyroZBias = 0.0f;

/* 一键示教角度零点（长按 K1 触发）：手扶车身在真实平衡点静止 1 秒，
   采样加速度角平均作为零点补偿。2026-12-17 加入：
   手工填 ANGLE_CENTER_OFFSET 需要反复烧录逼近（0.4~1.2 来回试），
   示教法现场一次到位。 */
static float s_angleZeroTrim = 0.0f;

/* ---------------- 零点掉电保存（内部 Flash 最后一扇区） ----------------
   STM32F407ZGT6 = 1MB Flash，扇区 11 起始 0x080E0000（128KB），
   本工程代码仅 ~30KB（扇区 0~1），扇区 11 闲置，拿来存零点。
   记录 = magic + trim + ~magic，三字段校验，掉电/重上电自动恢复。 */
#define ZERO_FLASH_ADDR   0x080E0000u
#define ZERO_FLASH_SECTOR FLASH_SECTOR_11
#define ZERO_MAGIC        0x5A17C0DEu

typedef struct
{
    uint32_t magic;     /* ZERO_MAGIC */
    float    trim;      /* 零点补偿（度） */
    uint32_t magicInv;  /* ~ZERO_MAGIC，校验用 */
} ZeroStore_t;

/** 上电加载：Flash 里记录有效则恢复示教零点 */
static void Control_LoadZero(void)
{
    const ZeroStore_t *s = (const ZeroStore_t *)ZERO_FLASH_ADDR;
    if (s->magic == ZERO_MAGIC && s->magicInv == ~ZERO_MAGIC)
    {
        s_angleZeroTrim = s->trim;
    }
}

/** 示教后保存：擦扇区 + 写记录（擦写约 1~2s，屏幕会短暂定格，属正常） */
static void Control_SaveZero(void)
{
    uint32_t secErr = 0;
    uint32_t trimBits;
    FLASH_EraseInitTypeDef er;

    er.TypeErase    = FLASH_TYPEERASE_SECTORS;
    er.Sector       = ZERO_FLASH_SECTOR;
    er.NbSectors    = 1;
    er.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    trimBits = *(uint32_t *)&s_angleZeroTrim;

    HAL_FLASH_Unlock();
    HAL_FLASHEx_Erase(&er, &secErr);
    HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, ZERO_FLASH_ADDR,     ZERO_MAGIC);
    HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, ZERO_FLASH_ADDR + 4, trimBits);
    HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, ZERO_FLASH_ADDR + 8, ~ZERO_MAGIC);
    HAL_FLASH_Lock();
}

/** 读取当前示教零点补偿值（OLED 显示用） */
float Control_GetZeroTrim(void)
{
    return s_angleZeroTrim;
}

/** 遥控：设定速度指令（转/秒），正=前进 负=后退，自动限幅 ±3。
 *  写入 s_speedCmd，由速度环每拍斜坡逼近，指令不直接突变速度环目标 */
void Control_SetSpeedTarget(float t)
{
    if (t >  3.0f) { t =  3.0f; }
    if (t < -3.0f) { t = -3.0f; }
    s_speedCmd = t;
}

/** 遥控：设定转向差速偏移（PWM 量），正/负=左右，自动限幅 ±40 */
void Control_SetSteer(int16_t d)
{
    if (d >  40) { d =  40; }
    if (d < -40) { d = -40; }
    s_steerPWM = d;
}

/** 遥控停车：速度目标与转向偏移清零，并清速度环积分
 *  （否则行驶中累积的 ErrorInt 残留会让角度目标停在几度的前倾上） */
void Control_StopMove(void)
{
    s_speedCmd = 0.0f;
    SpeedPID.Target = 0.0f;
    SpeedPID.ErrorInt = 0.0f;
    SpeedPID.Error0 = SpeedPID.Error1 = 0.0f;
    SpeedPID.Out = 0.0f;
    s_steerPWM = 0;
}

/** 角度零点示教：采样 1 秒 AngleAcc 平均存为零点。调用期间车必须静止在平衡点！ */
void Control_AngleTeachZero(void)
{
    int16_t AX, AY, AZ, GX, GY, GZ;
    float   sum = 0.0f;
    int16_t i;

    for (i = 0; i < 100; i++)           /* 100 × 10ms = 1 秒 */
    {
        MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
        sum += -atan2f((float)AX, (float)AZ) / 3.1415926f * 180.0f + ANGLE_CENTER_OFFSET;
        HAL_Delay(10);
    }
    s_angleZeroTrim = sum / 100.0f;
    Angle = 0.0f;                       /* 滤波器同步归零，避免示教瞬态 */
    Control_SaveZero();                 /* 写进内部 Flash，断电不丢 */
}

/** 陀螺仪零偏自动标定：采样 1 秒取平均。调用期间车必须保持静止！ */
void Control_GyroCalibrate(void)
{
    int16_t AX, AY, AZ, GX, GY, GZ;
    int32_t sumY = 0, sumZ = 0;
    int16_t i;

    for (i = 0; i < 200; i++)           /* 200 × 5ms = 1 秒 */
    {
        MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
        sumY += GY;
        sumZ += GZ;
        HAL_Delay(5);
    }
    s_gyroYBias = (float)sumY / 200.0f;
    s_gyroZBias = (float)sumZ / 200.0f;
}

/* 各任务需要的顶点数：任务1到B即停(1)；任务2/3一圈回起点(4)；任务4连跑4圈(16) */
static uint8_t TaskVertexTarget(uint8_t task)
{
    switch (task)
    {
        case 1:  return 1;
        case 2:  return 4;
        case 3:  return 4;
        case 4:  return 16;
        default: return 4;
    }
}

/* 顶点提示的非阻塞计时 */
static uint16_t vertexBeepTimer = 0;
static float    lastVertexOdometer = -10000.0f;

/* v2.4 速度平滑值（刹车判定用）+ 前进起步助推状态 */
static float    s_speedFilt = 0.0f;
static uint8_t  s_startKick = 0;          /* 1=正在起步助推 */
static uint16_t s_startKickTicks = 0;
static float    s_speedCmdLast = 0.0f;

/* 顶点声光：蜂鸣器响 + 顶点灯亮（引脚宏名需与 CubeMX 里给 BUZ/LED2 起的 Label 一致） */
static void Vertex_Notify(void)
{
    HAL_GPIO_WritePin(BUZ_GPIO_Port,  BUZ_Pin,  GPIO_PIN_RESET);  // 蜂鸣器低电平触发
    HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);    // 顶点灯亮
    vertexBeepTimer = VERTEX_BEEP_MS / CTRL_SPEED_DIV;            // 按 50ms 节拍倒计时
}
static void Vertex_Notify_Tick(void)
{
    if (vertexBeepTimer > 0)
    {
        vertexBeepTimer--;
        if (vertexBeepTimer == 0)
        {
            HAL_GPIO_WritePin(BUZ_GPIO_Port,  BUZ_Pin,  GPIO_PIN_SET);    // 关蜂鸣器
            HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);  // 灭顶点灯
        }
    }
}

/* ---------------- 初始化 / 启停 ---------------- */
void Control_Init(void)
{
    AnglePID.Kp = ANGLE_KP;  AnglePID.Ki = ANGLE_KI;  AnglePID.Kd = ANGLE_KD;
    AnglePID.OutMax = ANGLE_OUT_MAX;  AnglePID.OutMin = ANGLE_OUT_MIN;
    AnglePID.OutOffset = ANGLE_OUT_OFFSET;
    AnglePID.ErrorIntMax = ANGLE_INT_MAX;  AnglePID.ErrorIntMin = ANGLE_INT_MIN;
    AnglePID.IntLeak = 1.0f;              /* 平衡环不用积分，泄漏无影响，置1 */

    SpeedPID.Kp = SPEED_KP;  SpeedPID.Ki = SPEED_KI;  SpeedPID.Kd = SPEED_KD;
    SpeedPID.OutMax = SPEED_OUT_MAX;  SpeedPID.OutMin = SPEED_OUT_MIN;  SpeedPID.OutOffset = 0;
    SpeedPID.ErrorIntMax = SPEED_INT_MAX;  SpeedPID.ErrorIntMin = SPEED_INT_MIN;
    SpeedPID.IntLeak = SPEED_INT_LEAK;    /* v1.8：泄漏积分，拉回漂移但攒不出振荡 */

    TrackPID.Kp = TRACK_KP;  TrackPID.Ki = TRACK_KI;  TrackPID.Kd = TRACK_KD;
    TrackPID.OutMax = TRACK_OUT_MAX;  TrackPID.OutMin = TRACK_OUT_MIN;  TrackPID.OutOffset = 0;
    TrackPID.ErrorIntMax = TRACK_INT_MAX;  TrackPID.ErrorIntMin = TRACK_INT_MIN;
    TrackPID.IntLeak = 1.0f;              /* 循迹环保持普通积分 */

    PID_Init(&AnglePID);  PID_Init(&SpeedPID);  PID_Init(&TrackPID);
    Control_LoadZero();               /* 恢复上次示教的角度零点（若有） */
    RunFlag = 0;  CarState = CAR_IDLE;
}

void Control_Start(void)
{
    PID_Init(&AnglePID);  PID_Init(&SpeedPID);  PID_Init(&TrackPID);
    Odometer = 0;  Yaw = 0;  VertexCount = 0;  FallFlag = 0;
    lastVertexOdometer = -10000.0f;
    s_speedFilt = 0.0f;  s_startKick = 0;  s_startKickTicks = 0;  s_speedCmdLast = 0.0f;
    s_speedCmd = 0.0f;  s_steerPWM = 0;     /* 遥控指令也清零，防上次残留 */
    RunFlag = 1;  CarState = CAR_RUN;
    Motor_Standby(1);                 // 使能 TB6612
}

void Control_Stop(void)
{
    RunFlag = 0;  CarState = CAR_IDLE;
    s_speedFilt = 0.0f;  s_startKick = 0;  s_startKickTicks = 0;  s_speedCmdLast = 0.0f;
    Motor_SetPWM(1, 0);  Motor_SetPWM(2, 0);
    Motor_Standby(0);                 // 关断 TB6612
}

/* ---------------- 姿态解算（10ms） ---------------- */
static void Angle_Update(void)
{
    int16_t AX, AY, AZ, GX, GY, GZ;
    MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);

    float gy = (float)GY - GYRO_Y_OFFSET - s_gyroYBias;
    float gz = (float)GZ - GYRO_Z_OFFSET - s_gyroZBias;

    /* 加速度求俯仰角（含机械中心角校准 + 示教零点） */
    AngleAcc = -atan2f((float)AX, (float)AZ) / 3.1415926f * 180.0f + ANGLE_CENTER_OFFSET
               - s_angleZeroTrim;

    /* 陀螺仪在上次滤波角上积分 */
    float angleGyro = Angle + gy / GYRO_LSB_PER_DPS * ANGLE_DT;

    /* 互补滤波 */
    Angle = COMPLEMENT_ALPHA * AngleAcc + (1.0f - COMPLEMENT_ALPHA) * angleGyro;

    /* 航向角积分（顶点/转弯校核用） */
    Yaw += gz / GYRO_LSB_PER_DPS * ANGLE_DT;
}

/* ---------------- 速度 / 里程（50ms） ---------------- */
static void Speed_Update(void)
{
    int16_t dLeft  = Encoder_GetDelta(1);
    int16_t dRight = Encoder_GetDelta(2);

    LeftDeltaDbg  = dLeft;          /* 屏幕显示用：本周期原始脉冲数 */
    RightDeltaDbg = dRight;

    LeftSpeed  = dLeft  / ENC_COUNT_PER_REV / SPEED_DT;   // 输出轴 转/秒
    RightSpeed = dRight / ENC_COUNT_PER_REV / SPEED_DT;

    AveSpeed = (LeftSpeed + RightSpeed) / 2.0f;
    DifSpeed = LeftSpeed - RightSpeed;

    /* 里程累计（左右平均计次 → 转 → 周长） */
    float avgCount = (dLeft + dRight) / 2.0f;
    Odometer += avgCount / ENC_COUNT_PER_REV * WHEEL_CIRC_MM;
}

/* ---------------- PWM 合成输出 ---------------- */
static void Motor_Output(void)
{
#if MOTOR_OUTPUT_ENABLE
    LeftPWM  = (int16_t)(AvePWM + DifPWM / 2);
    RightPWM = (int16_t)(AvePWM - DifPWM / 2);

    /* 保守限幅：调试阶段把最大占空比压到 PWM_LIMIT_TEST */
    if (LeftPWM  >  PWM_LIMIT_TEST) LeftPWM  =  PWM_LIMIT_TEST;
    if (LeftPWM  < -PWM_LIMIT_TEST) LeftPWM  = -PWM_LIMIT_TEST;
    if (RightPWM >  PWM_LIMIT_TEST) RightPWM =  PWM_LIMIT_TEST;
    if (RightPWM < -PWM_LIMIT_TEST) RightPWM = -PWM_LIMIT_TEST;

    Motor_SetPWM(1, LeftPWM);
    Motor_SetPWM(2, RightPWM);
#else
    /* 保守阶段：电机不出力，避免装车/接线时轮子乱转 */
    LeftPWM  = 0;
    RightPWM = 0;
    Motor_SetPWM(1, 0);
    Motor_SetPWM(2, 0);
#endif
}

/* ---------------- 状态机 + 顶点检测（50ms） ---------------- */
static void StateMachine_Update(void)
{
    Vertex_Notify_Tick();

    if (CarState != CAR_RUN) return;

    /* 顶点判定：路口特征（多路同时压黑线） + 距上一顶点超过最小间隔
       （Yaw 校核可选，若要更稳可再加 "转弯后 Yaw 变化≈预期" 这一条件） */
    uint8_t cross = Tracking_IsCross();
    float   gap   = Odometer - lastVertexOdometer;

    if (cross && gap > VERTEX_MIN_GAP_MM)
    {
        CarState = CAR_VERTEX;
        VertexCount++;
        lastVertexOdometer = Odometer;
        Vertex_Notify();                       // 声光提示（投影需覆盖顶点）

        if (VertexCount >= TaskVertexTarget(TaskID))
        {
            CarState = CAR_DONE;
            Control_Stop();                    // 到达终点：停车
            return;
        }
        CarState = CAR_RUN;                    // 继续下一段
    }
}

/* ---------------- 主控制循环：1ms 调用一次 ---------------- */
void Control_Loop(void)
{
    static uint16_t cntAngle = 0, cntSpeed = 0, cntTrack = 0;

    /* === 10ms：姿态 + 角度环 === */
    if (++cntAngle >= CTRL_ANGLE_DIV)
    {
        cntAngle = 0;
        Angle_Update();

        /* 倒地保护：v2.2 改走 Control_Stop()——同时关 TB6612 的 STBY、置状态待命
           （原来只清 RunFlag，驱动器还使能着、CarState 还停在 CAR_RUN） */
        if (Angle > FALL_ANGLE_LIMIT || Angle < -FALL_ANGLE_LIMIT)
        { FallFlag = 1; Control_Stop(); }

        if (RunFlag)
        {
            AnglePID.Actual = Angle;
            PID_Update(&AnglePID);
            AvePWM = -(int16_t)AnglePID.Out;   // 角度环 → 平均 PWM（前后）
            Motor_Output();
        }
        else
        {
            Motor_SetPWM(1, 0);
            Motor_SetPWM(2, 0);
        }
    }

    /* === 50ms：速度环 + 传感器采样 + 状态机 === */
    if (++cntSpeed >= CTRL_SPEED_DIV)
    {
        cntSpeed = 0;
        Speed_Update();

        if (RunFlag)
        {
            /* 目标速度斜坡：每拍最多向指令靠拢 SPEED_TARGET_RAMP（=1转/s²），
               物理上限制"油门变化率"，防指令突变引起的冲击 */
            if (SpeedPID.Target < s_speedCmd)
            {
                SpeedPID.Target += SPEED_TARGET_RAMP;
                if (SpeedPID.Target > s_speedCmd) { SpeedPID.Target = s_speedCmd; }
            }
            else if (SpeedPID.Target > s_speedCmd)
            {
                SpeedPID.Target -= SPEED_TARGET_RAMP;
                if (SpeedPID.Target < s_speedCmd) { SpeedPID.Target = s_speedCmd; }
            }

            /* 速度环 → 角度目标（串级） */
            SpeedPID.Actual = AveSpeed;
            PID_Update(&SpeedPID);

            /* v2.0 超速分段刹车：速度误差超过死区（SPEED_BRAKE_DB）后，
               在普通比例之上追加一份大力道，误差越大刹车越狠；
               静止/小扰动时误差不超死区，完全不插手——
               站立手感不受高增益影响（v1.6/v1.7 整体加增益站着抖的教训）。
               刹车方式 = 请求更大的后仰角，由平衡环执行，本身不超 6° 上限。
               v2.1：刹车改用"平滑速度"判定（指数平均），滤掉编码器毛刺——
               毛刺只闪一拍，真被推是持续快，站立抽搐因此消除 */
            {
                float e, ae;
                s_speedFilt = s_speedFilt * 0.6f + AveSpeed * 0.4f;  /* 平滑速度 */
                e  = SpeedPID.Target - s_speedFilt;
                ae = fabsf(e);
                if (ae > SPEED_BRAKE_DB)
                {
                    float extra = (ae - SPEED_BRAKE_DB) * SPEED_BRAKE_KP;
                    SpeedPID.Out += (e > 0) ? extra : -extra;
                    if (SpeedPID.Out > SpeedPID.OutMax) SpeedPID.Out = SpeedPID.OutMax;
                    if (SpeedPID.Out < SpeedPID.OutMin) SpeedPID.Out = SpeedPID.OutMin;
                }
            }

            /* v2.4 前进起步助推：收到 go（0→正指令）时开始，静摩擦卡住起步时
               额外多给一份前倾角；平滑速度起来或超时即撤掉。只加在前进方向，
               站立（s_speedCmd=0）和匀速阶段都不参与 */
            if (s_speedCmdLast <= 0.05f && s_speedCmd > 0.05f)
            {
                s_startKick = 1;  s_startKickTicks = 0;
            }
            if (s_speedCmd <= 0.05f) { s_startKick = 0; }
            s_speedCmdLast = s_speedCmd;

            if (s_startKick)
            {
                if (s_speedFilt >= SPEED_START_KICK_DONE ||
                    s_startKickTicks >= SPEED_START_KICK_TIMEOUT)
                {
                    s_startKick = 0;               /* 已起起来/超时：撤助推 */
                }
                else
                {
                    SpeedPID.Out += SPEED_START_KICK_DEG;
                    if (SpeedPID.Out > SpeedPID.OutMax) { SpeedPID.Out = SpeedPID.OutMax; }
                    s_startKickTicks++;
                }
            }
            AnglePID.Target = SpeedPID.Out;

            /* 灰度采样只放在主循环（OLED 刷新处约 25~40ms 一次，足够覆盖 18mm 十字）。
               绝不能在 TIM6 中断里调 Tracking_Update()：其内部 HAL_I2C 阻塞调用和
               HAL_Delay 依赖 SysTick，中断里等不到滴答会永久卡死（2026-12-08 实测：
               按 K1 后 RunFlag=1 走到这里，整机冻结）。 */

            /* 状态机 / 顶点 */
            StateMachine_Update();
        }
    }

    /* === 100ms：循迹环（最外环保持最慢，否则速度环的动态会漏进来，两环互相打架） === */
    if (++cntTrack >= CTRL_TRACK_DIV)
    {
        cntTrack = 0;

        if (RunFlag)
        {
            /* 循迹环 → 差速（左右），叠加遥控转向偏移 */
            TrackPID.Actual = Tracking_GetError();
            PID_Update(&TrackPID);
            DifPWM = (int16_t)(TrackPID.Out * TRACK_DIFF_SIGN) + s_steerPWM;
        }
    }
}
