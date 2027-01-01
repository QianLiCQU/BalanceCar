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
/* v2.5：IMU 状态（供 OLED/遥测观测；Fault=读失败硬停，Noisy=加速度/角度异常冻结慢自整定） */
volatile uint8_t  ImuFaultFlag = 0;
volatile uint8_t  ImuNoisyFlag = 0;
volatile uint8_t  ImuInitFailFlag = 0;   /* v2.6：开机初始化/标定失败时锁住启动 */

float Angle = 0, AngleAcc = 0, Yaw = 0;
float LeftSpeed = 0, RightSpeed = 0, AveSpeed = 0, DifSpeed = 0;
int16_t LeftPWM = 0, RightPWM = 0, AvePWM = 0, DifPWM = 0;

static volatile int16_t s_steerPWM = 0;    /* 遥控转向差速偏移（蓝牙下发），叠加在循迹差速上 */
static volatile float   s_speedCmd = 0;    /* 遥控速度指令（蓝牙下发），经斜坡后给速度环 */
/* v2.5：蓝牙 stop 只在主循环置请求位，真正的多字段复位放到 TIM6 的 50ms 分支里做，
   避免主循环连续写 PID/滤波状态时被 ISR 从中间打断。 */
static volatile uint8_t s_stopMoveReq = 0;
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
static volatile float s_gyroYBias = 0.0f;
static float s_gyroZBias = 0.0f;

/* v2.5：IMU 读失败/噪声计数（只在 10ms 角度任务里访问） */
static uint16_t s_imuErrCnt = 0;       /* 连续 I2C 读失败次数 */
static uint8_t  s_imuNoisyHold = 0;    /* 噪声标志保持拍数 */
static uint8_t  s_imuAngleValid = 0;   /* 上一拍角度是否有效（首拍不做跳变比较） */
static float    s_imuPrevAngle = 0.0f;

/* 一键示教角度零点（长按 K1 触发）：手扶车身在真实平衡点静止 1 秒，
   采样加速度角平均作为零点补偿。2026-12-17 加入：
   手工填 ANGLE_CENTER_OFFSET 需要反复烧录逼近（0.4~1.2 来回试），
   示教法现场一次到位。 */
static volatile float s_angleZeroTrim = 0.0f;

/* v2.5 重心/配平慢速自整定（角度偏置，度）。声明放前面，供 getter/示教/ISR 共用 */
static volatile float   s_angleTrim = 0.0f;
static volatile uint8_t s_trimEnabled = SPEED_TRIM_ENABLE;
static volatile uint8_t s_trimClamped = 0;
static volatile uint8_t s_trimReq = 0;    /* 0=无 1=开启 2=关闭（运行中按 ZERO_RATE 渐退） */
static volatile uint8_t s_trimZeroing = 0; /* 1=关闭后正在把偏置渐退回 0 */
static uint8_t          s_trimSettle = 0;  /* v2.6：零速目标+实际目标回零后的稳定拍数（50ms/拍） */

/* v2.7 循迹模式状态（默认关；请求位由 100ms 分支统一处理） */
static volatile uint8_t s_trackEnabled = TRACK_ENABLE_DEFAULT;
static volatile uint8_t s_trackReq = 0;    /* 0=无 1=开启 2=关闭 */
static uint16_t         s_trackLostMs = 0;      /* v2.8.17：丢线持续时间（50ms分支累加） */
static uint8_t          s_trackLostSearching = 0; /* v2.8.17：已经在丢线搜索状态 */
static uint8_t          s_trackLostStopDone = 0;
static volatile float   s_trackSpeedMax = TRACK_SPEED_MAX;          /* v2.8：运行时速度上限 */
static volatile float   s_trackOutMax = TRACK_OUT_MAX;             /* v2.8：运行时差速限幅 */
static volatile uint16_t s_trackLostHoldMs = TRACK_LOST_HOLD_MS;    /* v2.8.17：丢线保持时间(ms) */
static float            s_trackDiffCmd = 0.0f;     /* v2.8.11：斜率平滑后的循迹差速（PWM） */
static float            s_trackSpeedScale = 1.0f;  /* v2.8.13：转弯时速度目标放宽比例 0~1（仅循迹时乘到 s_speedCmd 上） */
static float            s_trackLostDir = 0.0f;     /* v2.8.14：丢线前最后有效的找线方向（±1），0=原本走直 */

/* v2.8.18：循迹回正后卡住/前后抖动检测——最近 TRACK_STUCK_WIN_N×50ms 滑动平均速度 + 小助推 */
static float            s_speedAvgBuf[TRACK_STUCK_WIN_N];
static uint8_t          s_speedAvgIdx = 0;
static uint8_t          s_speedAvgCount = 0;
static float            s_speedAvgSum = 0.0f;
static float            s_speedAvg = 0.0f;
static uint16_t         s_trackStuckMs = 0;
static uint16_t         s_trackKickMs = 0;
static uint16_t         s_trackKickGoodMs = 0;
static uint16_t         s_trackKickCooldownMs = 0;
static uint8_t          s_trackKickActive = 0;

static void Track_ResetSpeedAvg(void)
{
    uint8_t i;
    for (i = 0; i < TRACK_STUCK_WIN_N; i++) { s_speedAvgBuf[i] = 0.0f; }
    s_speedAvgIdx = 0;
    s_speedAvgCount = 0;
    s_speedAvgSum = 0.0f;
    s_speedAvg = 0.0f;
    s_trackStuckMs = 0;
    s_trackKickMs = 0;
    s_trackKickGoodMs = 0;
    s_trackKickCooldownMs = 0;
    s_trackKickActive = 0;
}

/* ---------------- 零点掉电保存（内部 Flash 双扇区 A/B 备份） ----------------
   v2.8.1：原实现只写扇区 11 且不检查 HAL 返回值，擦写失败时仍显示 ZERO OK，
   断电后就像“记不住”。现在改为 A/B 两个扇区轮换 + 写后回读校验 + 失败自动重试：
     A = 扇区 11 @ 0x080E0000，B = 扇区 10 @ 0x080C0000（代码仅 ~0x9AB0，远小于 0x080C0000）
   每次示教只擦写“非当前槽”，旧槽保留到新槽写成功，掉电/擦写中断仍能恢复旧零点。
   记录 = magic + trim + ~magic + seq + crc；旧版仅前 12 字节的记录仍兼容读取。 */
#define ZERO_FLASH_ADDR    0x080E0000u
#define ZERO_FLASH_SECTOR  FLASH_SECTOR_11
#define ZERO_BACKUP_ADDR   0x080C0000u
#define ZERO_BACKUP_SECTOR FLASH_SECTOR_10
#define ZERO_MAGIC         0x5A17C0DEu
#define ZERO_CRC_MASK      0xA5A55A5Au

typedef struct
{
    uint32_t magic;     /* ZERO_MAGIC */
    float    trim;      /* 零点补偿（度） */
    uint32_t magicInv;  /* ~ZERO_MAGIC */
    uint32_t seq;       /* 递增序号，越大越新 */
    uint32_t crc;       /* 轻量校验：magic ^ seq ^ trimBits ^ MASK */
} ZeroStore_t;

static uint8_t  s_zeroLoaded = 0;       /* 上电是否从 Flash 恢复过有效零点 */
static uint8_t  s_zeroSlot = 0xFFu;     /* 当前生效槽：0=A(扇区11)，1=B(扇区10)，0xFF=无 */
static uint32_t s_zeroSeq = 0;
static uint8_t  s_zeroTeachErr = 0;     /* 1=采样不足 2=不稳 3=超范围 4=保存失败 */

static uint32_t Zero_BitsOf(float v)
{
    union { float f; uint32_t u; } u;
    u.f = v;
    return u.u;
}

static uint32_t Zero_CrcOf(uint32_t seq, uint32_t trimBits)
{
    return ZERO_MAGIC ^ seq ^ trimBits ^ ZERO_CRC_MASK;
}

/** 校验一条 Flash 记录；兼容 v2.5~v2.8 的旧 12 字节记录（seq/crc 为擦除态 0xFFFFFFFF） */
static uint8_t Control_ZeroRecordValid(const volatile ZeroStore_t *s, uint32_t *seqOut)
{
    float trim;
    uint32_t bits;

    if (s->magic != ZERO_MAGIC || s->magicInv != ~ZERO_MAGIC) { return 0; }
    trim = s->trim;
    if (!isfinite(trim) || fabsf(trim) > 15.0f) { return 0; }
    bits = Zero_BitsOf(trim);

    if (s->seq == 0xFFFFFFFFu && s->crc == 0xFFFFFFFFu)
    {
        *seqOut = 0u;                   /* 旧版记录：按 seq=0 兼容 */
        return 1u;
    }
    if (s->crc != Zero_CrcOf(s->seq, bits)) { return 0; }
    *seqOut = s->seq;
    return 1u;
}

/** 上电加载：A/B 两个槽都检查，取校验有效的较新记录 */
static void Control_LoadZero(void)
{
    const volatile ZeroStore_t *a = (const volatile ZeroStore_t *)ZERO_FLASH_ADDR;
    const volatile ZeroStore_t *b = (const volatile ZeroStore_t *)ZERO_BACKUP_ADDR;
    uint32_t seqA = 0, seqB = 0;
    uint8_t  okA, okB, useA;

    s_zeroLoaded = 0u;
    s_zeroSlot = 0xFFu;
    s_zeroSeq = 0u;
    s_angleZeroTrim = 0.0f;

    okA = Control_ZeroRecordValid(a, &seqA);
    okB = Control_ZeroRecordValid(b, &seqB);
    if (!okA && !okB) { return; }

    if (okA && okB) { useA = ((int32_t)(seqA - seqB) >= 0) ? 1u : 0u; }
    else            { useA = okA ? 1u : 0u; }

    if (useA)
    {
        s_angleZeroTrim = a->trim;
        s_zeroSlot = 0u;
        s_zeroSeq = seqA;
    }
    else
    {
        s_angleZeroTrim = b->trim;
        s_zeroSlot = 1u;
        s_zeroSeq = seqB;
    }
    s_zeroLoaded = 1u;
}

/** 示教后保存：擦写非当前槽 + 逐字回读校验，失败最多重试 2 次；返回 1=确认写入 */
static uint8_t Control_SaveZero(float trim)
{
    uint32_t trimBits, seq, crc, addr, sector;
    uint32_t words[5];
    uint8_t  target, attempt, i;

    if (!isfinite(trim) || fabsf(trim) > 15.0f) { return 0u; }

    trimBits = Zero_BitsOf(trim);
    seq = s_zeroSeq + 1u;
    target = (s_zeroSlot == 0u) ? 1u : 0u;   /* 当前 A 写 B；当前 B 或无记录写 A */
    if (target)
    {
        addr = ZERO_BACKUP_ADDR;
        sector = ZERO_BACKUP_SECTOR;
    }
    else
    {
        addr = ZERO_FLASH_ADDR;
        sector = ZERO_FLASH_SECTOR;
    }
    crc = Zero_CrcOf(seq, trimBits);
    words[0] = ZERO_MAGIC;
    words[1] = trimBits;
    words[2] = ~ZERO_MAGIC;
    words[3] = seq;
    words[4] = crc;

    for (attempt = 0; attempt < 2u; attempt++)
    {
        FLASH_EraseInitTypeDef er = {0};
        uint32_t secErr = 0;
        HAL_StatusTypeDef st;
        uint8_t ok = 1u;

        er.TypeErase    = FLASH_TYPEERASE_SECTORS;
        er.Banks        = FLASH_BANK_1;
        er.Sector       = sector;
        er.NbSectors    = 1;
        er.VoltageRange = FLASH_VOLTAGE_RANGE_3;

        HAL_FLASH_Unlock();
        __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                               FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
        st = HAL_FLASHEx_Erase(&er, &secErr);
        if (st != HAL_OK || secErr != 0xFFFFFFFFu) { ok = 0u; }

        if (ok)
        {
            for (i = 0; i < 5u; i++)
            {
                if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                                      addr + (uint32_t)i * 4u,
                                      (uint64_t)words[i]) != HAL_OK)
                {
                    ok = 0u;
                    break;
                }
            }
        }
        HAL_FLASH_Lock();

        if (ok)
        {
            const volatile uint32_t *p = (const volatile uint32_t *)addr;
            __DSB();
            __ISB();
            for (i = 0; i < 5u; i++)
            {
                if (p[i] != words[i]) { ok = 0u; break; }
            }
        }
        if (ok)
        {
            s_zeroSlot = target;
            s_zeroSeq = seq;
            s_zeroLoaded = 1u;
            return 1u;
        }
    }
    return 0u;                          /* 旧槽未动，仍能恢复上一次有效零点 */
}

/** 读取当前示教零点补偿值（OLED 显示用） */
float Control_GetZeroTrim(void)
{
    return s_angleZeroTrim;
}

uint8_t Control_GetZeroLoaded(void)
{
    return s_zeroLoaded;
}

uint8_t Control_GetZeroTeachErr(void)
{
    return s_zeroTeachErr;
}

/** v2.5：读取慢自整定配平偏置（度） */
float Control_GetAngleTrim(void)
{
    return s_angleTrim;
}

/** v2.5：是否启用慢自整定 */
uint8_t Control_GetTrimEnabled(void)
{
    return s_trimEnabled;
}

/** v2.5：偏置是否顶到 ±SPEED_TRIM_MAX（提示需要机械配平/重新示教） */
uint8_t Control_GetTrimClamped(void)
{
    return s_trimClamped;
}

/** v2.5：蓝牙开关慢自整定；只置请求位，由 50ms ISR 统一处理，避免与中断抢状态。
 *  en=1：开启学习；运行中保留当前偏置，停机时从 0 重新学。
 *  en=0：关闭学习；运行中按 ZERO_RATE 缓慢回零（避免角度目标阶跃），停机时立即清零。 */
void Control_SetTrimEnable(uint8_t en)
{
    s_trimReq = en ? 1u : 2u;
}

/** v2.7：开启/关闭循迹模式。只置请求位，由 100ms 循迹分支统一复位 PID 状态。 */
void Control_SetTrackEnable(uint8_t en)
{
    s_trackReq = en ? 1u : 2u;
}

uint8_t Control_GetTrackEnabled(void)
{
    return s_trackEnabled;
}

/** v2.8：运行时修改循迹速度上限（夹在 TRACK_SPEED_MAX_MIN ~ TRACK_SPEED_MAX_LIMIT）。
 *  若当前已有更快的 go 指令，同步把指令压到新上限（目标仍走斜坡，不阶跃）。 */
void Control_SetTrackSpeedMax(float v)
{
    if (!isfinite(v)) { return; }
    if (v < TRACK_SPEED_MAX_MIN)   { v = TRACK_SPEED_MAX_MIN; }
    if (v > TRACK_SPEED_MAX_LIMIT) { v = TRACK_SPEED_MAX_LIMIT; }
    s_trackSpeedMax = v;
    if (s_trackEnabled && fabsf(s_speedCmd) > v)
    {
        s_speedCmd = (s_speedCmd > 0.0f) ? v : -v;
    }
}

float Control_GetTrackSpeedMax(void)
{
    return s_trackSpeedMax;
}

void Control_SetTrackOutMax(float v)
{
    if (!isfinite(v)) { return; }
    if (v < 20.0f) { v = 20.0f; }
    if (v > 80.0f) { v = 80.0f; }
    s_trackOutMax = v;
    TrackPID.OutMax = v;
    TrackPID.OutMin = -v;
}

void Control_SetTrackLostHoldTicks(uint8_t n)
{
    if (n > 10) { n = 10; }             /* 蓝牙 TrackHold 单位仍为100ms；默认值来自 TRACK_LOST_HOLD_MS */
    s_trackLostHoldMs = (uint16_t)n * 100u;
}

/** 遥控：设定速度指令（转/秒），正=前进 负=后退，自动限幅 ±3。
 *  写入 s_speedCmd，由速度环每拍斜坡逼近，指令不直接突变速度环目标 */
float Control_SetSpeedTarget(float t)
{
    float lim = SPEED_CMD_MAX;          /* 遥控通用限幅 ±3 转/秒 */
    if (!isfinite(t)) { t = 0.0f; }     /* v2.5：NaN/Inf 不接受；NaN 当作停车 */
    if (fabsf(t) > 0.05f) { s_trackLostStopDone = 0; }  /* v2.7：新 go 指令允许在丢线时再触发一次受控停车 */
    if (s_trackEnabled && lim > s_trackSpeedMax) { lim = s_trackSpeedMax; }  /* v2.8：循迹模式运行时速度上限 */
    if (t >  lim) { t =  lim; }
    if (t < -lim) { t = -lim; }
    s_speedCmd = t;
    return t;                           /* 返回实际限幅值，蓝牙回显不再骗人 */
}

/** 遥控：设定转向差速偏移（PWM 量），正/负=左右，自动限幅 ±40 */
void Control_SetSteer(int16_t d)
{
    if (d >  40) { d =  40; }
    if (d < -40) { d = -40; }
    s_steerPWM = d;
}

/** 遥控停车（保持直立）：只清速度给定并发复位请求，由 50ms ISR 统一处理状态；
 *  不直接把 SpeedPID.Target 清零——保留 50ms 斜坡受控减速，避免急刹反向过冲。
 *  真正的硬停仍是 Control_Stop()（K1 / 倒地保护 / 任务完成）。 */
void Control_StopMove(void)
{
    s_speedCmd = 0.0f;
    s_steerPWM = 0;
    s_stopMoveReq = 1;
}

/** 角度零点示教：采样 1 秒 AngleAcc 平均存为零点。调用期间车必须静止在平衡点！
 *  v2.5：只累加成功读到的样本；有效样本不足 80% 不写 Flash，返回 0。
 *  v2.8.1：增加手抖/角度超范围检查；Flash 改为 A/B 槽校验保存，失败保留旧零点并返回 0。
 *  v2.8.2：同步估计并修正陀螺仪 Y 轴零偏——只调加速度零点时，滤波角会被陀螺残余零漂拉回原偏置
 *          （现象：示教成功但主界面 A 仍是 -0.4）。用 1s 内的加速度角斜率扣除真实倾斜速度，再
 *          把剩余角速度作为陀螺零漂修正掉，保证示教后 A 稳态回到 0。 */
uint8_t Control_AngleTeachZero(void)
{
    int16_t AX, AY, AZ, GX, GY, GZ;
    float   sum = 0.0f;
    float   vmin = 1.0e9f, vmax = -1.0e9f;
    float   sumT = 0.0f, sumTT = 0.0f, sumTVal = 0.0f, sumGy = 0.0f;
    int16_t i;
    uint16_t good = 0;
    float mean;
    float slopeDps, meanGy, gyroRateDps, residualDps, newGyroBias;
    uint32_t t0;

    /* v2.5：示教在主循环里读 I2C，而 TIM6 的 Angle_Update 也会读同一个 I2C；
       两个 HAL_I2C 事务并发会互相打断，导致示教读到旧值/误报 IMU 故障。
       示教期间车必须是停止的，这里只暂停 TIM6 中断 1s（SysTick/USART 照常）。 */
    HAL_NVIC_DisableIRQ(TIM6_DAC_IRQn);
    s_zeroTeachErr = 0u;
    t0 = HAL_GetTick();

    for (i = 0; i < 100; i++)           /* 100 × 10ms = 1 秒 */
    {
        if (MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ))
        {
            float tMs = (float)(HAL_GetTick() - t0);
            float val = -atan2f((float)AX, (float)AZ) / 3.1415926f * 180.0f + ANGLE_CENTER_OFFSET;
            sum += val;
            sumT += tMs;
            sumTT += tMs * tMs;
            sumTVal += tMs * val;
            sumGy += (float)GY;
            if (val < vmin) { vmin = val; }
            if (val > vmax) { vmax = val; }
            good++;
        }
        HAL_Delay(10);
    }

    if (good < 80)
    {
        HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
        ImuFaultFlag = 1;
        s_zeroTeachErr = 1u;
        return 0;                       /* IMU 读数不稳：不覆盖旧零点、不写 Flash */
    }
    if ((vmax - vmin) > ZERO_TEACH_MAX_SPAN_DEG)
    {
        HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
        s_zeroTeachErr = 2u;
        return 0;                       /* 示教 1s 内手抖/车身晃动过大：拒绝保存 */
    }

    mean = sum / (float)good;
    if (!isfinite(mean) || fabsf(mean) > 15.0f)
    {
        HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
        s_zeroTeachErr = 3u;
        return 0;                       /* 姿态离谱（超 ±15° 保护）：拒绝保存 */
    }

    /* v2.8.2：用直线回归估计 1s 内加速度角的倾斜角速度（°/s），从陀螺平均读数中扣除；
       剩下的就是陀螺 Y 轴残余零漂。手扶缓慢倾斜也能扣掉真实转动，避免把转动写成零偏。 */
    slopeDps = 0.0f;
    {
        float den = (float)good * sumTT - sumT * sumT;
        if (den > 1.0f)
        {
            slopeDps = ((float)good * sumTVal - sumT * sum) / den * 1000.0f;
        }
    }
    meanGy = sumGy / (float)good;
    gyroRateDps = (meanGy - (float)GYRO_Y_OFFSET - s_gyroYBias) / GYRO_LSB_PER_DPS;
    residualDps = gyroRateDps - slopeDps;
    if (!isfinite(slopeDps) || !isfinite(residualDps) ||
        fabsf(slopeDps) > ZERO_TEACH_MAX_SLOPE_DPS ||
        fabsf(residualDps) > ZERO_TEACH_MAX_RESIDUAL_DPS)
    {
        HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
        s_zeroTeachErr = 2u;
        return 0;                       /* 示教时手在晃动/倾斜太快：拒绝保存 */
    }
    newGyroBias = s_gyroYBias + residualDps * GYRO_LSB_PER_DPS;

    /* v2.8.1：TIM6 保持关闭直到 Flash 写+校验完成，避免写 Flash 期间 ISR 使用半更新状态 */
    if (!Control_SaveZero(mean))
    {
        HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
        s_zeroTeachErr = 4u;
        return 0;                       /* 写 Flash 失败/校验不过：旧零点继续有效 */
    }

    s_angleZeroTrim = mean;
    s_gyroYBias = newGyroBias;          /* v2.8.2：把陀螺残余零漂一起消掉，避免 A 被拉回原偏置 */
    Angle = 0.0f;                       /* 滤波器同步归零，避免示教瞬态 */
    s_imuPrevAngle = 0.0f;
    s_imuAngleValid = 0u;
    ImuFaultFlag = 0;                   /* 本次示教读到了足够有效样本，清故障状态 */
    /* v2.5：重新示教 = 重新标定，重心慢偏置估计也清零，下次站在平衡点再慢慢学 */
    s_angleTrim = 0.0f;
    s_trimClamped = 0;
    s_trimZeroing = 0;
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);  /* 状态全部更新完再恢复控制中断 */
    return 1;
}

/** 陀螺仪零偏自动标定：采样 1 秒取平均。调用期间车必须保持静止！
 *  v2.5：只累加成功样本；有效样本不足 160/200 返回 0，不强改已有零偏。 */
uint8_t Control_GyroCalibrate(void)
{
    int16_t AX, AY, AZ, GX, GY, GZ;
    int32_t sumY = 0, sumZ = 0;
    int16_t i;
    uint16_t good = 0;

    for (i = 0; i < 200; i++)           /* 200 × 5ms = 1 秒 */
    {
        if (MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ))
        {
            sumY += GY;
            sumZ += GZ;
            good++;
        }
        HAL_Delay(5);
    }
    if (good < 160)
    {
        ImuFaultFlag = 1;
        return 0;
    }
    s_gyroYBias = (float)sumY / (float)good;
    s_gyroZBias = (float)sumZ / (float)good;
    return 1;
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

/* v2.4 速度平滑值（常规环刹车判定用）+ 前进起步助推状态
   v2.8.9 循迹专用匀速环状态（仅 s_trackEnabled 且行驶时使用） */
static float    s_speedFilt = 0.0f;
static uint8_t  s_startKick = 0;          /* 1=正在起步助推（常规环） */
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
    s_trackSpeedMax = TRACK_SPEED_MAX;
    s_trackOutMax = TRACK_OUT_MAX;
    s_trackLostHoldMs = TRACK_LOST_HOLD_MS;
    TrackPID.OutMax = s_trackOutMax;  TrackPID.OutMin = -s_trackOutMax;  TrackPID.OutOffset = 0;
    TrackPID.ErrorIntMax = TRACK_INT_MAX;  TrackPID.ErrorIntMin = TRACK_INT_MIN;
    TrackPID.IntLeak = 1.0f;              /* 循迹环保持普通积分 */

    PID_Init(&AnglePID);  PID_Init(&SpeedPID);  PID_Init(&TrackPID);
    s_speedFilt = 0.0f;  s_startKick = 0;  s_startKickTicks = 0;  s_speedCmdLast = 0.0f;
    Control_LoadZero();               /* 恢复上次示教的角度零点（若有） */
    ImuFaultFlag = 0;  ImuNoisyFlag = 0;  ImuInitFailFlag = 0;
    s_imuErrCnt = 0;  s_imuNoisyHold = 0;  s_imuAngleValid = 0;  s_imuPrevAngle = Angle;
    /* v2.5/v2.6：上电默认按编译宏决定是否开启慢自整定；偏置从 0 开始学 */
    s_angleTrim = 0.0f;
    s_trimEnabled = SPEED_TRIM_ENABLE;
    s_trimClamped = 0;
    s_trimReq = 0;
    s_trimZeroing = 0;
    s_trimSettle = 0;
    s_trackEnabled = TRACK_ENABLE_DEFAULT;
    s_trackReq = 0;
    s_trackLostMs = 0;  s_trackLostSearching = 0;
    s_trackLostStopDone = 0;
    Track_ResetSpeedAvg();
    s_trackDiffCmd = 0.0f;
    RunFlag = 0;  CarState = CAR_IDLE;
}

void Control_Start(void)
{
    if (ImuInitFailFlag) { return; }    /* v2.6：开机 MPU 初始化/标定失败时禁止启动，复位后再试 */
    s_stopMoveReq = 0;
    s_trimSettle = 0;
    s_trackLostMs = 0;  s_trackLostSearching = 0;
    s_trackLostStopDone = 0;
    PID_Init(&AnglePID);  PID_Init(&SpeedPID);  PID_Init(&TrackPID);
    Odometer = 0;  Yaw = 0;  VertexCount = 0;  FallFlag = 0;
    lastVertexOdometer = -10000.0f;
    s_speedFilt = 0.0f;  s_startKick = 0;  s_startKickTicks = 0;  s_speedCmdLast = 0.0f;
    s_speedCmd = 0.0f;  s_steerPWM = 0;     /* 遥控指令也清零，防上次残留 */
    /* v2.8.6：K1 启动只进入站立运动模式，不再记忆/自动恢复循迹或前进指令；
       必须启动后再发 [line,1] 才开始循迹前进 */
    s_trackEnabled = 0;  s_trackReq = 0;
    s_trackLostMs = 0;  s_trackLostSearching = 0;  s_trackLostStopDone = 0;
    s_trackDiffCmd = 0.0f;  s_trackSpeedScale = 1.0f;  s_trackLostDir = 0.0f;
    Track_ResetSpeedAvg();
    TrackPID.Out = 0.0f;
    /* v2.5：重新启动时清 IMU 故障/噪声计数，让修好/重新固定后的传感器可重新学习；
       若仍然读失败，50ms 后会再次触发硬停。 */
    ImuFaultFlag = 0;  ImuNoisyFlag = 0;
    s_imuErrCnt = 0;  s_imuNoisyHold = 0;  s_imuAngleValid = 0;  s_imuPrevAngle = Angle;
    /* v2.5：启停都清显示/输出量，避免停车后 OLED/遥测还显示旧 PWM 或旧差速 */
    AvePWM = 0;  DifPWM = 0;  LeftPWM = 0;  RightPWM = 0;
    RunFlag = 1;  CarState = CAR_RUN;
    Motor_Standby(1);                 // 使能 TB6612
}

void Control_Stop(void)
{
    RunFlag = 0;
    /* 任务完成时调用者先置 CAR_DONE，再调本函数硬停；不要把它覆盖成 IDLE */
    if (CarState != CAR_DONE) { CarState = CAR_IDLE; }
    s_stopMoveReq = 0;
    s_trimSettle = 0;
    s_trackLostMs = 0;  s_trackLostSearching = 0;
    s_trackLostStopDone = 0;
    s_trackDiffCmd = 0.0f;  s_trackSpeedScale = 1.0f;  s_trackLostDir = 0.0f;
    Track_ResetSpeedAvg();
    s_speedCmd = 0.0f;  s_steerPWM = 0;
    /* v2.8.6：关闭 K1 停止后不记忆任何运动指令（含循迹模式），下次启动须重新发 [line,1] */
    s_trackEnabled = 0;  s_trackReq = 0;
    TrackPID.Out = 0.0f;  DifPWM = 0;
    s_speedFilt = 0.0f;  s_startKick = 0;  s_startKickTicks = 0;  s_speedCmdLast = 0.0f;
    SpeedPID.Target = 0.0f;  SpeedPID.Out = 0.0f;  SpeedPID.ErrorInt = 0.0f;
    AnglePID.Target = 0.0f;  AnglePID.Out = 0.0f;
    AvePWM = 0;  DifPWM = 0;  LeftPWM = 0;  RightPWM = 0;
    Motor_SetPWM(1, 0);  Motor_SetPWM(2, 0);
    Motor_Standby(0);                 // 关断 TB6612
}

/* ---------------- 姿态解算（10ms） ---------------- */
static void Angle_Update(void)
{
    int16_t AX, AY, AZ, GX, GY, GZ;
    uint8_t ok = MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);

    if (!ok)
    {
        /* v2.5：读失败时不再把旧陀螺值继续积分。单拍只计数/冻结自整定，
           连续失败达到 IMU_ERR_LIMIT 则判 IMU 故障并硬停（避免用假角度保持平衡）。 */
        if (s_imuErrCnt < 0xFFFFu) { s_imuErrCnt++; }
        s_imuNoisyHold = IMU_NOISY_HOLD;
        ImuNoisyFlag = 1;
        s_imuAngleValid = 0;
        if (s_imuErrCnt >= IMU_ERR_LIMIT)
        {
            ImuFaultFlag = 1;
            if (RunFlag) { Control_Stop(); }
        }
        return;
    }
    s_imuErrCnt = 0;

    float prevAngle = Angle;            /* 本拍失败时回退，避免 NaN 污染后续积分 */
    float gy = (float)GY - GYRO_Y_OFFSET - s_gyroYBias;
    float gz = (float)GZ - GYRO_Z_OFFSET - s_gyroZBias;

    /* 加速度求俯仰角（含机械中心角校准 + 示教零点） */
    AngleAcc = -atan2f((float)AX, (float)AZ) / 3.1415926f * 180.0f + ANGLE_CENTER_OFFSET
               - s_angleZeroTrim;

    /* 陀螺仪在上次滤波角上积分 */
    float angleGyro = Angle + gy / GYRO_LSB_PER_DPS * ANGLE_DT;

    /* 互补滤波 */
    Angle = COMPLEMENT_ALPHA * AngleAcc + (1.0f - COMPLEMENT_ALPHA) * angleGyro;

    if (!isfinite(Angle) || !isfinite(AngleAcc))
    {
        Angle = prevAngle;              /* 本拍坏数据不进入后续积分 */
        AngleAcc = prevAngle;
        ImuFaultFlag = 1;
        s_imuNoisyHold = IMU_NOISY_HOLD;
        ImuNoisyFlag = 1;
        if (RunFlag) { Control_Stop(); }
        return;
    }

    /* v2.5：IMU 松动/振动检测。只置状态标志给“慢自整定”冻结用，不直接硬停：
       加速度模长明显偏离 1g，或相邻 10ms 角度跳变超过阈值。 */
    {
        float ax = (float)AX, ay = (float)AY, az = (float)AZ;
        float g  = sqrtf(ax * ax + ay * ay + az * az) / 16384.0f;
        uint8_t noisy = (g < IMU_ACCEL_MIN_G || g > IMU_ACCEL_MAX_G) ? 1u : 0u;
        if (s_imuAngleValid &&
            fabsf(Angle - s_imuPrevAngle) > IMU_ANGLE_JUMP_DEG) { noisy = 1u; }
        if (fabsf(gy) / GYRO_LSB_PER_DPS > IMU_GYRO_NOISY_DPS ||
            fabsf(gz) / GYRO_LSB_PER_DPS > IMU_GYRO_NOISY_DPS) { noisy = 1u; }
        if (noisy) { s_imuNoisyHold = IMU_NOISY_HOLD; }
        else if (s_imuNoisyHold > 0) { s_imuNoisyHold--; }
        ImuNoisyFlag = (s_imuNoisyHold > 0) ? 1u : 0u;
    }
    s_imuPrevAngle = Angle;
    s_imuAngleValid = 1;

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
#if TRACK_BRAKE_STEER_ENABLE
    if (s_trackEnabled)
    {
        /* v2.8.13：循迹时外侧不补、内侧减速/反转。左右差速幅值仍为 |DifPWM|，
           但不再把 |DifPWM|/2 直接加到外侧轮上；平均速度交给原有速度环闭环。 */
        if (DifPWM >= 0)
        {
            LeftPWM  = AvePWM;
            RightPWM = (int16_t)(AvePWM - DifPWM);
        }
        else
        {
            LeftPWM  = (int16_t)(AvePWM + DifPWM);
            RightPWM = AvePWM;
        }
    }
    else
#endif
    {
        /* 非循迹：保持手动前进/后退/转弯原有对称混控，不改手感 */
        LeftPWM  = (int16_t)(AvePWM + DifPWM / 2);
        RightPWM = (int16_t)(AvePWM - DifPWM / 2);
    }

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
            /* v2.8.14：循迹持续模式下，到达任务顶点只计数/提示，不自动 Control_Stop() 退出循迹；
               非循迹任务模式仍按原逻辑完成停车。 */
            if (!TRACK_PERSISTENT_ENABLE || !s_trackEnabled)
            {
                CarState = CAR_DONE;
                Control_Stop();                // 到达终点：停车
                return;
            }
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
            /* v2.5：停机时把显示量也清零，OLED/遥测不再残留旧 PWM */
            AvePWM = 0;
            LeftPWM = 0;
            RightPWM = 0;
            Motor_SetPWM(1, 0);
            Motor_SetPWM(2, 0);
        }
    }

    /* === 50ms：速度环 + 传感器采样 + 状态机 === */
    if (++cntSpeed >= CTRL_SPEED_DIV)
    {
        cntSpeed = 0;
        Speed_Update();

        /* v2.5：主循环 [stop] 请求在这里统一复位，避免和 TIM6 抢多字段写。
           注意保留 SpeedPID.Target，让下面的斜坡受控减速——不要直接清零造成急刹。 */
        if (s_stopMoveReq)
        {
            s_stopMoveReq = 0;
            s_speedFilt = AveSpeed;          /* 用当前速度对齐 EMA，不留下旧方向 */
            s_startKick = 0;
            s_startKickTicks = 0;
            s_speedCmdLast = 0.0f;
            SpeedPID.ErrorInt = 0.0f;
            SpeedPID.Out = 0.0f;
            s_trackDiffCmd = 0.0f;
            DifPWM = 0;                      /* 清掉上一段转向差速 */
            Track_ResetSpeedAvg();
        }

        /* v2.5：蓝牙 [trim,1/0] 请求在 ISR 里统一处理（见 Control_SetTrimEnable） */
        if (s_trimReq == 1u)
        {
            s_trimReq = 0;
            s_trimEnabled = 1;
            s_trimZeroing = 0;
            if (!RunFlag)
            {
                s_angleTrim = 0.0f;         /* 停机状态：重新学；运行中保留偏置防跳变 */
                s_trimClamped = 0;
            }
        }
        else if (s_trimReq == 2u)
        {
            s_trimReq = 0;
            s_trimEnabled = 0;
            s_trimClamped = 0;
            if (!RunFlag)
            {
                s_angleTrim = 0.0f;         /* 停机状态可以直接清 */
                s_trimZeroing = 0;
            }
            else
            {
                s_trimZeroing = 1;          /* 运行中不能阶跃清 2.5° 角度目标，会带倒 */
            }
        }
        if (s_trimZeroing)
        {
            if (s_angleTrim > SPEED_TRIM_ZERO_RATE)
            {
                s_angleTrim -= SPEED_TRIM_ZERO_RATE;
            }
            else if (s_angleTrim < -SPEED_TRIM_ZERO_RATE)
            {
                s_angleTrim += SPEED_TRIM_ZERO_RATE;
            }
            else
            {
                s_angleTrim = 0.0f;
                s_trimZeroing = 0;
            }
        }

        if (RunFlag)
        {
            /* v2.8.18：维护最近 TRACK_STUCK_WIN_N×50ms 的滑动平均速度（用于回正后卡住检测） */
            {
                s_speedAvgSum -= s_speedAvgBuf[s_speedAvgIdx];
                s_speedAvgBuf[s_speedAvgIdx] = AveSpeed;
                s_speedAvgSum += AveSpeed;
                s_speedAvgIdx++;
                if (s_speedAvgIdx >= TRACK_STUCK_WIN_N) { s_speedAvgIdx = 0; }
                if (s_speedAvgCount < TRACK_STUCK_WIN_N) { s_speedAvgCount++; }
                s_speedAvg = (s_speedAvgCount > 0) ? (s_speedAvgSum / (float)s_speedAvgCount) : 0.0f;
            }

            /* v2.8.12：循迹自动前进（[line,1] 的 0.5 转/秒）与手动 [go,0.5] 完全共用
               同一套常规速度环代码：同样的 SPEED_* 参数、目标斜坡、分段刹车、起步助推和 trim。
               v2.8.13：仅在循迹开启时按黑线偏差把“速度目标”乘 s_trackSpeedScale（转弯放宽、回正慢慢恢复），
               环路、参数、直立环均不改；非循迹模式 s_trackSpeedScale 始终为 1。 */
            float speedGoal = s_speedCmd;
            if (s_trackEnabled) { speedGoal *= s_trackSpeedScale; }

            /* 目标速度斜坡：常规环用 0.05/50ms；指令为0（停车）时用受控减速斜坡。 */
            {
                float ramp = (speedGoal == 0.0f) ? SPEED_STOP_RAMP : SPEED_TARGET_RAMP;
                if (SpeedPID.Target < speedGoal)
                {
                    SpeedPID.Target += ramp;
                    if (SpeedPID.Target > speedGoal) { SpeedPID.Target = speedGoal; }
                }
                else if (SpeedPID.Target > speedGoal)
                {
                    SpeedPID.Target -= ramp;
                    if (SpeedPID.Target < speedGoal) { SpeedPID.Target = speedGoal; }
                }
            }

            /* v2.6：记录“零速命令 + 速度目标已回零”稳定了多久；
               慢自整定要等稳定 0.5s 后才学，避免把 stop 减速/滑行瞬态当重心偏置 */
            if (fabsf(s_speedCmd) < 0.05f && fabsf(SpeedPID.Target) < 0.05f)
            {
                if (s_trimSettle < 250) { s_trimSettle++; }
            }
            else
            {
                s_trimSettle = 0;
            }

            /* 速度环 → 角度目标（v2.8.12：循迹自动前进与手动 go 共用 v2.8.7 常规速度环） */
            SpeedPID.Actual = AveSpeed;
            PID_Update(&SpeedPID);

                /* v2.0 超速分段刹车：速度误差超过死区（SPEED_BRAKE_DB）后，
                   在普通比例之上追加一份大力道，误差越大刹车越狠；
                   静止/小扰动时误差不超死区，完全不插手——
                   站立手感不受高增益影响（v1.6/v1.7 整体加增益站着抖的教训）。
                   刹车方式 = 请求更大的后仰角，由平衡环执行，本身不超 6° 上限。
                   刹车改用平滑速度判定（指数平均），滤掉编码器毛刺——真被推是持续快。 */
                {
                    float e_fast = SpeedPID.Target - AveSpeed;   /* 瞬时误差，基础 P 用 */
                    float e, ae;

                    /* 过零/换向时 EMA 还停在旧方向的话，先对齐到实际速度 */
                    if ((AveSpeed > 0.0f && s_speedFilt < 0.0f) ||
                        (AveSpeed < 0.0f && s_speedFilt > 0.0f))
                    {
                        s_speedFilt = AveSpeed;
                    }
                    s_speedFilt = s_speedFilt * 0.6f + AveSpeed * 0.4f;  /* 平滑速度 */
                    e  = SpeedPID.Target - s_speedFilt;
                    ae = fabsf(e);
                    /* 只有快/慢误差同号时才追加 brake；过零瞬间异号 = 滤波滞后 */
                    if (ae > SPEED_BRAKE_DB &&
                        ((e_fast > 0.0f && e > 0.0f) ||
                         (e_fast < 0.0f && e < 0.0f)))
                    {
                        float extra = (ae - SPEED_BRAKE_DB) * SPEED_BRAKE_KP;
                        SpeedPID.Out += (e > 0) ? extra : -extra;
                        if (SpeedPID.Out > SpeedPID.OutMax) { SpeedPID.Out = SpeedPID.OutMax; }
                        if (SpeedPID.Out < SpeedPID.OutMin) { SpeedPID.Out = SpeedPID.OutMin; }
                    }
                }

                /* v2.4 前进起步助推：收到 go（0→正指令）时开始，平滑速度起来或超时即撤掉。
                   只加在前进方向，站立（s_speedCmd=0）和匀速阶段都不参与 */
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

                /* v2.8.18：回正后“卡住/前后抖动不前进”检测。
                   条件：循迹开启、|偏差|≤0.25 且至少一路压线、速度目标已恢复到≥0.2、
                   但最近400ms窗口平均速度|s_speedAvg|<0.06；连续满足400ms后给一次小前倾助推。
                   v2.8.19：撤助推不再看瞬时 s_speedFilt，而是窗口平均速度连续>0满1s才撤
                   （中途平均速度≤0则重新计时）；2000ms仅作安全超时。 */
                if (!TRACK_STUCK_ENABLE || !s_trackEnabled)
                {
                    s_trackStuckMs = 0;
                    s_trackKickMs = 0;
                    s_trackKickGoodMs = 0;
                    s_trackKickCooldownMs = 0;
                    s_trackKickActive = 0;
                }
                else
                {
                    uint8_t stuckMask = Tracking_IsOnline() ? Tracking_GetMask() : 0u;
                    uint8_t centered = (stuckMask != 0u &&
                                        fabsf(Tracking_GetError()) <= TRACK_STUCK_CENTER_ERR) ? 1u : 0u;

                    if (s_trackKickActive)
                    {
                        if (s_trackKickMs < 60000u) { s_trackKickMs += 50u; }
                        if (s_speedAvg > 0.0f)
                        {
                            if (s_trackKickGoodMs < 60000u) { s_trackKickGoodMs += 50u; }
                        }
                        else
                        {
                            s_trackKickGoodMs = 0;
                        }
                        if (s_trackKickGoodMs >= TRACK_STUCK_KICK_GOOD_MS ||
                            s_trackKickMs >= TRACK_STUCK_KICK_MAX_MS)
                        {
                            s_trackKickActive = 0;
                            s_trackKickGoodMs = 0;
                            s_trackKickCooldownMs = TRACK_STUCK_COOLDOWN_MS;
                        }
                    }
                    else if (s_trackKickCooldownMs > 0u)
                    {
                        s_trackKickCooldownMs = (s_trackKickCooldownMs > 50u) ?
                                                (uint16_t)(s_trackKickCooldownMs - 50u) : 0u;
                    }

                    if (s_trackKickActive)
                    {
                        s_trackStuckMs = 0;
                    }
                    else if (s_trackKickCooldownMs == 0u &&
                             s_speedCmd > 0.05f &&
                             SpeedPID.Target >= TRACK_STUCK_TARGET_MIN &&
                             centered && !s_trackLostSearching &&
                             fabsf(s_speedAvg) < TRACK_STUCK_AVG_MAX)
                    {
                        if (s_trackStuckMs < 60000u) { s_trackStuckMs += 50u; }
                        if (s_trackStuckMs >= TRACK_STUCK_CONFIRM_MS)
                        {
                            s_trackStuckMs = 0;
                            s_trackKickActive = 1;
                            s_trackKickMs = 0;
                            s_trackKickGoodMs = 0;
                        }
                    }
                    else
                    {
                        s_trackStuckMs = 0;
                    }

                    if (s_trackKickActive)
                    {
                        SpeedPID.Out += TRACK_STUCK_KICK_DEG;
                        if (SpeedPID.Out > SpeedPID.OutMax) { SpeedPID.Out = SpeedPID.OutMax; }
                        if (SpeedPID.Out < SpeedPID.OutMin) { SpeedPID.Out = SpeedPID.OutMin; }
                    }
                }

            /* v2.5/v2.8.9：重心/配平慢速自整定（SPEED_TRIM_ENABLE 默认 1 自动开启）。
               把慢偏置 s_angleTrim 叠加到角度目标，只在：
                 - 零速命令（站立/stop 后）
                 - 速度环输出未接近饱和（抗饱和）
                 - 速度误差在 0.08~1.0 rev/s（小抖动/大瞬态都不学）
                 - |Angle| < 15°、无起步助推、IMU 无读失败/噪声
               条件下每 50ms 最多改 0.015°（0.3°/s）。偏置限 ±2.5°，顶限幅会置 clamped。 */
            {
                float e_raw = SpeedPID.Target - AveSpeed;

                if (s_trimEnabled &&
                    fabsf(s_speedCmd) < 0.05f &&
                    fabsf(SpeedPID.Target) < 0.05f &&   /* v2.6：必须真正停稳，不在 stop 减速斜坡中学习 */
                    s_trimSettle >= 10 &&                /* v2.6：零速目标稳定 0.5s 后再学，避开减速/滑行瞬态 */
                    fabsf(SpeedPID.Out) < SPEED_TRIM_OUT_GUARD &&
                    fabsf(e_raw) < SPEED_TRIM_E_MAX &&
                    fabsf(e_raw) > SPEED_TRIM_DEADBAND &&
                    fabsf(Angle) < SPEED_TRIM_ANGLE_MAX &&
                    !s_startKick && !ImuFaultFlag && !ImuNoisyFlag &&
                    s_imuErrCnt == 0)
                {
                    float d = SPEED_TRIM_KI * e_raw;
                    if (d >  SPEED_TRIM_RATE) { d =  SPEED_TRIM_RATE; }
                    if (d < -SPEED_TRIM_RATE) { d = -SPEED_TRIM_RATE; }
                    s_angleTrim += d;
                    if (s_angleTrim >  SPEED_TRIM_MAX) { s_angleTrim =  SPEED_TRIM_MAX; }
                    if (s_angleTrim < -SPEED_TRIM_MAX) { s_angleTrim = -SPEED_TRIM_MAX; }
                }

                /* 顶到限幅且误差仍把它往外推：说明机械配平/零点偏得太多，需要人工处理 */
                s_trimClamped =
                    (s_trimEnabled &&
                     fabsf(s_angleTrim) >= (SPEED_TRIM_MAX - 0.001f) &&
                     ((s_angleTrim > 0.0f && e_raw > 0.0f) ||
                      (s_angleTrim < 0.0f && e_raw < 0.0f))) ? 1u : 0u;

                {
                    float angleCmd = SpeedPID.Out + s_angleTrim;
                    float outLim = SpeedPID.OutMax;
                    if (angleCmd > outLim) { angleCmd = outLim; }
                    if (angleCmd < -outLim) { angleCmd = -outLim; }
                    AnglePID.Target = angleCmd;
                }
            }

            /* 灰度采样只放在主循环（OLED 刷新处约 25~40ms 一次，足够覆盖 18mm 十字）。
               绝不能在 TIM6 中断里调 Tracking_Update()：其内部 HAL_I2C 阻塞调用和
               HAL_Delay 依赖 SysTick，中断里等不到滴答会永久卡死（2026-12-08 实测：
               按 K1 后 RunFlag=1 走到这里，整机冻结）。 */

            /* v2.8.17：丢线保持/搜索放在 50ms 速度分支，保证 250ms 保持可按 50ms 粒度计时。
               压线或静止时只复位丢线计时，不改正常循迹差速（由100ms循迹环负责）。 */
            if (s_trackEnabled)
            {
                uint8_t lostMask = Tracking_IsOnline() ? Tracking_GetMask() : 0u;
                uint8_t lostMoving = (fabsf(s_speedCmd) > 0.05f ||
                                      fabsf(SpeedPID.Target) > 0.05f ||
                                      fabsf(AveSpeed) > 0.10f) ? 1u : 0u;
                if (lostMask == 0u && lostMoving)
                {
                    float outMax = s_trackOutMax;
                    float d;
                    if (s_trackLostMs < 60000u) { s_trackLostMs += 50u; }

                    if (s_trackLostMs <= s_trackLostHoldMs)
                    {
                        /* 保持丢线前平滑后的差速，不积分、不清 PID 状态 */
                        d = s_trackDiffCmd;
                    }
                    else
                    {
                        /* 保持时间到：朝最后见到黑线的方向原地慢转搜索；
                           50ms 最大变化 TRACK_DIFF_SLEW/2，等效原 6 PWM/100ms */
                        float search, delta;
                        float step = TRACK_DIFF_SLEW * 0.5f;
                        if (!s_trackLostSearching)
                        {
                            PID_Init(&TrackPID);   /* 清 PID 状态，避免长时间丢线后带着旧微分冲击 */
                            s_trackLostSearching = 1;
                        }
                        search = s_trackLostDir * TRACK_LOST_SEARCH_DIFF;
                        if (search >  outMax) { search =  outMax; }
                        if (search < -outMax) { search = -outMax; }
                        delta = search - s_trackDiffCmd;
                        if (delta >  step) { delta =  step; }
                        if (delta < -step) { delta = -step; }
                        s_trackDiffCmd += delta;
                        d = s_trackDiffCmd;
                    }

                    d += (float)s_steerPWM;
                    if (d >  outMax) { d =  outMax; }
                    if (d < -outMax) { d = -outMax; }
                    DifPWM = (int16_t)d;
                }
                else
                {
                    s_trackLostMs = 0;  s_trackLostSearching = 0;
                    if (!lostMoving)
                    {
                        PID_Init(&TrackPID);
                        s_trackDiffCmd = 0.0f;
                        DifPWM = s_steerPWM;
                    }
                }
            }

            /* 状态机 / 顶点 */
            StateMachine_Update();
        }
    }

    /* === 100ms：循迹环（最外环保持最慢，否则速度环的动态会漏进来，两环互相打架） === */
    if (++cntTrack >= CTRL_TRACK_DIV)
    {
        cntTrack = 0;

        /* v2.7：蓝牙 [line,1/0] 请求在这里统一生效，复位 PID 状态避免切换冲击 */
        if (s_trackReq == 1u)
        {
            s_trackReq = 0;
            s_trackEnabled = 1;
            PID_Init(&TrackPID);
            s_trackLostMs = 0;  s_trackLostSearching = 0;
            s_trackLostStopDone = 0;
            s_trackDiffCmd = 0.0f;
            s_trackSpeedScale = 1.0f;
            s_trackLostDir = 0.0f;
            /* v2.8.6：开启循迹即自动前进 0.5 转/秒；只允许在 K1 已启动的运动模式下触发，
               停止状态不缓存请求，下次 K1 启动仍保持站立 */
            if (RunFlag)
            {
                s_speedCmd = TRACK_AUTO_SPEED;
                if (s_speedCmd > s_trackSpeedMax) { s_speedCmd = s_trackSpeedMax; }
                if (s_speedCmd < -s_trackSpeedMax) { s_speedCmd = -s_trackSpeedMax; }
            }
            else
            {
                s_trackEnabled = 0;
                s_speedCmd = 0.0f;
            }
        }
        else if (s_trackReq == 2u)
        {
            s_trackReq = 0;
            s_trackEnabled = 0;
            PID_Init(&TrackPID);
            s_trackLostMs = 0;  s_trackLostSearching = 0;
            s_trackLostStopDone = 0;
            s_trackDiffCmd = 0.0f;
            s_trackSpeedScale = 1.0f;
            s_trackLostDir = 0.0f;
            DifPWM = s_steerPWM;        /* 关闭循迹：仅保留手动转向差速 */
            if (RunFlag) { Control_StopMove(); }   /* v2.8.5：退出循迹自动前进时受控停车，避免无循迹继续直冲 */
        }

        if (RunFlag)
        {
            if (!s_trackEnabled)
            {
                /* v2.7：循迹关闭时完全旁路，保持 v2.6 手动前进/后退/转弯行为 */
                TrackPID.Out = 0.0f;
                DifPWM = s_steerPWM;
                s_trackLostMs = 0;  s_trackLostSearching = 0;
                s_trackLostStopDone = 0;
                s_trackDiffCmd = 0.0f;
                s_trackSpeedScale = 1.0f;
                s_trackLostDir = 0.0f;
            }
            else
            {
                uint8_t mask = Tracking_IsOnline() ? Tracking_GetMask() : 0u;
                /* v2.7：只有收到行驶指令/正在减速/已有速度时才让循迹环出力；
                   站立（s_speedCmd=0、Target≈0、AveSpeed≈0）时保持不动，避免原地扭轮 */
                uint8_t moving = (fabsf(s_speedCmd) > 0.05f ||
                                  fabsf(SpeedPID.Target) > 0.05f ||
                                  fabsf(AveSpeed) > 0.10f) ? 1u : 0u;

                if (mask != 0u && moving)
                {
                    /* 至少一路压到黑线且处于行驶/减速状态：正常循迹差速 */
                    s_trackLostMs = 0;  s_trackLostSearching = 0;
                    s_trackLostStopDone = 0;
                    TrackPID.Actual = Tracking_GetError();
                    PID_Update(&TrackPID);

                    {
                        float outMax = s_trackOutMax;
                        float target = TrackPID.Out * TRACK_DIFF_SIGN;
                        float delta, d;

                        /* v2.8.15：非零偏差附加 +3 PWM 差速偏置（e=±0.5 时 6→9，e=±1 时 12→15），
                           正中心偏差为0时不加，保持直行差速0 */
                        if (fabsf(TrackPID.Actual) > TRACK_STEER_OFFSET_MIN_ERR)
                        {
                            target += (target >= 0.0f) ? TRACK_STEER_OFFSET : -TRACK_STEER_OFFSET;
                        }

                        if (target >  outMax) { target =  outMax; }
                        if (target < -outMax) { target = -outMax; }

                        /* v2.8.11：差速每 100ms 最多变化 TRACK_DIFF_SLEW，传感器跳变不再猛打 */
                        delta = target - s_trackDiffCmd;
                        if (delta >  TRACK_DIFF_SLEW) { delta =  TRACK_DIFF_SLEW; }
                        if (delta < -TRACK_DIFF_SLEW) { delta = -TRACK_DIFF_SLEW; }
                        s_trackDiffCmd += delta;

                        d = s_trackDiffCmd + (float)s_steerPWM;   /* 叠加手动 turn 微调 */
                        if (d >  outMax) { d =  outMax; }
                        if (d < -outMax) { d = -outMax; }
                        DifPWM = (int16_t)d;
                        /* v2.8.12：前进速度环与手动 go 相同；v2.8.13 仅在转弯偏差大时由下方比例临时放宽速度目标 */
                        /* v2.8.14：记住最后有效的找线方向（与差速指令 target 同号，供丢线时朝该侧原地慢转搜索） */
                        if (fabsf(TrackPID.Actual) >= TRACK_LOST_DIR_ERR)
                        {
                            s_trackLostDir = (target >= 0.0f) ? 1.0f : -1.0f;
                        }
                        else
                        {
                            s_trackLostDir = 0.0f;
                        }
                    }
                }
                else if (mask != 0u)
                {
                    /* 压线但车静止：不扭轮，只保持待命（OLED 仍显示位图/偏差） */
                    PID_Init(&TrackPID);
                    s_trackDiffCmd = 0.0f;
                    DifPWM = s_steerPWM;
                    s_trackLostMs = 0;  s_trackLostSearching = 0;
                    s_trackLostStopDone = 0;
                }
                else
                {
                    /* v2.8.17：丢线保持/原地搜索已移到下方 50ms 分支处理（250ms保持需50ms粒度）；
                       这里不再改写 DifPWM，避免100ms节拍覆盖搜索结果 */
                }

                /* v2.8.13：黑线偏离正下方（|偏差| > TRACK_TURN_ERR_START）时临时放宽速度目标，
                   偏差达到 TRACK_TURN_ERR_END 时目标降为 0（慢速原地转）；回正后再慢慢恢复到 0.5。
                   这里只改目标比例，不改 SpeedPID 参数，也不改直立环；丢线时同样收油等待重找线。 */
                {
                    float desired = 1.0f;
                    if (!moving)
                    {
                        s_trackSpeedScale = 1.0f;      /* 未行驶时直接复位，不影响下一次起步 */
                    }
                    else
                    {
                        if (mask == 0u)
                        {
                            /* 丢线：知道黑线之前在哪一侧就目标降到0原地慢转搜索；
                               原本就是直行丢线（断线小间隙）则保留很低的前进目标慢爬等待重新压线 */
                            desired = (s_trackLostDir != 0.0f) ? 0.0f : TRACK_LOST_STRAIGHT_SCALE;
                        }
                        else
                        {
                            float ae = fabsf(TrackPID.Actual);
                            if (ae <= TRACK_TURN_ERR_START)
                            {
                                desired = 1.0f;
                            }
                            else if (ae >= TRACK_TURN_ERR_END)
                            {
                                desired = 0.0f;
                            }
                            else
                            {
                                desired = 1.0f - (ae - TRACK_TURN_ERR_START) /
                                                 (TRACK_TURN_ERR_END - TRACK_TURN_ERR_START);
                            }
                        }

                        if (desired < s_trackSpeedScale)
                        {
                            s_trackSpeedScale -= TRACK_TURN_SCALE_DOWN;
                            if (s_trackSpeedScale < desired) { s_trackSpeedScale = desired; }
                        }
                        else if (desired > s_trackSpeedScale)
                        {
                            s_trackSpeedScale += TRACK_TURN_SCALE_UP;
                            if (s_trackSpeedScale > desired) { s_trackSpeedScale = desired; }
                        }
                        if (s_trackSpeedScale < 0.0f) { s_trackSpeedScale = 0.0f; }
                        if (s_trackSpeedScale > 1.0f) { s_trackSpeedScale = 1.0f; }
                    }
                }
            }
        }
    }
}
