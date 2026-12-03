/* ==========================================================================
 *  舵机驱动 + 梯形速度插补
 * --------------------------------------------------------------------------
 *  要点（答辩可能问）：
 *  1) 角度→脉宽线性映射：500us=0°，2500us=180°，写进 TIM2 的 CCR。
 *  2) 软限位：任何输入先夹到 [min,max]，绝不硬顶扫齿。
 *  3) 梯形插补：用归一化进度 s∈[0,1] 同时驱动四轴，所以"同起同停"；
 *     s 由梯形速度曲线产生（加速→匀速→减速），所以角速度连续、无阶跃。
 * ========================================================================== */
#include "servo.h"
#include "app_config.h"
#include <math.h>

/* T3 越界状态字接口的内部前置声明：调用点在本文件 148/169 行，定义在 221/226 行。
 * 放在这里保证「先声明后使用」，即使所用的 servo.h 是未含声明的旧版也能编译。
 * 与 servo.h 中的同名声明签名一致，重复声明合法。 */
uint8_t Servo_GetLimitFlags(void);
void    Servo_ClearLimitFlags(void);

/* ---------- 内部状态 ---------- */
static const float SRV_MIN_DEG[SERVO_COUNT] = SERVO_LIMIT_MIN_DEG;
static const float SRV_MAX_DEG[SERVO_COUNT] = SERVO_LIMIT_MAX_DEG;
static const float SRV_HOME_DEG[SERVO_COUNT] = SERVO_HOME_DEG;

/* 舵机安装方向：+1 正向，-1 反向。若实机转向相反，把对应项改成 -1。 */
static const int8_t SRV_DIR[SERVO_COUNT] = { 1, 1, 1, 1 };

/* 当前角度（度，逻辑角度，已考虑方向） */
static float s_curDeg[SERVO_COUNT] = { 90.0f, 90.0f, 90.0f, 90.0f };

/* T3「置位状态位」的载体：设备内部状态字，不是 0x10 帧的 status 字节。
 * bit0~bit3 对应底座/肩/肘/夹爪，收到 0x20 时先清再置，
 * 保证是「本次指令」的新鲜状态。断电不保存，不上报（与零位复现无关）。 */
static uint8_t s_limitFlags;

/* 插补运行时 */
typedef struct {
  uint8_t  running;
  uint32_t elapsed_ms;          /* 已经过时间 */
  uint32_t duration_ms;         /* 总时长 */
  float    from[SERVO_COUNT];   /* 起点角度 */
  float    to[SERVO_COUNT];     /* 终点角度 */
} InterpCtx_t;
static InterpCtx_t s_ip;

/* TIM2 通道句柄（CubeMX 里 TIM2 四路 PWM 已启动） */
extern TIM_HandleTypeDef SERVO_TIM_HANDLE;

/* ---------- 工具：夹紧 ---------- */
static float clampf(float v, float lo, float hi)
{
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/* 指令入口专用：软限位钳位 + 置位 T3 状态字（bit0~3 对应四轴）。
 * 只在收到 0x20 / 回零的目标进入时调用；输出路径 angleToCcr/Servo_Tick
 * 一律走纯 clampf，绝不调用本函数，以免每拍污染状态字。 */
static float clampTarget(uint8_t idx, float deg)
{
  float c = clampf(deg, SRV_MIN_DEG[idx], SRV_MAX_DEG[idx]);
  if (c != deg) {
    s_limitFlags |= (uint8_t)(1U << idx);
  }
  return c;
}

/* 角度 → CCR 值。逻辑角度经方向换算后映射到脉宽。 */
static uint32_t angleToCcr(uint8_t idx, float logicDeg)
{
  float deg = clampf(logicDeg, SRV_MIN_DEG[idx], SRV_MAX_DEG[idx]);
  float physical = (SRV_DIR[idx] > 0) ? deg : (SRV_MIN_DEG[idx] + SRV_MAX_DEG[idx] - deg);
  float pulse = SERVO_PULSE_MIN_US +
                (physical / 180.0f) * (SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US);
  if (pulse < SERVO_PULSE_MIN_US) pulse = SERVO_PULSE_MIN_US;
  if (pulse > SERVO_PULSE_MAX_US) pulse = SERVO_PULSE_MAX_US;
  return (uint32_t)pulse;
}

/* 写某通道 CCR */
static void writeChannel(uint8_t idx, uint32_t ccr)
{
  switch (idx) {
    case SERVO_IDX_BASE:      __HAL_TIM_SET_COMPARE(&SERVO_TIM_HANDLE, TIM_CHANNEL_1, ccr); break;
    case SERVO_IDX_SHOULDER:  __HAL_TIM_SET_COMPARE(&SERVO_TIM_HANDLE, TIM_CHANNEL_2, ccr); break;
    case SERVO_IDX_ELBOW:     __HAL_TIM_SET_COMPARE(&SERVO_TIM_HANDLE, TIM_CHANNEL_3, ccr); break;
    case SERVO_IDX_GRIPPER:   __HAL_TIM_SET_COMPARE(&SERVO_TIM_HANDLE, TIM_CHANNEL_4, ccr); break;
    default: break;
  }
}

/* ==========================================================================
 * 梯形速度曲线：给定归一化时间 t∈[0,1]，返回归一化位移 s∈[0,1]
 * --------------------------------------------------------------------------
 *  形状：前 a 段匀加速，中间匀速，后 a 段匀减速。
 *  加速段位移 = 0.5 * v_peak * t_acc；总面积=1 归一化后推出 v_peak。
 *  这里用解析式，保证 s(0)=0, s(1)=1 且 s' 连续。
 * ========================================================================== */
static float trapezoid(float t)
{
  const float a = TRAPEZ_ACCEL_RATIO;   /* 加速段占比 */
  if (t <= 0.0f) return 0.0f;
  if (t >= 1.0f) return 1.0f;

  /* v_peak 使得总面积 = 1：acc 面积 a*v/2，匀速 (1-2a)*v，dec 面积 a*v/2
   * 合计 v*(1-a) = 1  →  v = 1/(1-a) */
  float vpeak = 1.0f / (1.0f - a);

  if (t < a) {
    /* 匀加速：v = vpeak * (t/a)，位移 = 0.5 * vpeak * t^2 / a */
    return 0.5f * vpeak * t * t / a;
  } else if (t < (1.0f - a)) {
    /* 匀速：已走加速段面积 = 0.5*vpeak*a，再匀速走 (t-a) */
    float s_acc = 0.5f * vpeak * a;
    return s_acc + vpeak * (t - a);
  } else {
    /* 匀减速：剩余面积 = 0.5*vpeak*(1-t)^2 / a，从 1 里扣掉 */
    float td = 1.0f - t;                 /* 距结束的时间 */
    float s_dec_remain = 0.5f * vpeak * td * td / a;
    return 1.0f - s_dec_remain;
  }
}

/* ---------- 对外接口 ---------- */

void Servo_Init(void)
{
  /* 启动 TIM2 四路 PWM（若 CubeMX 已自动启动可省略，重复启动无副作用） */
  HAL_TIM_PWM_Start(&SERVO_TIM_HANDLE, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&SERVO_TIM_HANDLE, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&SERVO_TIM_HANDLE, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&SERVO_TIM_HANDLE, TIM_CHANNEL_4);

  s_ip.running = 0;
  s_ip.elapsed_ms = 0;
  s_ip.duration_ms = 0;

  /* 上电回中 */
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    s_curDeg[i] = clampf(SRV_HOME_DEG[i], SRV_MIN_DEG[i], SRV_MAX_DEG[i]);
    writeChannel(i, angleToCcr(i, s_curDeg[i]));
  }
}

void Servo_SetAngle(uint8_t idx, float deg)
{
  if (idx >= SERVO_COUNT) return;
  s_ip.running = 0;                        /* 手动设置打断插补 */
  s_curDeg[idx] = clampTarget(idx, deg);   /* 指令入口：钳位 + 置位状态字 */
  writeChannel(idx, angleToCcr(idx, s_curDeg[idx]));
}

void Servo_SetAll(float deg[SERVO_COUNT])
{
  Servo_ClearLimitFlags();                 /* 0x20 profile=0 新指令：先清本次限位状态 */
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) Servo_SetAngle(i, deg[i]);
}

float Servo_GetAngle(uint8_t idx)
{
  if (idx >= SERVO_COUNT) return 0.0f;
  return s_curDeg[idx];
}

float Servo_GetTarget(uint8_t idx)
{
  if (idx >= SERVO_COUNT) return 0.0f;
  /* 插补进行中上报本段终点；静止时目标即当前角 */
  return s_ip.running ? s_ip.to[idx] : s_curDeg[idx];
}

void Servo_StartMove(const float target[SERVO_COUNT], uint32_t duration_ms)
{
  if (duration_ms < MOVE_TIME_MIN_MS) duration_ms = MOVE_TIME_MIN_MS;

  Servo_ClearLimitFlags();                 /* 0x20 新指令：先清，保证是本次指令的新鲜状态 */
  s_ip.duration_ms = duration_ms;
  s_ip.elapsed_ms = 0;
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    s_ip.from[i] = s_curDeg[i];
    /* 目标先过软限位，杜绝越界；指令入口钳位同时置位 T3 状态字 */
    s_ip.to[i] = clampTarget(i, target[i]);
  }
  s_ip.running = 1;
}

void Servo_Tick(void)
{
  if (!s_ip.running) return;

  s_ip.elapsed_ms += INTERP_PERIOD_MS;
  float t = (float)s_ip.elapsed_ms / (float)s_ip.duration_ms;
  if (t > 1.0f) t = 1.0f;

  /* 关键：同一个 s 作用于所有轴 → 同起同停 */
  float s = trapezoid(t);
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    s_curDeg[i] = s_ip.from[i] + (s_ip.to[i] - s_ip.from[i]) * s;
    writeChannel(i, angleToCcr(i, s_curDeg[i]));
  }

  if (t >= 1.0f) {
    /* 确保终点精确到位，消除累积误差 */
    for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
      s_curDeg[i] = s_ip.to[i];
      writeChannel(i, angleToCcr(i, s_curDeg[i]));
    }
    s_ip.running = 0;
  }
}

uint8_t Servo_IsMoving(void)
{
  return s_ip.running;
}

void Servo_GoHome(void)
{
  Servo_StartMove(SRV_HOME_DEG, MOVE_TIME_DEFAULT_MS);
}

void Servo_Stop(void)
{
  s_ip.running = 0;
  /* 保持当前角度不动（不再推进插补） */
}

uint8_t Servo_GetLimitFlags(void)
{
  return s_limitFlags;
}

void Servo_ClearLimitFlags(void)
{
  s_limitFlags = 0U;
}
