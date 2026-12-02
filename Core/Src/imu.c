/* ==========================================================================
 *  MPU6050 姿态检测（硬件 I2C）+ 故障安全
 * --------------------------------------------------------------------------
 *  考点（PDF §5 / 故障安全）：
 *  1) 先读 WHO_AM_I(0x75)==0x68 确认传感器在线
 *  2) 一次读 14 字节（Accel6 + Temp2 + Gyro6）
 *  3) 静止 5~10 秒取零偏，别用单次采样
 *  4) 互补滤波融合加速度与陀螺仪，得到稳定俯仰角
 *  5) ★ 通信失败：超时 1 秒 / 连续失败 5 次 → IMU_IsHealthy()=0，
 *     主程序据此进安全态（停舵机 + 上报故障帧）
 * ========================================================================== */
#include "imu.h"
#include "app_config.h"
#include <math.h>

/* MPU6050 寄存器 */
#define MPU_REG_SMPLRT_DIV   0x19U
#define MPU_REG_GYRO_CFG     0x1BU
#define MPU_REG_ACCEL_CFG    0x1CU
#define MPU_REG_PWR_MGMT_1   0x6BU
#define MPU_REG_WHO_AM_I     0x75U
#define MPU_REG_ACCEL_XOUT_H 0x3BU
#define MPU_REG_FIFO_EN      0x23U
#define MPU_REG_INT_ENABLE   0x38U

/* 量程：加速度 ±2g → 16384 LSB/g；陀螺 ±250°/s → 131 LSB/(°/s) */
#define ACCEL_SCALE          (1.0f / 16384.0f)
#define GYRO_SCALE           (1.0f / 131.0f)

/* 外部句柄 */
extern I2C_HandleTypeDef IMU_I2C_HANDLE;

/* ---------- 内部状态 ---------- */
static float s_pitch = 0.0f;        /* 融合后的俯仰角（度）*/
static float s_gyroBiasY = 0.0f;    /* Y 轴陀螺零偏 */
static float s_accBiasX = 0.0f, s_accBiasZ = 0.0f;
static uint8_t s_failCount = 0;
static uint32_t s_lastOkTick = 0;
static uint8_t s_healthy = 0;

/* ---------- 底层寄存器读写 ---------- */
static uint8_t mpuReadByte(uint8_t reg)
{
  uint8_t v = 0;
  HAL_I2C_Mem_Read(&IMU_I2C_HANDLE, MPU6050_ADDR, reg,
                   I2C_MEMADD_SIZE_8BIT, &v, 1, 100);
  return v;
}

static void mpuWriteByte(uint8_t reg, uint8_t val)
{
  HAL_I2C_Mem_Write(&IMU_I2C_HANDLE, MPU6050_ADDR, reg,
                    I2C_MEMADD_SIZE_8BIT, &val, 1, 100);
}

/* 一次读 14 字节：AX/AY/AZ/TEMP/GX/GY/GZ */
static uint8_t mpuReadBurst(int16_t raw[7])
{
  uint8_t buf[14];
  if (HAL_I2C_Mem_Read(&IMU_I2C_HANDLE, MPU6050_ADDR, MPU_REG_ACCEL_XOUT_H,
                       I2C_MEMADD_SIZE_8BIT, buf, 14, 100) != HAL_OK) {
    return 0;   /* 失败 */
  }
  for (int i = 0; i < 7; ++i) {
    raw[i] = (int16_t)(((uint16_t)buf[2*i] << 8) | buf[2*i + 1]);
  }
  return 1;     /* 成功 */
}

/* ========================================================================== */

uint8_t IMU_Init(void)
{
  s_healthy = 0;
  s_failCount = 0;
  s_pitch = 0.0f;

  /* 1) WHO_AM_I 校验 */
  uint8_t who = mpuReadByte(MPU_REG_WHO_AM_I);
  if (who != 0x68U) return IMU_ERR_WHOAMI;

  /* 2) 唤醒 + 配置 */
  mpuWriteByte(MPU_REG_PWR_MGMT_1, 0x00U);      /* 退出睡眠，内部时钟 */
  HAL_Delay(30);
  mpuWriteByte(MPU_REG_SMPLRT_DIV, 0x09U);      /* 采样率 1kHz/(1+9)=100Hz */
  mpuWriteByte(MPU_REG_GYRO_CFG, 0x00U);        /* ±250°/s */
  mpuWriteByte(MPU_REG_ACCEL_CFG, 0x00U);       /* ±2g */
  mpuWriteByte(MPU_REG_FIFO_EN, 0x00U);
  mpuWriteByte(MPU_REG_INT_ENABLE, 0x00U);
  HAL_Delay(30);

  /* 3) 静止校准 */
  IMU_Calibrate();

  s_lastOkTick = HAL_GetTick();
  s_healthy = 1;
  s_failCount = 0;
  return IMU_OK;
}

void IMU_Calibrate(void)
{
  int16_t raw[7];
  float sx = 0.0f, sz = 0.0f, gy = 0.0f;
  uint16_t n = 0;

  /* 静止约 6 秒取均值（PDF 建议 5~10 秒）*/
  for (uint16_t i = 0; i < IMU_CALIB_SAMPLES; ++i) {
    if (mpuReadBurst(raw)) {
      sx += (float)raw[0] * ACCEL_SCALE;
      sz += (float)raw[2] * ACCEL_SCALE;
      gy += (float)raw[5] * GYRO_SCALE;   /* raw[5]=GY（绕Y轴角速度）；raw[4]=GX 是横滚，勿用 */
      ++n;
    }
    HAL_Delay(10);
  }
  if (n > 0) {
    s_accBiasX = sx / n;
    s_accBiasZ = sz / n;
    s_gyroBiasY = gy / n;
    /* 以校准时的静止姿态为俯仰角零点 */
    s_pitch = 0.0f;
  }
}

void IMU_Tick(void)
{
  int16_t raw[7];

  if (!mpuReadBurst(raw)) {
    /* 读失败：累计计数 + 超时判断 */
    if (s_failCount < 255U) ++s_failCount;
    if (s_failCount >= IMU_MAX_CONSEC_FAIL ||
        (uint32_t)(HAL_GetTick() - s_lastOkTick) >= IMU_FAIL_TIMEOUT_MS) {
      s_healthy = 0;                 /* 触发安全态，主程序会处理 */
    }
    return;
  }

  /* 读成功：清零失败计数，刷新健康时间戳 */
  s_failCount = 0;
  s_lastOkTick = HAL_GetTick();
  s_healthy = 1;

  /* 物理量（减去零偏） */
  float ax = (float)raw[0] * ACCEL_SCALE - s_accBiasX;
  float az = (float)raw[2] * ACCEL_SCALE - s_accBiasZ;
  float gy = (float)raw[5] * GYRO_SCALE - s_gyroBiasY;   /* °/s，绕 Y 轴；raw[5]=GY，raw[4]=GX 是横滚 */

  /* 加速度计算出的俯仰角（绕 Y 轴）*/
  float pitchAcc = atan2f(-ax, az) * 57.2958f;

  /* 互补滤波：陀螺仪积分快但会漂移，加速度慢但无漂移 */
  float dt = (float)IMU_SAMPLE_MS / 1000.0f;
  s_pitch = IMU_COMPLEMENTARY_ALPHA * (s_pitch + gy * dt)
          + (1.0f - IMU_COMPLEMENTARY_ALPHA) * pitchAcc;
}

float IMU_GetPitch(void) { return s_pitch; }
uint8_t IMU_IsHealthy(void) { return s_healthy; }
uint8_t IMU_GetFailCount(void) { return s_failCount; }
