#ifndef __IMU_H__
#define __IMU_H__

#include <stdint.h>

/* IMU 初始化结果 */
#define IMU_OK          0U
#define IMU_ERR_WHOAMI  1U   /* WHO_AM_I 不匹配 */
#define IMU_ERR_I2C     2U   /* I2C 通信失败 */

/* 初始化：校验 WHO_AM_I → 配置量程 → 静止校准零偏 */
uint8_t IMU_Init(void);

/* 采样节拍：每 IMU_SAMPLE_MS 调用，读取并融合出俯仰角 */
void IMU_Tick(void);

/* 获取俯仰角（度，互补滤波后） */
float IMU_GetPitch(void);

/* 通信是否健康（连续失败未超时） */
uint8_t IMU_IsHealthy(void);

/* 连续失败次数（调试/上报用） */
uint8_t IMU_GetFailCount(void);

/* 执行一次零偏校准（调用时保持静止） */
void IMU_Calibrate(void);

#endif /* __IMU_H__ */
