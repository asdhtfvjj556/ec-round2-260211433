#ifndef __SERVO_H__
#define __SERVO_H__

#include <stdint.h>
#include "app_config.h"

/* 舵机转向枚举（机械安装方向若相反，改 Servo_Init 里的 dir 数组） */
typedef enum {
  SERVO_IDX_BASE = 0,   /* 底座 */
  SERVO_IDX_SHOULDER,   /* 肩 */
  SERVO_IDX_ELBOW,      /* 肘 */
  SERVO_IDX_GRIPPER     /* 夹爪 */
} ServoIndex_t;

/* 一次插补运动描述 */
typedef struct {
  float    target[SERVO_COUNT];  /* 目标角度（度），已夹到软限位内 */
  uint32_t duration_ms;          /* 本次运动总时长 */
} ServoMove_t;

/* 初始化：设置 PWM、回中、建立软限位 */
void Servo_Init(void);

/* 立即设置单个舵机角度（度），会被软限位夹紧。调试用。 */
void Servo_SetAngle(uint8_t idx, float deg);

/* 立即设置所有舵机角度 */
void Servo_SetAll(float deg[SERVO_COUNT]);

/* 读取当前角度（度） */
float Servo_GetAngle(uint8_t idx);

/* 读取目标角度（度）：运动中=本段终点，静止=当前角（供 0x10 状态帧上报 q_tgt） */
float Servo_GetTarget(uint8_t idx);

/* 启动一次多轴插补运动：内部用梯形速度曲线，所有轴同起同停 */
void Servo_StartMove(const float target[SERVO_COUNT], uint32_t duration_ms);

/* 插补节拍：每 INTERP_PERIOD_MS 调用一次，推进运动 */
void Servo_Tick(void);

/* 运动是否进行中 */
uint8_t Servo_IsMoving(void);

/* 回零运动 */
void Servo_GoHome(void);

/* 紧急停止：立刻停在当前角度，取消插补 */
void Servo_Stop(void);

/* ---- T3 越界状态位（设备内部状态字，不是 0x10 帧的 status 字节）----
 * bit0~bit3 = 底座/肩/肘/夹爪：本次 0x20 指令是否发生软限位钳位。
 * 收到新指令时由 Servo_SetAll / Servo_StartMove 先清再置，保证是「本次指令」的新鲜状态。
 * 输出路径（angleToCcr / Servo_Tick）只夹不置，绝不污染本状态字。
 * 协议 status 保持 bit0~5、bit6~7 恒 0（附件一 4.1），本状态字不进 0x10 帧。 */
uint8_t Servo_GetLimitFlags(void);
void    Servo_ClearLimitFlags(void);

#endif /* __SERVO_H__ */
