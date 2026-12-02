#ifndef __APP_CONFIG_H__
#define __APP_CONFIG_H__

/* ==========================================================================
 *  CVIR 电控二轮考核 —— 四自由度舵机机械臂
 *  全局配置：引脚、舵机标定、插补参数、IMU、协议、看门狗
 * --------------------------------------------------------------------------
 *  主控：STM32F103C8T6（蓝板），CubeMX + HAL，72MHz
 *  所有可调参数集中在这里，改这一个文件即可，不用翻散落在各模块里的宏。
 * ========================================================================== */

#include "main.h"   /* CubeMX 生成：引脚宏、HAL 句柄声明 */

/* --------------------------------------------------------------------------
 * 1. 引脚分配（在 CubeMX 里按此配置，详见 README）
 * -------------------------------------------------------------------------- */
/* --- 舵机 PWM：TIM2 四通道，PSC=71, ARR=19999 → 1MHz/20ms = 50Hz --- */
#define SERVO_TIM_HANDLE        htim2
/* CH1=底座 PA0, CH2=肩 PA1, CH3=肘 PA2, CH4=夹爪 PA3 */

/* --- MPU6050：I2C1，SCL=PB6, SDA=PB7 --- */
#define IMU_I2C_HANDLE          hi2c1
#define MPU6050_ADDR            (0x68U << 1)   /* AD0 接地=0x68；HAL 需左移一位 */

/* --- 调试串口：USART1，PA9/PA10，115200 --- */
#define DBG_UART_HANDLE         huart1

/* --- 板载 LED（PC13，低电平点亮）与用户按键（PB0）--- */
#define LED_GPIO_PORT           GPIOC
#define LED_PIN                 GPIO_PIN_13
#define LED_ON()                HAL_GPIO_WritePin(LED_GPIO_PORT, LED_PIN, GPIO_PIN_RESET)
#define LED_OFF()               HAL_GPIO_WritePin(LED_GPIO_PORT, LED_PIN, GPIO_PIN_SET)
#define LED_TOGGLE()            HAL_GPIO_TogglePin(LED_GPIO_PORT, LED_PIN)
#define KEY_GPIO_PORT           GPIOB
#define KEY_PIN                 GPIO_PIN_0
#define KEY_PRESSED()           (HAL_GPIO_ReadPin(KEY_GPIO_PORT, KEY_PIN) == GPIO_PIN_RESET)

/* --------------------------------------------------------------------------
 * 2. 舵机标定参数
 * --------------------------------------------------------------------------
 *  SG90 在 50Hz 下：0.5ms=0°，2.5ms=180°。
 *  由于 1MHz 计数（1us/tick），CCR 直接写微秒数：500~2500。
 *  每只舵机实际行程略有差异，标定后把 MIN/MAX_PULSE 调到刚好不堵转。 */
#define SERVO_PWM_PERIOD_US     20000U   /* 20ms = 50Hz */
#define SERVO_PULSE_MIN_US      500U     /* 0°   对应脉宽 */
#define SERVO_PULSE_MAX_US      2500U    /* 180° 对应脉宽 */

#define SERVO_COUNT             4U

/* 每个轴的软限位（度）：角度不会超过这个范围，防止硬顶扫齿 */
#define SERVO_LIMIT_MIN_DEG     { 0.0f,  10.0f, 10.0f, 0.0f }
#define SERVO_LIMIT_MAX_DEG     { 180.0f, 170.0f, 160.0f, 180.0f }
/* 上电回零角度（度） */
#define SERVO_HOME_DEG          { 90.0f, 90.0f, 90.0f, 90.0f }

/* --------------------------------------------------------------------------
 * 3. 插补参数（多轴同起同停 + 速度连续）
 * --------------------------------------------------------------------------
 *  控制周期 5ms（200Hz）。一次移动用梯形速度曲线：
 *  加速段 → 匀速段 → 减速段，归一化进度 s∈[0,1] 同时作用于所有轴，
 *  因此天然"同起同停"，且速度无阶跃。 */
#define INTERP_PERIOD_MS        5U       /* 插补节拍：5ms = 200Hz */
#define MOVE_TIME_MIN_MS        300U     /* 最短移动时间，防止过快甩关节 */
#define MOVE_TIME_DEFAULT_MS    1500U    /* 默认一次移动耗时 */
#define TRAPEZ_ACCEL_RATIO      0.25f    /* 加/减速段各占总时间的比例 */

/* --------------------------------------------------------------------------
 * 4. MPU6050 姿态检测
 * -------------------------------------------------------------------------- */
#define IMU_SAMPLE_MS           10U      /* 采样周期 */
#define IMU_CALIB_SAMPLES       600U     /* 零偏校准采样数：600×10ms=6秒（PDF建议5~10秒，上电请静止） */
#define IMU_COMPLEMENTARY_ALPHA 0.98f    /* 互补滤波：陀螺仪权重 */
#define IMU_FAIL_TIMEOUT_MS     1000U    /* ★ 通信失败超过 1 秒进入安全态（考点）*/
#define IMU_MAX_CONSEC_FAIL     5U       /* 连续失败次数阈值（配合超时双保险）*/

/* --------------------------------------------------------------------------
 * 5. USB CDC 通讯协议（严格照任务书《附件一：通讯协议 V1.0》实现）
 * --------------------------------------------------------------------------
 *  帧结构（小端）：[0xA5][type][len=N][payload(N)][CRC8]
 *    CRC8: 多项式 0x07, 初值 0x00, 不反射, 不异或；覆盖第0字节至第3+N-1字节
 *  消息类型：
 *    0x10 状态上报(设备→上位机, 载荷19B)   0x20 目标角度(下, 11B)
 *    0x21 模式切换(下, 1B)                 0x22 急停(下, 1B)
 *    0x23 心跳(双向, 1B)                   0x24 版本查询(双向, 2B)
 *  状态帧载荷(19B): q1~q4实际(int16×4) + q1~q4目标(int16×4) + pitch(int16)
 *                  + status(uint8)；角度单位 0.1°（900=90.0°）
 *  status 位: bit0手动/自动 bit1回零 bit2故障 bit3运动 bit4 I2C失效 bit5指令超时
 *  上报 20~50Hz；CDC 忙时丢弃本帧，绝不阻塞控制节拍。 */
#define USB_FRAME_HEAD          0xA5U
#define USB_MSG_STATUS          0x10U
#define USB_MSG_TARGET          0x20U
#define USB_MSG_MODE            0x21U
#define USB_MSG_ESTOP           0x22U
#define USB_MSG_HEARTBEAT       0x23U
#define USB_MSG_VERSION         0x24U
#define USB_TX_PERIOD_MS        50U     /* 20Hz，落在任务书 20~50Hz 区间 */
#define USB_FRAME_MAX_LEN       64U
#define USB_CMD_TIMEOUT_MS      3000U   /* 3 秒无 0x20/心跳 → 置位 bit5 并保姿态 */
#define USB_VERSION_MAJOR       0x01U
#define USB_VERSION_MINOR       0x00U

/* status 位定义（任务书 4.1 节） */
#define ST_AUTO                 0x01U   /* bit0: 0=手动 1=自动 */
#define ST_HOMING               0x02U   /* bit1: 正在回零 */
#define ST_FAULT                0x04U   /* bit2: 故障态 */
#define ST_MOVING               0x08U   /* bit3: 正在运动 */
#define ST_I2C_FAIL             0x10U   /* bit4: I2C 传感器失效 */
#define ST_CMD_TIMEOUT          0x20U   /* bit5: 指令超时 */

/* --------------------------------------------------------------------------
 * 6. 系统状态机
 * -------------------------------------------------------------------------- */
typedef enum {
  SYS_BOOT = 0,      /* 上电自检 */
  SYS_MANUAL,        /* 手动：按键控制 */
  SYS_AUTO,          /* 自动：循环演示动作 */
  SYS_HOMING,        /* 回零 */
  SYS_FAULT          /* 故障安全态：停动作 + 上报 */
} SysState_t;

/* 故障码 */
#define FAULT_NONE              0x00U
#define FAULT_IMU_TIMEOUT       0x01U   /* MPU6050 通信超时 */
#define FAULT_SERVO_OOR         0x02U   /* 舵机指令越界（已软限位拦截）*/
#define FAULT_ESTOP             0x03U   /* 收到 0x22 急停 */

/* --------------------------------------------------------------------------
 * 7. 调试开关
 * -------------------------------------------------------------------------- */
#define DBG_PRINT_ENABLE        1       /* 1=USART1 打印调试信息 */

#endif /* __APP_CONFIG_H__ */
