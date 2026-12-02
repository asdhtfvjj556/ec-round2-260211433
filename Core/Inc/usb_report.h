#ifndef __USB_REPORT_H__
#define __USB_REPORT_H__

#include <stdint.h>
#include "app_config.h"

/* ==========================================================================
 *  通讯协议 V1.0 —— 状态快照 + 下行命令分发
 *  帧结构：[A5][type][len=N][payload(N)][CRC8]，详见 app_config.h §5
 * ========================================================================== */

/* 系统状态快照：由主程序填充，上报模块按 0x10 打包（19 字节）
 * 角度统一用 int16、单位 0.1°（例 90.0° → 900） */
typedef struct {
  int16_t q_act[SERVO_COUNT];    /* 四轴实际角度 */
  int16_t q_tgt[SERVO_COUNT];    /* 四轴目标角度 */
  int16_t pitch;                 /* 末端实测俯仰角，无传感器填 0 */
  uint8_t status;                /* 状态位，见 ST_* 宏 */
} ReportSnapshot_t;

/* 下行命令解析结果（由 USB_Report_Poll 取出，主循环执行） */
typedef enum {
  CMD_NONE = 0,
  CMD_TARGET,      /* 0x20: 目标角度 + duration + profile */
  CMD_MODE,        /* 0x21: 0手动 1自动 2回零 3清除故障 */
  CMD_ESTOP,       /* 0x22: 1 急停 */
  CMD_HEARTBEAT,   /* 0x23: 收到心跳（原样回发由本模块完成，主循环仅记录） */
  CMD_VERSION      /* 0x24: 版本查询（应答由本模块完成） */
} UsbCmdType_t;

typedef struct {
  UsbCmdType_t type;
  /* 0x20 目标角度 */
  float    target[SERVO_COUNT];  /* 度，已过软限位 */
  uint16_t duration_ms;          /* 0=按最大速度 */
  uint8_t  profile;              /* 0阶跃 1梯形 2S曲线 */
  /* 0x21 / 0x22 */
  uint8_t  value;                /* 模式码 / 急停标志 / 心跳序号 */
} UsbCommand_t;

/* 初始化 */
void USB_Report_Init(void);

/* 连接状态（DTR 回调或自动探测） */
void USB_Report_SetConnected(uint8_t connected);
uint8_t USB_Report_IsConnected(void);
void USB_Report_Probe(void);

/* CDC 接收回调：把收到的字节流喂进解析器（在 usbd_cdc_if.c 的 CDC_Receive_FS 里调用） */
void USB_Report_OnRx(uint8_t *buf, uint16_t len);

/* 取出一条已解析的下行命令；返回 1 表示 cmd 有效 */
uint8_t USB_Report_PollCommand(UsbCommand_t *cmd);

/* 上报节拍：每 USB_TX_PERIOD_MS 调用，非阻塞发送 0x10 状态帧 */
void USB_Report_Tick(const ReportSnapshot_t *snap);

/* 命令超时标志（3 秒无 0x20/心跳）：主循环据此置位 status bit5 并保姿态 */
uint8_t USB_Report_IsCmdTimeout(void);

/* 调试统计 */
uint32_t USB_Report_GetTxCount(void);
uint32_t USB_Report_GetRxCount(void);

#endif /* __USB_REPORT_H__ */
