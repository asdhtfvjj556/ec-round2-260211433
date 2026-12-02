/* ==========================================================================
 *  USB CDC 通讯协议 V1.0（严格实现任务书《附件一》）
 * --------------------------------------------------------------------------
 *  帧结构：[A5][type][len=N][payload(N)][CRC8]
 *  CRC8: 多项式 0x07, 初值 0x00, 不反射, 输出不异或
 *        覆盖第 0 字节至第 3+N-1 字节（帧头+type+len+payload）
 *  上行 0x10 状态帧 19B；下行 0x20/0x21/0x22/0x23/0x24
 *  设计要点：
 *   1) 非阻塞：CDC_Transmit_FS 忙就丢帧，绝不死等阻塞控制节拍
 *   2) 连接：自动探测 dev_state（默认）；DTR 回调介入后优先用 DTR
 *   3) 下行命令先入环形队列，主循环 Poll 取出执行，解析与动作解耦
 *   4) 3 秒无 0x20/心跳 → IsCmdTimeout()=1，主循环置位 status bit5 并保姿态
 *   5) CRC 错误帧：丢弃、不回复、不计入超时（任务书 §6）
 * ========================================================================== */
#include "usb_report.h"
#include "app_config.h"

#include "usbd_cdc_if.h"
#include "usb_device.h"

#ifndef USBD_STATE_CONFIGURED
#define USBD_STATE_CONFIGURED  4U
#endif

/* ---------- 内部状态 ---------- */
static uint8_t  s_connected  = 0;
static uint8_t  s_dtrActive  = 0;
static uint32_t s_lastTx     = 0;
static uint32_t s_txCount    = 0;
static uint32_t s_rxCount    = 0;

/* 命令超时：最近一次收到 0x20 或 0x23 的时刻 */
static uint32_t s_lastCmd    = 0;

/* 下行命令环形队列（容量 8，满则丢弃最旧） */
#define CMD_QUEUE_LEN  8U
static UsbCommand_t s_cmdQ[CMD_QUEUE_LEN];
static uint8_t      s_cmdHead = 0;
static uint8_t      s_cmdTail = 0;

/* CDC 接收字节流缓冲（不定长帧，按帧头同步 + len 切包） */
static uint8_t  s_rxBuf[USB_FRAME_MAX_LEN];
static uint16_t s_rxLen = 0;

/* ---------- CRC8 (poly 0x07, init 0x00, no reflect, no xorout) ---------- */
static uint8_t crc8(const uint8_t *buf, uint16_t len)
{
  uint8_t crc = 0x00U;
  while (len--) {
    crc ^= *buf++;
    for (uint8_t i = 0; i < 8U; ++i) {
      crc = (crc & 0x80U) ? (uint8_t)((uint8_t)(crc << 1) ^ 0x07U)
                          : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

/* ---------- 小端写入 int16 ---------- */
static void putI16(uint8_t *p, int16_t v)
{
  p[0] = (uint8_t)(v & 0xFFU);
  p[1] = (uint8_t)(((uint16_t)v >> 8) & 0xFFU);
}

/* ---------- 小端读取 int16 / uint16 ---------- */
static int16_t getI16(const uint8_t *p)
{
  return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}
static uint16_t getU16(const uint8_t *p)
{
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/* ---------- 打包并发送一帧 ---------- */
static void sendFrame(uint8_t type, const uint8_t *payload, uint8_t len)
{
  uint8_t frame[USB_FRAME_MAX_LEN];
  uint16_t idx = 0;

  frame[idx++] = USB_FRAME_HEAD;
  frame[idx++] = type;
  frame[idx++] = len;
  for (uint8_t i = 0; i < len; ++i) frame[idx++] = payload[i];
  frame[idx] = crc8(frame, idx);            /* 覆盖帧头+type+len+payload */
  idx++;

  /* 非阻塞发送：忙就丢弃（不等、不重试），保护控制节拍 */
  if (CDC_Transmit_FS(frame, (uint16_t)idx) == USBD_OK) ++s_txCount;
}

/* ---------- 命令入队 ---------- */
static void queueCmd(const UsbCommand_t *cmd)
{
  uint8_t next = (uint8_t)((s_cmdTail + 1U) % CMD_QUEUE_LEN);
  if (next == s_cmdHead) s_cmdHead = (uint8_t)((s_cmdHead + 1U) % CMD_QUEUE_LEN); /* 满→丢最旧 */
  s_cmdQ[s_cmdTail] = *cmd;
  s_cmdTail = next;
}

/* ---------- 上报一条 0x10 状态帧（载荷 19B） ---------- */
static void sendStatus(const ReportSnapshot_t *snap)
{
  uint8_t p[19];
  uint8_t i;
  for (i = 0; i < SERVO_COUNT; ++i) {
    putI16(&p[0 + 2U * i], snap->q_act[i]);   /* 偏移 0,2,4,6: 实际角 */
    putI16(&p[8 + 2U * i], snap->q_tgt[i]);   /* 偏移 8,10,12,14: 目标角 */
  }
  putI16(&p[16], snap->pitch);                 /* 偏移 16: pitch */
  p[18] = snap->status;                        /* 偏移 18: status */
  sendFrame(USB_MSG_STATUS, p, 19U);
}

/* ---------- 处理一条完整帧（已通过 CRC 校验） ---------- */
static void processFrame(const uint8_t *frame, uint16_t len)
{
  uint8_t type = frame[1];
  uint8_t n    = frame[2];
  const uint8_t *p = &frame[3];
  UsbCommand_t cmd;

  if (n != (uint8_t)(len - 4U)) return;   /* len 与载荷长度不符，丢弃 */

  switch (type) {
    case USB_MSG_TARGET: {                 /* 0x20 目标角度，载荷 11B */
      if (n != 11U) return;
      cmd.type = CMD_TARGET;
      for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
        cmd.target[i] = (float)getI16(&p[2U * i]) / 10.0f;
      }
      cmd.duration_ms = getU16(&p[8]);
      cmd.profile     = p[10];
      queueCmd(&cmd);
      s_lastCmd = HAL_GetTick();             /* 收到 0x20 → 刷新超时计时 */
      break;
    }
    case USB_MSG_MODE:                      /* 0x21 模式切换，载荷 1B */
      if (n != 1U) return;
      cmd.type = CMD_MODE; cmd.value = p[0];
      queueCmd(&cmd);
      break;
    case USB_MSG_ESTOP:                     /* 0x22 急停，载荷 1B */
      if (n != 1U) return;
      cmd.type = CMD_ESTOP; cmd.value = p[0];
      queueCmd(&cmd);
      break;
    case USB_MSG_HEARTBEAT: {               /* 0x23 心跳，载荷 1B，原样回发 */
      if (n != 1U) return;
      uint8_t echo = p[0];
      sendFrame(USB_MSG_HEARTBEAT, &echo, 1U);
      s_lastCmd = HAL_GetTick();             /* 收到心跳 → 刷新超时计时 */
      break;
    }
    case USB_MSG_VERSION: {                 /* 0x24 版本查询，载荷 2B，应答 0x01 0x00 */
      if (n != 2U) return;
      uint8_t ver[2] = { USB_VERSION_MAJOR, USB_VERSION_MINOR };
      sendFrame(USB_MSG_VERSION, ver, 2U);
      break;
    }
    default: break;                          /* 未知类型：忽略 */
  }
}

/* ---------- CDC 接收字节流：按帧头同步，按 len 切包 ---------- */
void USB_Report_OnRx(uint8_t *buf, uint16_t len)
{
  for (uint16_t i = 0; i < len; ++i) {
    uint8_t b = buf[i];

    if (s_rxLen == 0U) {
      if (b != USB_FRAME_HEAD) continue;      /* 丢弃噪声，等帧头 A5 */
    }

    if (s_rxLen < USB_FRAME_MAX_LEN) s_rxBuf[s_rxLen++] = b;
    else { s_rxLen = 0; continue; }           /* 溢出保护，重新同步 */

    if (s_rxLen < 4U) continue;               /* 至少要有 头+type+len+crc */

    uint8_t n = s_rxBuf[2];
    uint16_t total = (uint16_t)(4U + n);      /* 头1+type1+len1+载荷n+crc1 */
    if (total > USB_FRAME_MAX_LEN) { s_rxLen = 0; continue; }
    if (s_rxLen < total) continue;            /* 帧还没到齐 */

    /* 校验 CRC：覆盖前 total-1 字节，最后一字节是 CRC */
    uint8_t crcCalc = crc8(s_rxBuf, (uint16_t)(total - 1U));
    uint8_t crcRecv = s_rxBuf[total - 1U];
    if (crcCalc == crcRecv) {
      ++s_rxCount;
      processFrame(s_rxBuf, total);           /* CRC 正确才处理 */
    }
    /* CRC 错误：丢弃、不回复、不计入超时（任务书 §6） */
    s_rxLen = 0;                              /* 无论对错都重新同步下一帧 */
  }
}

/* ========================================================================== */

void USB_Report_Init(void)
{
  s_connected = 0;
  s_dtrActive = 0;
  s_lastTx = 0;
  s_txCount = 0;
  s_rxCount = 0;
  s_lastCmd = HAL_GetTick();
  s_cmdHead = 0;
  s_cmdTail = 0;
  s_rxLen = 0;
}

void USB_Report_SetConnected(uint8_t connected)
{
  s_dtrActive = 1U;
  s_connected = connected ? 1U : 0U;
}

uint8_t USB_Report_IsConnected(void) { return s_connected; }

uint8_t USB_Report_PollCommand(UsbCommand_t *cmd)
{
  if (s_cmdHead == s_cmdTail) return 0U;      /* 空 */
  *cmd = s_cmdQ[s_cmdHead];
  s_cmdHead = (uint8_t)((s_cmdHead + 1U) % CMD_QUEUE_LEN);
  return 1U;
}

void USB_Report_Tick(const ReportSnapshot_t *snap)
{
  uint32_t now = HAL_GetTick();

  /* 未连接：不发送，直接返回（不阻塞） */
  if (!s_connected) return;
  if ((uint32_t)(now - s_lastTx) < USB_TX_PERIOD_MS) return;

  s_lastTx = now;
  sendStatus(snap);                            /* 统一发 0x10 状态帧；故障体现在 status bit2 */
}

uint8_t USB_Report_IsCmdTimeout(void)
{
  return (uint8_t)(((uint32_t)(HAL_GetTick() - s_lastCmd) >= USB_CMD_TIMEOUT_MS) ? 1U : 0U);
}

uint32_t USB_Report_GetTxCount(void) { return s_txCount; }
uint32_t USB_Report_GetRxCount(void) { return s_rxCount; }

/* --------------------------------------------------------------------------
 *  USB_Report_Probe —— 零改动自动探测（main 循环周期调用）
 *  DTR 已接管时以其为准；否则读 dev_state 判断枚举状态。
 * -------------------------------------------------------------------------- */
void USB_Report_Probe(void)
{
  if (s_dtrActive) return;

  extern USBD_HandleTypeDef hUsbDeviceFS;
  s_connected = (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED) ? 1U : 0U;
}
