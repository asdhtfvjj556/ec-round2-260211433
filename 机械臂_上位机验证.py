#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
机械臂 USB CDC 上位机验证脚本 —— 严格实现任务书《附件一：通讯协议 V1.0》

帧结构：[0xA5][type][len=N][payload(N)][CRC8]
CRC8: 多项式 0x07, 初值 0x00, 不反射, 不异或, 覆盖第0字节至第3+N-1字节

消息类型:
  0x10 状态上报(设备→上位机, 载荷19B)   0x20 目标角度(下, 11B)
  0x21 模式切换(下, 1B)                 0x22 急停(下, 1B)
  0x23 心跳(双向, 1B)                   0x24 版本查询(双向, 2B)

状态帧载荷(19B): q1~q4实际(int16×4) + q1~q4目标(int16×4) + pitch(int16) + status(uint8)
  角度单位 0.1°（900=90.0°），小端；status 位定义见下。

用法：
  1) 装依赖：pip install pyserial
  2) 真机模式：python 机械臂_上位机验证.py            （自动找串口）
     指定端口：python 机械臂_上位机验证.py COM5
  3) 自测模式：python 机械臂_上位机验证.py --demo      （无需硬件，用任务书示例帧验证解析）
"""
import sys
import time
import struct
import argparse

HEAD = 0xA5
MSG_STATUS, MSG_TARGET, MSG_MODE, MSG_ESTOP, MSG_HEARTBEAT, MSG_VERSION = (
    0x10, 0x20, 0x21, 0x22, 0x23, 0x24)
MSG_NAME = {
    MSG_STATUS: "状态帧", MSG_TARGET: "目标角度", MSG_MODE: "模式切换",
    MSG_ESTOP: "急停", MSG_HEARTBEAT: "心跳", MSG_VERSION: "版本",
}
SERVO_NAME = ["底座", "肩", "肘", "爪"]

# status 位定义（任务书 4.1）
STbits = [
    (0x01, "自动"), (0x02, "回零"), (0x04, "故障"),
    (0x08, "运动"), (0x10, "I2C失效"), (0x20, "指令超时"),
    (0x40, "越界钳位"),
]


def crc8(data: bytes) -> int:
    """CRC8: poly=0x07, init=0x00, 不反射, 不异或"""
    crc = 0x00
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


def build_frame(msg_type: int, payload: bytes) -> bytes:
    """构造一帧：A5 type len payload crc8"""
    body = bytes([HEAD, msg_type, len(payload)]) + payload
    return body + bytes([crc8(body)])


def i16(v: int) -> bytes:
    """角度(度) → int16 0.1° 小端"""
    return struct.pack("<h", int(round(v * 10)))


class FrameParser:
    """流式帧解析：按 A5 同步，按 len 切包，校验 CRC8"""

    def __init__(self):
        self.buf = bytearray()
        self.frames_ok = 0
        self.frames_bad = 0

    def feed(self, chunk: bytes):
        self.buf.extend(chunk)
        out = []
        while True:
            # 找帧头 A5
            if HEAD not in self.buf:
                self.buf.clear()
                break
            h = self.buf.index(HEAD)
            if h > 0:
                del self.buf[:h]           # 丢弃头前噪声
            if len(self.buf) < 4:
                break                      # 头+type+len+crc 至少4字节
            n = self.buf[2]
            total = 4 + n
            if len(self.buf) < total:
                break                      # 帧未到齐
            frame = bytes(self.buf[:total])
            if crc8(frame[:-1]) == frame[-1]:
                self.frames_ok += 1
                out.append((frame[1], frame[3:3 + n]))
            else:
                self.frames_bad += 1
            del self.buf[:total]           # 无论对错都消费这一帧
        return out


def parse_payload(msg_type: int, p: bytes) -> str:
    if msg_type == MSG_STATUS:
        if len(p) < 19:
            return f"[状态帧] 长度异常 len={len(p)}（应为19）"
        vals = struct.unpack_from("<9h", p, 0)
        act, tgt, pitch = vals[:4], vals[4:8], vals[8]
        status = p[18]
        sttxt = "|".join(name for bit, name in STbits if status & bit) or "手动"
        act_s = " ".join(f"{SERVO_NAME[i]}={act[i]/10:6.1f}°" for i in range(4))
        tgt_s = " ".join(f"{tgt[i]/10:6.1f}" for i in range(4))
        return (f"[状态帧] 实际 {act_s} pitch={pitch/10:5.1f}° "
                f"目标[{tgt_s}] status=0x{status:02X}({sttxt})")
    elif msg_type == MSG_HEARTBEAT and len(p) >= 1:
        return f"[心跳] seq={p[0]}"
    elif msg_type == MSG_VERSION and len(p) >= 2:
        return f"[版本] v{p[0]}.{p[1]}"
    return f"[{MSG_NAME.get(msg_type, '未知')}] len={len(p)} raw={p.hex(' ')}"


def run_demo():
    """无硬件自测：用任务书第8节示例帧验证 CRC 与解析，演示下行命令构造。"""
    print("=== 自测模式（任务书附件一示例帧）===\n")

    # 任务书原文给出的 5 个示例帧（CRC 应全部正确）
    examples = {
        "状态上报": "A5 10 13 84 03 78 05 B0 04 2C 01 84 03 78 05 B0 04 2C 01 7B 00 01 A8",
        "目标角度": "A5 20 0B 84 03 78 05 B0 04 2C 01 F4 01 02 AB",
        "模式切换": "A5 21 01 02 82",   # 注：载荷02=回零，任务书注释写"自动"是笔误
        "急停":     "A5 22 01 01 36",
        "版本查询": "A5 24 02 01 00 4B",
    }
    parser = FrameParser()
    stream = b""
    for name, s in examples.items():
        b = bytes(int(x, 16) for x in s.split())
        calc = crc8(b[:-1])
        ok = "✅" if calc == b[-1] else "❌"
        print(f"  {name:6s} CRC 字节={b[-1]:02X} 计算={calc:02X} {ok}")
        stream += b

    print("\n--- 解析示例帧 ---")
    for typ, payload in parser.feed(stream):
        print("  " + parse_payload(typ, payload))

    print(f"\n  结果：正确帧 {parser.frames_ok}，错误帧 {parser.frames_bad}")

    # 演示：构造下行"模式切换到自动"（按 4.3：1=自动，纠正文档笔误）
    auto = build_frame(MSG_MODE, bytes([0x01]))
    print(f"\n  下行·切自动(0x21=1): {auto.hex(' ').upper()}   ← 任务书示例给的 02 其实是回零")

    # 演示：构造目标角 90/140/120/30，500ms，S曲线
    tgt = build_frame(MSG_TARGET, i16(90) + i16(140) + i16(120) + i16(30)
                      + struct.pack("<H", 500) + bytes([2]))
    print(f"  下行·目标角(0x20)     : {tgt.hex(' ').upper()}")

    # 故意注入一个 CRC 错误帧，验证能否检出
    bad = bytearray(build_frame(MSG_MODE, bytes([0x00])))
    bad[-1] ^= 0xFF
    badres = parser.feed(bytes(bad))
    print(f"  CRC 错误帧检出        : 错误帧累计 {parser.frames_bad}（应增加1）")

    assert parser.frames_ok == 5 and parser.frames_bad == 1, "解析/校验逻辑异常！"
    print("\n✅ 示例帧全部通过 CRC 校验，解析逻辑正确，可以接真机了。")


def find_port():
    try:
        import serial.tools.list_ports
        ports = list(serial.tools.list_ports.comports())
        for p in ports:
            desc = (p.description or "") + " " + (p.hwid or "")
            if any(k in desc.upper() for k in ("STM32", "CDC", "USB SERIAL", "ST-LINK")):
                return p.device
        for p in ports:
            if "ACM" in p.device:
                return p.device
        if len(ports) == 1:
            return ports[0].device
        print("发现端口：" + ", ".join(p.device for p in ports))
    except ImportError:
        print("未安装 pyserial，请先运行：pip install pyserial")
    return None


def run_serial(port: str, baud: int):
    import serial
    print(f"=== 真机模式：打开 {port} @ {baud} ===")
    try:
        ser = serial.Serial(port, baud, timeout=0.2)
    except Exception as e:
        print(f"打开串口失败：{e}")
        return
    parser = FrameParser()
    last_stat = time.time()
    cnt = 0
    print("开始接收……（Ctrl+C 退出）\n")
    try:
        while True:
            chunk = ser.read(256)
            if chunk:
                for typ, p in parser.feed(chunk):
                    print(parse_payload(typ, p))
                    cnt += 1
            if time.time() - last_stat >= 1.0:
                fps = cnt / (time.time() - last_stat)
                print(f"--- 帧率 {fps:.1f}Hz | 正确 {parser.frames_ok} | CRC错帧 {parser.frames_bad} ---")
                cnt = 0
                last_stat = time.time()
    except KeyboardInterrupt:
        print("\n退出。")
    finally:
        ser.close()


def main():
    ap = argparse.ArgumentParser(description="机械臂 USB CDC 上位机验证（协议V1.0）")
    ap.add_argument("port", nargs="?", help="串口号，如 COM5 或 /dev/ttyACM0（不填则自动找）")
    ap.add_argument("-b", "--baud", type=int, default=115200, help="波特率（CDC 通常忽略）")
    ap.add_argument("--demo", action="store_true", help="无硬件自测模式")
    args = ap.parse_args()

    if args.demo:
        run_demo()
        return

    port = args.port or find_port()
    if not port:
        print("找不到串口。请插上 USB，或用 --demo 先自测。")
        sys.exit(1)
    run_serial(port, args.baud)


if __name__ == "__main__":
    main()
