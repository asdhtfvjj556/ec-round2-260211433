#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
机械臂 USB CDC 上位机验证 —— 图形界面版（双击即用，无需命令行）

功能：
  1) 点【① 自测】—— 无需硬件、无需 pyserial，用任务书示例帧验证 CRC 与解析
  2) 点【② 扫描串口】—— 列出电脑上的 COM 口
  3) 选串口后点【③ 开始真机验证】—— 接收状态帧并显示（需接板载 USB + pyserial）

运行：双击本文件即可（需已安装 Python；.pyw 不弹黑色控制台窗口）。
"""
import sys
import time
import struct
import threading
import queue
import contextlib
import io

import tkinter as tk
from tkinter import ttk, scrolledtext

HEAD = 0xA5
MSG_STATUS, MSG_TARGET, MSG_MODE, MSG_ESTOP, MSG_HEARTBEAT, MSG_VERSION = (
    0x10, 0x20, 0x21, 0x22, 0x23, 0x24)
MSG_NAME = {
    MSG_STATUS: "状态帧", MSG_TARGET: "目标角度", MSG_MODE: "模式切换",
    MSG_ESTOP: "急停", MSG_HEARTBEAT: "心跳", MSG_VERSION: "版本",
}
SERVO_NAME = ["底座", "肩", "肘", "爪"]
STbits = [(0x01, "自动"), (0x02, "回零"), (0x04, "故障"),
          (0x08, "运动"), (0x10, "I2C失效"), (0x20, "指令超时"),
          (0x40, "越界钳位")]


def crc8(data):
    crc = 0x00
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


def build_frame(msg_type, payload):
    body = bytes([HEAD, msg_type, len(payload)]) + payload
    return body + bytes([crc8(body)])


def i16(v):
    return struct.pack("<h", int(round(v * 10)))


class FrameParser:
    def __init__(self):
        self.buf = bytearray()
        self.frames_ok = 0
        self.frames_bad = 0

    def feed(self, chunk):
        self.buf.extend(chunk)
        out = []
        while True:
            if HEAD not in self.buf:
                self.buf.clear()
                break
            h = self.buf.index(HEAD)
            if h > 0:
                del self.buf[:h]
            if len(self.buf) < 4:
                break
            n = self.buf[2]
            total = 4 + n
            if len(self.buf) < total:
                break
            frame = bytes(self.buf[:total])
            if crc8(frame[:-1]) == frame[-1]:
                self.frames_ok += 1
                out.append((frame[1], frame[3:3 + n]))
            else:
                self.frames_bad += 1
            del self.buf[:total]
        return out


def parse_payload(msg_type, p):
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


def demo_text():
    """返回自测结果文本（不依赖 print 到控制台）"""
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        print("=== 自测模式（任务书附件一示例帧）===\n")
        examples = {
            "状态上报": "A5 10 13 84 03 78 05 B0 04 2C 01 84 03 78 05 B0 04 2C 01 7B 00 01 A8",
            "目标角度": "A5 20 0B 84 03 78 05 B0 04 2C 01 F4 01 02 AB",
            "模式切换": "A5 21 01 02 82",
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
        auto = build_frame(MSG_MODE, bytes([0x01]))
        print(f"\n  下行·切自动(0x21=1): {auto.hex(' ').upper()}")
        tgt = build_frame(MSG_TARGET, i16(90) + i16(140) + i16(120) + i16(30)
                          + struct.pack("<H", 500) + bytes([2]))
        print(f"  下行·目标角(0x20)     : {tgt.hex(' ').upper()}")
        bad = bytearray(build_frame(MSG_MODE, bytes([0x00])))
        bad[-1] ^= 0xFF
        parser.feed(bytes(bad))
        print(f"  CRC 错误帧检出        : 错误帧累计 {parser.frames_bad}（应增加1）")
        assert parser.frames_ok == 5 and parser.frames_bad == 1, "解析/校验逻辑异常！"
        print("\n✅ 示例帧全部通过 CRC 校验，解析逻辑正确，可以接真机了。")
    return buf.getvalue()


class App:
    def __init__(self, root):
        self.root = root
        root.title("机械臂 USB CDC 上位机验证")
        root.geometry("820x600")
        self.q = queue.Queue()
        self.serial_thread = None
        self.stop_flag = threading.Event()

        frm = ttk.Frame(root, padding=10)
        frm.pack(fill=tk.BOTH, expand=True)

        ttk.Label(frm, text="四自由度机械臂 · 协议 V1.0 验证工具",
                  font=("Microsoft YaHei", 13, "bold")).pack(anchor=tk.W)
        ttk.Label(frm, text="自测不用接硬件；真机验证请插板载 USB 线（虚拟串口）",
                  foreground="#666").pack(anchor=tk.W, pady=(2, 8))

        btns = ttk.Frame(frm)
        btns.pack(fill=tk.X, pady=(0, 8))
        self.btn_demo = ttk.Button(btns, text="① 自测（无需硬件）", command=self.on_demo)
        self.btn_demo.pack(side=tk.LEFT, padx=(0, 6))
        self.btn_scan = ttk.Button(btns, text="② 扫描串口", command=self.on_scan)
        self.btn_scan.pack(side=tk.LEFT, padx=(0, 6))
        ttk.Label(btns, text="串口:").pack(side=tk.LEFT, padx=(6, 2))
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(btns, textvariable=self.port_var, width=14)
        self.port_combo.pack(side=tk.LEFT, padx=(0, 6))
        self.btn_start = ttk.Button(btns, text="③ 开始真机验证", command=self.on_start)
        self.btn_start.pack(side=tk.LEFT, padx=(0, 6))
        self.btn_stop = ttk.Button(btns, text="停止", command=self.on_stop, state=tk.DISABLED)
        self.btn_stop.pack(side=tk.LEFT)

        self.text = scrolledtext.ScrolledText(frm, wrap=tk.WORD, font=("Consolas", 10))
        self.text.pack(fill=tk.BOTH, expand=True)
        self.text.configure(state=tk.DISABLED)

        self._log("欢迎。先点【① 自测】验证脚本本身；通过后点【② 扫描串口】选端口，再点【③ 开始真机验证】。\n")

        root.protocol("WM_DELETE_WINDOW", self.on_close)
        self._poll()

    def _log(self, s):
        self.text.configure(state=tk.NORMAL)
        self.text.insert(tk.END, s)
        self.text.see(tk.END)
        self.text.configure(state=tk.DISABLED)

    def _poll(self):
        try:
            while True:
                msg = self.q.get_nowait()
                self._log(msg)
        except queue.Empty:
            pass
        self.root.after(80, self._poll)

    def on_demo(self):
        try:
            self.q.put(demo_text())
        except Exception as e:
            self.q.put(f"❌ 自测异常：{e}\n")

    def on_scan(self):
        try:
            import serial.tools.list_ports
            ports = list(serial.tools.list_ports.comports())
        except ImportError:
            self.q.put("未安装 pyserial，无法扫描串口。请先运行：pip install pyserial\n")
            return
        if not ports:
            self.q.put("没发现串口。请插上板载 USB 线再扫。\n")
            return
        names = [p.device for p in ports]
        self.port_combo["values"] = names
        if names:
            self.port_var.set(names[0])
        desc = "\n".join(f"  {p.device}  {p.description or ''}" for p in ports)
        self.q.put(f"发现 {len(ports)} 个串口：\n{desc}\n已填入第一个，可下拉更换。\n")

    def on_start(self):
        port = self.port_var.get().strip()
        if not port:
            self.q.put("请先点【② 扫描串口】并选择一个端口。\n")
            return
        try:
            import serial
        except ImportError:
            self.q.put("未安装 pyserial，请先运行：pip install pyserial\n")
            return
        self.stop_flag.clear()
        self.btn_start.configure(state=tk.DISABLED)
        self.btn_stop.configure(state=tk.NORMAL)
        self.serial_thread = threading.Thread(target=self._serial_worker,
                                              args=(port,), daemon=True)
        self.serial_thread.start()

    def _serial_worker(self, port):
        import serial
        try:
            ser = serial.Serial(port, 115200, timeout=0.2)
        except Exception as e:
            self.q.put(f"打开串口 {port} 失败：{e}\n")
            self.root.after(0, self._reset_btns)
            return
        self.q.put(f"=== 真机模式：{port} @ 115200 ===\n开始接收……（点【停止】退出）\n\n")
        parser = FrameParser()
        last = time.time()
        cnt = 0
        try:
            while not self.stop_flag.is_set():
                chunk = ser.read(256)
                if chunk:
                    for typ, p in parser.feed(chunk):
                        self.q.put(parse_payload(typ, p) + "\n")
                        cnt += 1
                now = time.time()
                if now - last >= 1.0:
                    self.q.put(f"--- 帧率 {cnt/(now-last):.1f}Hz | 正确 {parser.frames_ok} | CRC错帧 {parser.frames_bad} ---\n")
                    cnt = 0
                    last = now
        finally:
            ser.close()
            self.q.put("已停止，串口关闭。\n")
            self.root.after(0, self._reset_btns)

    def _reset_btns(self):
        self.btn_start.configure(state=tk.NORMAL)
        self.btn_stop.configure(state=tk.DISABLED)

    def on_stop(self):
        self.stop_flag.set()

    def on_close(self):
        self.stop_flag.set()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    App(root)
    root.mainloop()
