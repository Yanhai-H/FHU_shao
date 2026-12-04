#!/usr/bin/python3
"""不依赖 pty：直接替换 SerialPort，验证 serial_probe 的解析与判定逻辑。"""
import os, struct, sys

HERE = "/home/feihu/sp_vision_25/New_Start/03_cpp_real"
sys.path.insert(0, HERE)
import serial_probe as SP
from gimbal_tap import crc16


def frame(yaw, mode=1, bc=42):
    b = bytearray(b"SP"); b.append(mode)
    b += struct.pack("<4f", 1.0, 0.0, 0.0, 0.0)
    b += struct.pack("<5f", yaw, 0.5, -0.12, 0.0, 15.5)
    b += struct.pack("<H", bc)
    b += struct.pack("<H", crc16(bytes(b)))
    return bytes(b)


class FakePort:
    """按预设的字节流返回，每 2ms 吐一块。"""
    def __init__(self, path, baud, payload=b""):
        self.payload = payload
        self.i = 0
        self.closed = False

    def read_available(self, n=4096):
        if self.i >= len(self.payload):
            return b""
        chunk = self.payload[self.i:self.i + 512]
        self.i += len(chunk)
        return chunk

    def close(self):
        self.closed = True


def with_fake(payload, seconds=0.15):
    real = SP.GL.SerialPort
    SP.GL.SerialPort = lambda p, b: FakePort(p, b, payload)
    try:
        return SP.sample("/dev/fake", 115200, seconds)
    finally:
        SP.GL.SerialPort = real


cases = []

# 1) 正常：连续 20 帧
r = with_fake(frame(0.5) * 20)
cases.append(("正常 20 帧", r, 0))
print(f"  正常: bytes={r['bytes']} frames={r['frames']} hz={r['hz']} "
      f"yaw_deg={r.get('quat_yaw_deg')}")

# 2) 零字节
r = with_fake(b"")
cases.append(("零字节", r, 2))

# 3) 纯垃圾
r = with_fake(b"\x11\x22\x33\x44" * 100)
cases.append(("垃圾字节", r, 3))

# 4) 帧前有噪声 + 帧间有杂字节（考验滑窗重同步）
noisy = b"\x00\x99garbage" + frame(1.0) + b"\xff\xff" + frame(2.0) + b"\x01"
r = with_fake(noisy)
cases.append(("噪声中夹 2 帧", r, 0))
print(f"  噪声: bytes={r['bytes']} frames={r['frames']}（期望 2）")

# 5) 只有半个帧（CRC 不可能过）
r = with_fake(frame(0.5)[:20])
cases.append(("半个帧", r, 3))

# 6) 假 SP 头 + 真帧（考验跳过假头）
fake_head = b"SP" + b"\x00" * 41 + frame(3.0)
r = with_fake(fake_head)
cases.append(("假头后接真帧", r, 0))
print(f"  假头: frames={r['frames']}（期望 1）")

print()
bad = 0
for name, r, expect in cases:
    code, title, _ = SP.verdict(r)
    ok = code == expect
    bad += 0 if ok else 1
    print(f"{'PASS' if ok else 'FAIL'}  {name:16s} 退出码={code}（期望 {expect}）  {title}")

print(f"\n{len(cases)-bad}/{len(cases)} 通过")
sys.exit(0 if bad == 0 else 1)
