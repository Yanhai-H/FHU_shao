#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""elec_protocol.py —— 我方（视觉）与电控（下位机）的串口通信协议：参考实现 + 现场工具

协议源头是 C++ 侧的两份结构体，别处改这里也要跟着改：

  io/gimbal/gimbal.hpp   VisionToGimbal（29 字节，我方 → 电控，云台）
  io/gimbal/gimbal.hpp   GimbalToVision（43 字节，电控 → 我方）
  io/gimbal/gimbal.hpp   NavToChassis（13 字节，我方 → 底盘，导航速度）
  tools/crc.cpp          get_crc16 / check_crc16

CRC = CRC-16/MCRF4XX：反射多项式 0x8408、初值 0xFFFF、无终异或、低位在前存放（小端）。
帧内 CRC 覆盖"除末尾 2 字节之外的全部字节"。

用法（不改任何 C++ 代码，纯离线工具）：
  ./elec_protocol.py --selftest                 # 编解码 + CRC 自检
  ./elec_protocol.py --monitor /dev/gimbal      # 只读监听电控上报（需要独占串口）
  ./elec_protocol.py --monitor /dev/gimbal --send   # 同时周期发一条测试下发帧
  ./elec_protocol.py --dump capture.bin         # 回放原始字节流
"""
import argparse
import struct
import sys
import time

DOWN_FMT = "<2sB6fH"   # head[2] mode yaw yaw_vel yaw_acc pitch pitch_vel pitch_acc crc
UP_FMT = "<2sB9fHH"    # head[2] mode q[4] yaw yaw_vel pitch pitch_vel bullet_speed count crc
NAV_FMT = "<2sB2fH"    # head[2] mode vx wz crc  ← 独立的导航帧，帧头 'S','N'
DOWN_LEN = struct.calcsize(DOWN_FMT)   # 29
UP_LEN = struct.calcsize(UP_FMT)       # 43
NAV_LEN = struct.calcsize(NAV_FMT)     # 13
HEAD = b"SP"
NAV_HEAD = b"SN"

MODES = {0: "IDLE 空闲", 1: "AUTO_AIM 自瞄", 2: "SMALL_BUFF 小符", 3: "BIG_BUFF 大符"}
NAV_MODES = {0: "停车", 1: "正常", 2: "急停"}


# --------------------------------------------------------------------- CRC
def _table():
    tbl = []
    for i in range(256):
        crc = i
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
        tbl.append(crc)
    return tbl


CRC16_TABLE = _table()
CRC16_INIT = 0xFFFF


def crc16(data):
    crc = CRC16_INIT
    for b in data:
        crc = (crc >> 8) ^ CRC16_TABLE[(crc ^ b) & 0xFF]
    return crc


# --------------------------------------------------------------------- 下发（我方 → 电控，29B）
def encode_vision(control, fire, yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc):
    """control+fire → mode 字段：0=不控制 1=控云台不开火 2=控云台且开火。"""
    m = 0 if not control else (2 if fire else 1)
    body = struct.pack("<2sB6f", HEAD, m, yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc)
    return body + struct.pack("<H", crc16(body))


def decode_vision(buf):
    """buf 恰好 29 字节；CRC 不对返回 None。"""
    if len(buf) != DOWN_LEN or buf[:2] != HEAD:
        return None
    crc = struct.unpack_from("<H", buf, DOWN_LEN - 2)[0]
    if crc16(buf[:DOWN_LEN - 2]) != crc:
        return None
    _, mode, yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc, _crc = \
        struct.unpack(DOWN_FMT, buf)
    return {"mode": mode, "control": mode != 0, "fire": mode == 2,
            "yaw": yaw, "yaw_vel": yaw_vel, "yaw_acc": yaw_acc,
            "pitch": pitch, "pitch_vel": pitch_vel, "pitch_acc": pitch_acc,
            "yaw_deg": yaw * 57.29578, "pitch_deg": pitch * 57.29578}


# --------------------------------------------------------------------- 上报（电控 → 我方，43B）
def encode_gimbal(mode, q, yaw, yaw_vel, pitch, pitch_vel, bullet_speed, bullet_count):
    body = struct.pack(UP_FMT[:-1], HEAD, mode, *q, yaw, yaw_vel, pitch, pitch_vel,
                       bullet_speed, bullet_count)
    return body + struct.pack("<H", crc16(body))


def decode_gimbal(buf):
    """buf 恰好 43 字节；CRC 不对返回 None。"""
    if len(buf) != UP_LEN or buf[:2] != HEAD:
        return None
    crc = struct.unpack_from("<H", buf, UP_LEN - 2)[0]
    if crc16(buf[:UP_LEN - 2]) != crc:
        return None
    f = struct.unpack(UP_FMT, buf)
    _, mode, qw, qx, qy, qz, yaw, yaw_vel, pitch, pitch_vel, speed, count, _crc = f
    return {"mode": mode, "mode_str": MODES.get(mode, "?"),
            "q": (qw, qx, qy, qz), "q_norm": (qw * qw + qx * qx + qy * qy + qz * qz) ** 0.5,
            "yaw": yaw, "yaw_vel": yaw_vel, "pitch": pitch, "pitch_vel": pitch_vel,
            "bullet_speed": speed, "bullet_count": count,
            "yaw_deg": yaw * 57.29578, "pitch_deg": pitch * 57.29578}


# --------------------------------------------------------------------- 导航（我方 → 底盘，13B）
def encode_nav(mode, vx, wz):
    """mode: 0 停车 / 1 按 vx/wz 走 / 2 急停。vx m/s，wz rad/s。"""
    body = struct.pack("<2sB2f", NAV_HEAD, mode & 0xFF, vx, wz)
    return body + struct.pack("<H", crc16(body))


def decode_nav(buf):
    """buf 恰好 13 字节；CRC 不对返回 None。"""
    if len(buf) != NAV_LEN or buf[:2] != NAV_HEAD:
        return None
    crc = struct.unpack_from("<H", buf, NAV_LEN - 2)[0]
    if crc16(buf[:NAV_LEN - 2]) != crc:
        return None
    _, mode, vx, wz = struct.unpack(NAV_FMT[:-1], buf[:NAV_LEN - 2])
    return {"mode": mode, "mode_str": NAV_MODES.get(mode, "?"), "vx": vx, "wz": wz}


# --------------------------------------------------------------------- 自同步解析
class Parser:
    """字节流 → 帧。丢半包会永久错位，所以 CRC 失败只滑 1 字节重找帧头。"""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, chunk, dirn="up"):
        self.buf += chunk
        out = []
        n = UP_LEN if dirn == "up" else DOWN_LEN
        dec = decode_gimbal if dirn == "up" else decode_vision
        while True:
            i = self.buf.find(HEAD)
            if i < 0:
                self.buf.clear()
                break
            if i:
                del self.buf[:i]
            if len(self.buf) < n:
                break
            frame = bytes(self.buf[:n])
            got = dec(frame)
            if got is None:
                del self.buf[0]          # 假帧头，滑 1 字节
                continue
            out.append(got)
            del self.buf[:n]
        return out


# --------------------------------------------------------------------- 现场工具
def selftest():
    fails = []

    def chk(c, m):
        print(("  [OK] " if c else "  [!!] ") + m)
        if not c:
            fails.append(m)

    print("CRC 表对拍（tools/crc.cpp 前 6 项：0000 1189 2312 329b 4624 57ad）")
    chk(CRC16_TABLE[:6] == [0x0000, 0x1189, 0x2312, 0x329B, 0x4624, 0x57AD], "表头一致")
    d = encode_vision(True, True, 0.3, 0.1, 0.0, -0.1, 0.0, 0.0)
    chk(len(d) == 29, "下发 %d 字节" % len(d))
    chk(d[:2] == b"SP" and d[2] == 2, "帧头 SP、mode=2（控制+开火）")
    chk(decode_vision(d)["yaw"] == struct.unpack_from("<f", d, 3)[0], "yaw 偏移 3 字节")
    u = encode_gimbal(1, (1, 0, 0, 0), 0.2, 0.3, -0.02, 0.0, 22.0, 12)
    chk(len(u) == 43, "上报 %d 字节" % len(u))
    chk(struct.unpack_from("<f", u, 3)[0] == 1.0, "四元数 w 偏移 3 字节")
    chk(struct.unpack_from("<H", u, 41)[0] == crc16(u[:41]), "CRC 落在 41..42")
    p = Parser()
    chk(p.feed(b"\x00\x11" + u + u[:10]) and len(p.feed(u[10:])) == 1, "拼接/半包能补齐")
    raw = bytearray(u)
    raw[5] ^= 0xFF
    chk(Parser().feed(bytes(raw)) == [], "CRC 坏帧被丢弃（不吐脏数据）")

    print("导航帧（13 B，'S','N'）")
    n = encode_nav(1, 0.45, -0.20)
    chk(len(n) == 13, "导航帧 %d 字节" % len(n))
    chk(n[:2] == b"SN" and n[2] == 1, "帧头 SN、mode=1")
    chk(abs(struct.unpack_from("<f", n, 3)[0] - 0.45) < 1e-6, "vx 偏移 3 字节")
    chk(abs(struct.unpack_from("<f", n, 7)[0] + 0.20) < 1e-6, "wz 偏移 7 字节")
    chk(struct.unpack_from("<H", n, 11)[0] == crc16(n[:11]), "CRC 落在 11..12")
    d = decode_nav(n)
    chk(d is not None and d["mode"] == 1 and abs(d["vx"] - 0.45) < 1e-6, "导航帧往返一致")
    bad = bytearray(n)
    bad[2] ^= 0xFF
    chk(decode_nav(bytes(bad)) is None, "导航帧 CRC 坏帧被拒")
    chk(decode_nav(encode_nav(0, 0.0, 0.0))["mode_str"] == "停车", "mode=0 就是停车")
    return 1 if fails else 0


def monitor(port, baud, do_send, period):
    import serial
    ser = serial.Serial(port, baud, timeout=0.02)
    parser = Parser()
    print("监听 %s @ %d 8N1，Ctrl+C 退出" % (port, baud))
    n = bad = 0
    last = time.time()
    t_send = 0.0
    try:
        while True:
            chunk = ser.read(4096)
            now = time.time()
            if chunk:
                frames = parser.feed(chunk, "up")
                bad += len(chunk)
                for f in frames:
                    n += 1
                    if n % 10 == 1:
                        print("%s mode=%-14s yaw=%+7.3f° pitch=%+7.3f° v=%+7.3f/%+7.3f "
                              "弹速=%.2f 弹数=%d |q|=%.5f"
                              % (time.strftime("%H:%M:%S"), f["mode_str"], f["yaw_deg"],
                                 f["pitch_deg"], f["yaw_vel"], f["pitch_vel"],
                                 f["bullet_speed"], f["bullet_count"], f["q_norm"]))
                if now - last >= 1.0:
                    print("统计: %d 帧 / %.1f Hz, 收 %d B" % (n, n / (now - last), bad))
                    last, n, bad = now, 0, 0
            if do_send and now - t_send >= period:
                t_send = now
                ser.write(encode_vision(True, False, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    except KeyboardInterrupt:
        print("\n退出")
    finally:
        ser.close()


def dump(path):
    parser = Parser()
    with open(path, "rb") as f:
        frames = parser.feed(f.read(), "up")
    print("%s: %d 帧" % (path, len(frames)))
    for i, f in enumerate(frames[:20]):
        print("  #%d %s yaw=%.3f pitch=%.3f speed=%.2f" % (i, f["mode_str"], f["yaw_deg"],
                                                          f["pitch_deg"], f["bullet_speed"]))
    return 0


def main():
    ap = argparse.ArgumentParser(description="视觉 ↔ 电控 串口协议工具")
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--monitor", metavar="PORT")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--send", action="store_true", help="同时周期发测试下发帧")
    ap.add_argument("--period", type=float, default=0.02)
    ap.add_argument("--dump", metavar="FILE")
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    if a.monitor:
        monitor(a.monitor, a.baud, a.send, a.period)
        return 0
    if a.dump:
        return dump(a.dump)
    ap.print_help()
    return 0


if __name__ == "__main__":
    sys.exit(main())
