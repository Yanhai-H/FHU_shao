#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""elec_protocol.py —— 我方（视觉）与电控（下位机）的串口通信协议：参考实现 + 现场工具

协议源头是 C++ 侧的两份结构体，别处改这里也要跟着改：

  io/gimbal/gimbal.hpp   VisionToGimbal（29 字节，我方 → 电控，云台）
  io/gimbal/gimbal.hpp   GimbalToVision（47 字节，电控 → 我方，含 timestamp_us）
  io/gimbal/gimbal.hpp   NavToChassis（13 字节，我方 → 底盘，导航速度）
  io/gimbal/gimbal.hpp   VisionNavOmniFrame（42 字节，'S','Y'：云台 + vx/vy/wz 全向底盘）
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
UP_FMT = "<2sB9fHIH"   # head[2] mode q[4] yaw yaw_vel pitch pitch_vel bullet_speed count timestamp_us crc
NAV_FMT = "<2sB2fH"    # head[2] mode vx wz crc  ← 独立的导航帧，帧头 'S','N'
# 合并帧：云台 + 导航一次 write，38 B（省掉重复的 2B 帧头 + 2B CRC：29+13-4=38）
VAN_FMT = "<2sB6fB2fH"  # head[2] gmode yaw yaw_vel yaw_acc pitch pitch_vel pitch_acc
                        #         nav_mode vx wz crc
DOWN_LEN = struct.calcsize(DOWN_FMT)   # 29
UP_LEN = struct.calcsize(UP_FMT)       # 47
NAV_LEN = struct.calcsize(NAV_FMT)     # 13
VAN_LEN = struct.calcsize(VAN_FMT)     # 38
OMNI_FMT = "<2sB6fB3fH"  # head gmode 6f nav_mode vx vy wz crc
OMNI_LEN = struct.calcsize(OMNI_FMT)   # 42
HEAD = b"SP"
NAV_HEAD = b"SN"
VAN_HEAD = b"SX"       # 合并帧帧头，与 SP/SN 区分开
OMNI_HEAD = b"SY"      # 全向底盘合并帧（42B，含 vy）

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


# --------------------------------------------------------------------- 上报（电控 → 我方，47B）
def encode_gimbal(mode, q, yaw, yaw_vel, pitch, pitch_vel, bullet_speed, bullet_count,
                  timestamp_us=0):
    body = struct.pack(UP_FMT[:-1], HEAD, mode, *q, yaw, yaw_vel, pitch, pitch_vel,
                       bullet_speed, bullet_count, int(timestamp_us) & 0xFFFFFFFF)
    return body + struct.pack("<H", crc16(body))


def decode_gimbal(buf):
    """buf 恰好 47 字节；CRC 不对返回 None。"""
    if len(buf) != UP_LEN or buf[:2] != HEAD:
        return None
    crc = struct.unpack_from("<H", buf, UP_LEN - 2)[0]
    if crc16(buf[:UP_LEN - 2]) != crc:
        return None
    f = struct.unpack(UP_FMT, buf)
    _, mode, qw, qx, qy, qz, yaw, yaw_vel, pitch, pitch_vel, speed, count, ts_us, _crc = f
    return {"mode": mode, "mode_str": MODES.get(mode, "?"),
            "q": (qw, qx, qy, qz), "q_norm": (qw * qw + qx * qx + qy * qy + qz * qz) ** 0.5,
            "yaw": yaw, "yaw_vel": yaw_vel, "pitch": pitch, "pitch_vel": pitch_vel,
            "bullet_speed": speed, "bullet_count": count, "timestamp_us": ts_us,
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


# --------------------------------------------------------------------- 合并帧（38B）
def encode_combined(gmode, yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc,
                    nav_mode, vx, wz):
    """云台 + 导航合成一帧（38 B，'S','X'），对应一次 write。

    与 encode_vision + encode_nav 的字段值完全等价，只是共用一个帧头和一份 CRC。
    云台 6 个 float 的偏移（3/7/11/15/19/23）与 29 B 帧完全相同，电控改起来
    只需要换长度常量和挪导航字段，不用重新倒字段。
    """
    body = struct.pack("<2sB6fB2f", VAN_HEAD, gmode & 0xFF,
                       yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc,
                       nav_mode & 0xFF, vx, wz)
    return body + struct.pack("<H", crc16(body))


def decode_combined(buf):
    """buf 恰好 38 字节；CRC 不对返回 None。"""
    if len(buf) != VAN_LEN or buf[:2] != VAN_HEAD:
        return None
    crc = struct.unpack_from("<H", buf, VAN_LEN - 2)[0]
    if crc16(buf[:VAN_LEN - 2]) != crc:
        return None
    (_, gmode, yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc,
     nav_mode, vx, wz) = struct.unpack(VAN_FMT[:-1], buf[:VAN_LEN - 2])
    return {"gimbal_mode": gmode, "mode_str": MODES.get(gmode, "?"),
            "yaw": yaw, "yaw_vel": yaw_vel, "yaw_acc": yaw_acc,
            "pitch": pitch, "pitch_vel": pitch_vel, "pitch_acc": pitch_acc,
            "nav_mode": nav_mode, "nav_mode_str": NAV_MODES.get(nav_mode, "?"),
            "vx": vx, "wz": wz}


# --------------------------------------------------------------------- 全向合并帧（42B，'S','Y'）
def encode_combined_omni(gmode, yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc,
                         nav_mode, vx, vy, wz):
    """云台 + 全向底盘导航 (vx, vy, wz) 合成一帧（42 B，'S','Y'）。

    4 轮全向轮底盘需要 vy 才能不旋转车体横移；帧长 38→42 必须换帧头（'S','Y'），
    旧固件不认识会丢弃，不会错位。布局：
      0-1 head | 2 gmode | 3-26 云台 6f | 27 nav_mode | 28 vx | 32 vy | 36 wz | 40-41 crc
    """
    body = struct.pack("<2sB6fB3f", OMNI_HEAD, gmode & 0xFF,
                       yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc,
                       nav_mode & 0xFF, vx, vy, wz)
    return body + struct.pack("<H", crc16(body))


def decode_combined_omni(buf):
    """buf 恰好 42 字节；CRC 不对返回 None。"""
    if len(buf) != OMNI_LEN or buf[:2] != OMNI_HEAD:
        return None
    crc = struct.unpack_from("<H", buf, OMNI_LEN - 2)[0]
    if crc16(buf[:OMNI_LEN - 2]) != crc:
        return None
    (_, gmode, yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc,
     nav_mode, vx, vy, wz) = struct.unpack(OMNI_FMT[:-1], buf[:OMNI_LEN - 2])
    return {"gimbal_mode": gmode, "mode_str": MODES.get(gmode, "?"),
            "yaw": yaw, "yaw_vel": yaw_vel, "yaw_acc": yaw_acc,
            "pitch": pitch, "pitch_vel": pitch_vel, "pitch_acc": pitch_acc,
            "nav_mode": nav_mode, "nav_mode_str": NAV_MODES.get(nav_mode, "?"),
            "vx": vx, "vy": vy, "wz": wz}


# --------------------------------------------------------------------- shaobing 导航仓 rm_serial 59B
# 导航仓 /home/feihu/shaobing 的 rm_serial_driver（SendPacketVision，59 B，帧头 0xA5）：
#   off 0      uint8    header 0xA5
#   off 45     float32  linear_x  = vx * 8.0            （车体前向 m/s）
#   off 49     float32  linear_y  = vy * 8.0            （车体左向 m/s）
#   off 53     float32  angular_z = -wz * 8.0           （电控约定与 ROS 相反；|wz|<0.0348 时强制 ±2.1）
#   off 57     uint16   CRC16(0..56)                    （MCRF4XX，低字节在前，与 crc16() 一致）
# 其余视觉/开火字段（0..44）一律 0：导航专用帧。
RM_NAV_LEN = 59
RM_NAV_HEAD = 0xA5
RM_NAV_OFF_LX, RM_NAV_OFF_LY, RM_NAV_OFF_AZ, RM_NAV_OFF_CRC = 45, 49, 53, 57
RM_NAV_SCALE = 8.0
RM_ANGLE_DEADBAND = 0.0348
RM_ANGLE_KICK = 2.1


def encode_rm_nav(vx, vy, wz, scale=RM_NAV_SCALE):
    """shaobing 导航仓 rm_serial_driver 的 SendPacketVision 59 B：只填导航三轴。

    与 rm_serial_driver.cpp sendData() 完全一致：
      linear_x = vx*8, linear_y = vy*8, angular_z = -wz*8
      （0<wz<0.0348 → angular_z=-2.1；-0.0348<wz<0 → angular_z=+2.1，克服转向死区）
    """
    buf = bytearray(RM_NAV_LEN)
    buf[0] = RM_NAV_HEAD
    if wz == 0.0:
        az = 0.0                       # 正零，避免 -0.0 写成 0x80000000
    elif 0.0 < wz < RM_ANGLE_DEADBAND:
        az = -RM_ANGLE_KICK
    elif -RM_ANGLE_DEADBAND < wz < 0.0:
        az = RM_ANGLE_KICK
    else:
        az = -float(wz) * scale
    struct.pack_into("<f", buf, RM_NAV_OFF_LX, float(vx) * scale)
    struct.pack_into("<f", buf, RM_NAV_OFF_LY, float(vy) * scale)
    struct.pack_into("<f", buf, RM_NAV_OFF_AZ, float(az))
    struct.pack_into("<H", buf, RM_NAV_OFF_CRC, crc16(buf[:RM_NAV_OFF_CRC]))
    return bytes(buf)


def decode_rm_nav(buf, scale=RM_NAV_SCALE):
    """解析 59 B rm_serial 帧（校验长度/帧头/CRC）；返回原始字段与还原的 vx/vy/wz。"""
    if len(buf) != RM_NAV_LEN or buf[0] != RM_NAV_HEAD:
        return None
    crc = struct.unpack_from("<H", buf, RM_NAV_OFF_CRC)[0]
    if crc16(buf[:RM_NAV_OFF_CRC]) != crc:
        return None
    lx, ly, az = struct.unpack_from("<fff", buf, RM_NAV_OFF_LX)
    return {"vx": lx / scale, "vy": ly / scale, "wz": -az / scale,
            "linear_x": lx, "linear_y": ly, "angular_z": az}


# --------------------------------------------------------------------- 自同步解析
class Parser:
    """字节流 → 帧。

    三种帧靠**前两字节**分流，不靠"固定长度切"：
        'S','P' + dirn=up   → 47 B 上报帧（含 timestamp_us）
        'S','P' + dirn=down → 29 B 云台帧
        'S','N'             → 13 B 导航帧
        'S','X'             → 38 B 合并帧
        'S','Y'             → 42 B 全向底盘合并帧（含 vy）
    CRC 失败只滑 1 字节重找帧头（丢整帧会永久错位）。
    """

    _UP = {HEAD: (UP_LEN, decode_gimbal)}
    _DOWN = {
        HEAD: (DOWN_LEN, decode_vision),
        NAV_HEAD: (NAV_LEN, decode_nav),
        VAN_HEAD: (VAN_LEN, decode_combined),
        OMNI_HEAD: (OMNI_LEN, decode_combined_omni),
    }

    def __init__(self):
        self.buf = bytearray()

    def feed(self, chunk, dirn="up"):
        self.buf += chunk
        table = self._UP if dirn == "up" else self._DOWN
        out = []
        while True:
            best_i, best = -1, None
            for head in table:
                i = self.buf.find(head)
                if i >= 0 and (best_i < 0 or i < best_i):
                    best_i, best = i, head
            if best_i < 0:
                # 一个帧头都没有：保留最后 1 字节，它可能是被切开的 'S'，
                # 后面那个 chunk 会带来 'P'/'N'/'X'。全清会丢掉下一帧的开头。
                if len(self.buf) > 1:
                    del self.buf[:-1]
                break
            if best_i:
                del self.buf[:best_i]
            n, dec = table[best]
            if len(self.buf) < n:
                break
            got = dec(bytes(self.buf[:n]))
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
    u = encode_gimbal(1, (1, 0, 0, 0), 0.2, 0.3, -0.02, 0.0, 22.0, 12, 1234567)
    chk(len(u) == 47, "上报 %d 字节" % len(u))
    chk(struct.unpack_from("<f", u, 3)[0] == 1.0, "四元数 w 偏移 3 字节")
    chk(struct.unpack_from("<I", u, 41)[0] == 1234567, "timestamp_us 偏移 41..44")
    chk(struct.unpack_from("<H", u, 45)[0] == crc16(u[:45]), "CRC 落在 45..46")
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

    print("合并帧（38 B，'S','X'）：云台 + 导航一次 write")
    c = encode_combined(1, 0.350, 0.0, 0.0, 0.120, 0.0, 0.0, 1, 0.375, 0.479)
    chk(len(c) == 38, "合并帧 %d 字节" % len(c))
    chk(c[:2] == b"SX", "帧头 'S','X'（53 58），不与 SP/SN 冲突")
    chk(struct.unpack_from("<B", c, 2)[0] == 1, "云台 mode 偏移 2")
    chk(abs(struct.unpack_from("<f", c, 3)[0] - 0.350) < 1e-6, "yaw 偏移 3（与 29 B 帧相同）")
    chk(abs(struct.unpack_from("<f", c, 15)[0] - 0.120) < 1e-6, "pitch 偏移 15（与 29 B 帧相同）")
    chk(struct.unpack_from("<B", c, 27)[0] == 1, "导航 mode 偏移 27")
    chk(abs(struct.unpack_from("<f", c, 28)[0] - 0.375) < 1e-6, "vx 偏移 28")
    chk(abs(struct.unpack_from("<f", c, 32)[0] - 0.479) < 1e-6, "wz 偏移 32")
    chk(struct.unpack_from("<H", c, 36)[0] == crc16(c[:36]), "CRC 落在 36..37")
    chk(decode_combined(c)["nav_mode_str"] == "正常", "合并帧往返一致")
    # 云台 6 个 float 必须与老 29 B 帧**逐字节相同**：这样电控迁移时字段不用倒
    old = encode_vision(True, False, 0.350, 0.0, 0.0, 0.120, 0.0, 0.0)
    chk(c[2:27] == old[2:27], "云台段（mode + 6×f32）与 29 B 帧逐字节一致")
    badc = bytearray(c)
    badc[20] ^= 0xFF
    chk(decode_combined(bytes(badc)) is None, "合并帧 CRC 坏帧被拒")

    print("全向合并帧（42 B，'S','Y'）：云台 + 导航 vx/vy/wz")
    o = encode_combined_omni(1, 0.350, 0.0, 0.0, 0.120, 0.0, 0.0, 1, 0.375, -0.200, 0.0)
    chk(len(o) == 42, "全向合并帧 %d 字节" % len(o))
    chk(o[:2] == b"SY", "帧头 'S','Y'（53 59）")
    chk(struct.unpack_from("<B", o, 27)[0] == 1, "nav_mode 偏移 27")
    chk(abs(struct.unpack_from("<f", o, 28)[0] - 0.375) < 1e-6, "vx 偏移 28")
    chk(abs(struct.unpack_from("<f", o, 32)[0] + 0.200) < 1e-6, "vy 偏移 32")
    chk(abs(struct.unpack_from("<f", o, 36)[0]) < 1e-6, "wz 偏移 36")
    chk(struct.unpack_from("<H", o, 40)[0] == crc16(o[:40]), "CRC 落在 40..41")
    d = decode_combined_omni(o)
    chk(d is not None and abs(d["vy"] + 0.200) < 1e-6, "全向合并帧往返一致")
    od = encode_vision(True, False, 0.350, 0.0, 0.0, 0.120, 0.0, 0.0)
    chk(o[2:27] == od[2:27], "云台段与 29 B 帧逐字节一致（偏移不变）")
    chk(o[2:28] == c[2:28], "云台段+nav_mode（偏移 2..27）与 38 B X 帧一致")
    bado = bytearray(o); bado[33] ^= 0xFF
    chk(decode_combined_omni(bytes(bado)) is None, "全向合并帧 CRC 坏帧被拒")
    got_o = Parser().feed(o + c + n + old, dirn="down")
    chk(len(got_o) == 4 and abs(got_o[0]["vy"] + 0.200) < 1e-6,
        "同一字节流混解 Y42 + X38 + N13 + P29 共 %d 帧" % len(got_o))

    print("shaobing 导航仓 rm_serial 59 B（0xA5）")
    r = encode_rm_nav(0.8, 0.0, 0.0)
    chk(len(r) == RM_NAV_LEN and r[0] == RM_NAV_HEAD, "rm 帧 %d 字节，帧头 0xA5" % len(r))
    # 与 rm_serial_driver 实测样本逐字节一致（vx=0.8 → linear_x=6.4，CRC c25d）
    chk(r.hex() == "a5" + "00" * 44 + "cdcccc40" + "00000000" + "00000000" + "c25d",
        "vx=0.8 wz=0 帧与 rm_serial_driver 样本逐字节一致")
    chk(abs(struct.unpack_from("<f", r, RM_NAV_OFF_LX)[0] - 6.4) < 1e-6, "linear_x@45 = vx*8")
    chk(decode_rm_nav(encode_rm_nav(0.0, 0.0, 0.0)) is not None, "rm 停车帧可解析")
    r2 = encode_rm_nav(0.25, -0.4, 0.0)
    chk(abs(struct.unpack_from("<f", r2, RM_NAV_OFF_LY)[0] + 3.2) < 1e-6, "linear_y@49 = vy*8（左正）")
    d2 = decode_rm_nav(r2)
    chk(d2 and abs(d2["vx"] - 0.25) < 1e-6 and abs(d2["vy"] + 0.4) < 1e-6, "rm 帧往返一致")
    r3 = encode_rm_nav(0.0, 0.0, 0.02)
    chk(abs(struct.unpack_from("<f", r3, RM_NAV_OFF_AZ)[0] + RM_ANGLE_KICK) < 1e-6,
        "0<wz<0.0348 → angular_z=-2.1（死区补偿）")
    r4 = encode_rm_nav(0.0, 0.0, -0.02)
    chk(abs(struct.unpack_from("<f", r4, RM_NAV_OFF_AZ)[0] - RM_ANGLE_KICK) < 1e-6,
        "-0.0348<wz<0 → angular_z=+2.1（死区补偿）")
    r5 = encode_rm_nav(0.0, 0.0, 0.5)
    chk(abs(struct.unpack_from("<f", r5, RM_NAV_OFF_AZ)[0] + 4.0) < 1e-6,
        "angular_z = -wz*8（与 ROS 方向相反）")
    chk(struct.unpack_from("<H", r5, RM_NAV_OFF_CRC)[0] == crc16(r5[:RM_NAV_OFF_CRC]),
        "rm 帧 CRC 落在 57..58")
    badr = bytearray(r5)
    badr[50] ^= 0xFF
    chk(decode_rm_nav(bytes(badr)) is None, "rm 帧 CRC 坏帧被拒")

    print("混合字节流解析（四种帧同一 read 里到达）")
    pm = Parser()
    got = pm.feed(c + old + n + b"\x53\x58" + b"\x00" * 10, dirn="down")
    chk(len(got) == 3, "38 + 29 + 13 三种帧都解出来（得到 %d 帧）" % len(got))
    chk(got and "nav_mode" in got[0], "第 1 帧识别为合并帧")
    chk(len(pm.buf) == 12, "末尾的半帧留在缓冲里等下一次（剩 %d 字节）" % len(pm.buf))
    # 关键回归：帧头被 chunk 边界切开时不能丢。老实现 find() 返回 -1 就 clear()，
    # 把结尾那个孤立的 'S' 也一起扔了，下一帧永久丢。
    p2 = Parser()
    got3 = p2.feed(old[:1], dirn="down")       # 只到一个 'S'
    got4 = p2.feed(old[1:], dirn="down")       # 再来剩下的 28 字节
    chk(got3 == [] and len(got4) == 1, "被切开的 'S' | 'P' 能补齐（不丢帧）")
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
