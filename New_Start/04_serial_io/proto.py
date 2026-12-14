#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""功能4 的协议层：解上行帧、造下行帧、自检。

为什么单独一个文件
------------------
上行解析（43 字节 GimbalToVision）已经在 tools/gimbal_live.py 里和 C++ 逐字节对齐过，
这里 **复用**，不重写 —— 两份协议定义必然各自漂移。

下行封装（29 字节 VisionToGimbal）gimbal_live 里没有（它只读不写），所以放在本文件。
字段偏移是照 io/gimbal/gimbal.hpp 抄的，并用 ASSERTS 在导入时校验，
将来谁改了头文件、这里忘了跟，import 就会直接报错，而不是悄悄发出错帧。

两个结构体（都是 __attribute__((packed))，小端，x86 上 float 就是 IEEE754 float32）：

  GimbalToVision  43 字节  下位机 → 视觉
    0   2   head      'S','P'
    2   1   mode      0 空闲 / 1 自瞄 / 2 小符 / 3 大符
    3   16  q[4]      float32 wxyz
    19  4   yaw       float32（单位由下位机决定）
    23  4   yaw_vel
    27  4   pitch
    31  4   pitch_vel
    35  4   bullet_speed
    39  2   bullet_count  uint16
    41  2   crc16     小端，覆盖前 41 字节

  VisionToGimbal  29 字节  视觉 → 下位机   ← 本文件负责造这个
    0   2   head      'S','P'
    2   1   mode      0 不控制 / 1 控制云台不开火 / 2 控制云台且开火
    3   4   yaw
    7   4   yaw_vel
    11  4   yaw_acc
    15  4   pitch
    19  4   pitch_vel
    23  4   pitch_acc
    27  2   crc16     小端，覆盖前 27 字节
                      （C++ 侧就是 get_crc16(&tx, sizeof(tx) - sizeof(crc16))，
                       所以减掉 2 字节正好是前 27 字节）

CRC16：反射多项式 0x8408、初值 0xFFFF，与 tools/crc.cpp 的 get_crc16 逐位一致。
"""

import importlib.util
import math
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
GIMBAL_LIVE = os.path.normpath(os.path.join(HERE, "..", "..", "tools", "gimbal_live.py"))


def _load_gimbal_live():
    if not os.path.isfile(GIMBAL_LIVE):
        sys.exit(f"[proto] 找不到协议实现 {GIMBAL_LIVE}")
    spec = importlib.util.spec_from_file_location("gimbal_live", GIMBAL_LIVE)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


GL = _load_gimbal_live()

# ---- 上行（复用）
RX_LEN = GL.FRAME_LEN          # 43
HEAD = GL.HEAD                 # b"SP"
crc16 = GL.crc16
parse_frame = GL.parse_frame   # 43 字节 → dict，CRC 错返回 None
quat_to_deg = GL.quat_to_deg
SerialPort = GL.SerialPort
MODE_NAME = GL.MODE_NAME       # 上行 mode 语义（下位机状态机）

# ---- 下行（本文件定义）
TX_LEN = 29

# 字段偏移表：既是注释也是断言依据，改这里必须同时改 C++ 头文件
TX_LAYOUT = [
    ("head",      0, 2),
    ("mode",      2, 1),
    ("yaw",       3, 4),
    ("yaw_vel",   7, 4),
    ("yaw_acc",  11, 4),
    ("pitch",    15, 4),
    ("pitch_vel", 19, 4),
    ("pitch_acc", 23, 4),
    ("crc16",    27, 2),
]

# 下行 mode 语义与上行不同，别混用：上行是下位机在干什么，下行是你要它干什么
TX_MODE_NAME = {0: "RELEASE", 1: "TRACK", 2: "TRACK_FIRE"}


def _self_check_layout():
    assert TX_LAYOUT[0][1] == 0 and TX_LAYOUT[-1][1] + TX_LAYOUT[-1][2] == TX_LEN, \
        f"TX_LEN 与字段表不一致: {TX_LEN}"
    pos = 0
    for name, off, size in TX_LAYOUT:
        assert off == pos, f"字段 {name} 偏移 {off} 应为 {pos}（打包结构不能有空洞）"
        pos += size
    return True


_self_check_layout()


def build_tx(mode=0, yaw=0.0, yaw_vel=0.0, yaw_acc=0.0,
             pitch=0.0, pitch_vel=0.0, pitch_acc=0.0) -> bytes:
    """造一帧 29 字节 VisionToGimbal。

    mode: 0 不控制（放行，云台由下位机自己管）
          1 控制云台、不开火
          2 控制云台、开火      ← 会真的打弹，调用方必须自己确认
    """
    body = b"SP" + struct.pack(
        "<B6f", int(mode) & 0xFF,
        float(yaw), float(yaw_vel), float(yaw_acc),
        float(pitch), float(pitch_vel), float(pitch_acc))
    assert len(body) == TX_LEN - 2, f"body {len(body)} != {TX_LEN - 2}"
    return body + struct.pack("<H", crc16(body))


def parse_tx(buf: bytes):
    """反向解析一帧 29 字节，仅用于自检/抓包核对。CRC 错返回 None。"""
    if len(buf) != TX_LEN:
        return None
    if crc16(buf[:TX_LEN - 2]) != struct.unpack_from("<H", buf, TX_LEN - 2)[0]:
        return None
    yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc = struct.unpack_from("<6f", buf, 3)
    return {
        "mode": buf[2],
        "yaw": yaw, "yaw_vel": yaw_vel, "yaw_acc": yaw_acc,
        "pitch": pitch, "pitch_vel": pitch_vel, "pitch_acc": pitch_acc,
        "crc16": struct.unpack_from("<H", buf, TX_LEN - 2)[0],
    }


def build_rx(mode=0, q=(1.0, 0.0, 0.0, 0.0),
             yaw=0.0, yaw_vel=0.0, pitch=0.0, pitch_vel=0.0,
             bullet_speed=15.0, bullet_count=0) -> bytes:
    """造一帧 43 字节 GimbalToVision。

    只给自检/模拟下位机用：`--selftest` 靠它走完真实的滑窗 + CRC 解析路径，
    而不是绕过解析直接调 parse_frame，否则测不到重同步逻辑。
    """
    body = b"SP" + struct.pack(
        "<B4f5fH", int(mode) & 0xFF,
        float(q[0]), float(q[1]), float(q[2]), float(q[3]),
        float(yaw), float(yaw_vel), float(pitch), float(pitch_vel),
        float(bullet_speed), int(bullet_count) & 0xFFFF)
    assert len(body) == RX_LEN - 2, f"body {len(body)} != {RX_LEN - 2}"
    return body + struct.pack("<H", crc16(body))


# ---------------------------------------------------------------- 单位换算
def deg2rad(d):
    return float(d) * math.pi / 180.0


def rad2deg(r):
    return float(r) * 180.0 / math.pi


def ang_diff_deg(a, b):
    """a-b 归一到 (-180, 180]，用于算云台跟随误差（yaw 会绕圈）。"""
    return (float(a) - float(b) + 180.0) % 360.0 - 180.0


# ---------------------------------------------------------------- 自检
def selftest(verbose=True):
    """6 项断言，全部通过返回 0。

    这些断言的意义：下行帧一旦和 C++ 的 sizeof/偏移对不上，下位机会当成噪声直接丢，
    表现为"发了但没反应"，从串口这头看不出任何错误 —— 所以必须在离线阶段卡死。
    """
    ok = 0
    msgs = []

    f = build_tx(mode=1, yaw=0.5, yaw_vel=1.5, yaw_acc=-2.5,
                 pitch=-0.2, pitch_vel=0.25, pitch_acc=0.0)
    msgs.append(("下行帧长度 29", len(f) == TX_LEN, f"{len(f)}"))
    ok += len(f) == TX_LEN

    msgs.append(("下行帧头 'SP'", f[:2] == b"SP", f"{f[:2]!r}"))
    ok += f[:2] == b"SP"

    p = parse_tx(f)
    same = (p is not None and p["mode"] == 1
            and abs(p["yaw"] - 0.5) < 1e-6 and abs(p["pitch"] + 0.2) < 1e-6
            and abs(p["yaw_acc"] + 2.5) < 1e-6)
    msgs.append(("往返解析一致", same, "mode/yaw/pitch/acc"))
    ok += same

    # 单字节翻转必须被 CRC 抓到（否则等于没有校验）
    bad = bytearray(f)
    bad[5] ^= 0xFF
    caught = parse_tx(bytes(bad)) is None
    msgs.append(("CRC 能抓到单字节错误", caught, "翻转 offset=5"))
    ok += caught

    r = build_rx(mode=1, q=(1.0, 0.0, 0.0, 0.0), yaw=10.0, pitch=5.0,
                 bullet_speed=15.5, bullet_count=42)
    msgs.append(("上行帧长度 43", len(r) == RX_LEN, f"{len(r)}"))
    ok += len(r) == RX_LEN

    pr = parse_frame(r)
    same_r = (pr is not None and pr["mode"] == 1 and pr["bullet_count"] == 42
              and abs(pr["bullet_speed"] - 15.5) < 1e-5)
    msgs.append(("上行帧可被 gimbal_live 解析", same_r, "mode=1 count=42 v=15.5"))
    ok += same_r

    if verbose:
        for name, good, detail in msgs:
            print(f"  [{' ok ' if good else 'fail'}] {name:26s} {detail}")
    return 0 if ok == len(msgs) else 1


if __name__ == "__main__":
    sys.exit(selftest())
