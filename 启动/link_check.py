#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""link_check.py —— 视觉/电控串口链路体检（只读，不发帧）

定位：联调第一步专用。此时**视觉程序还没启动**，让电控单独往串口发帧，
本工具把电控发的字节流解开，判断「链路通不通 / 帧合法不合法 / 角度单位对不对」。

为什么不用 C++ 程序看：
  auto_aim_debug_mpc 一启动就抢串口，而且它只会在 CRC 失败时打 debug 日志，
  "波特率错了"和"电控没发"在它眼里是同一个现象——都卡在
  [Gimbal] First q received. 之前。本工具能把这两者分开。

协议（io/gimbal/gimbal.hpp，packed 小端，共 43 字节）：
  0  2  'S','P'        帧头
  2  1  mode           0 空闲 1 自瞄 2 小符 3 大符
  3  16 q[4]           float w x y z
  19 4  yaw            float，单位待判定（代码内部按弧度用，协议注释写度）
  23 4  yaw_vel
  27 4  pitch
  31 4  pitch_vel
  35 4  bullet_speed   m/s
  39 2  bullet_count   累计发弹数
  41 2  crc16          poly 0x8408 init 0xFFFF，无最终异或，小端（= CRC-16/MCRF4XX）

用法：
  # 0) 看设备在不在、什么用户能读
  ls -l /dev/gimbal

  # 1) 电控单独发帧时体检（此时不要跑 C++）
  /usr/bin/python3 启动/link_check.py --port /dev/gimbal --duration 5

  # 2) 没有硬件，用仓库自带模拟器造一对 pty 自测
  /usr/bin/python3 tools/sim_gimbal.py --pair --wait 30 --hz 20 &
  cat build/gimbal_pty_path
  /usr/bin/python3 启动/link_check.py --port $(cat build/gimbal_pty_path) --duration 5

  # 3) C++ 正在跑（串口被占）时：改用旁路，别用本工具
  #    /usr/bin/python3 New_Start/03_cpp_real/gimbal_tap.py --port /dev/gimbal

判定标准（工具会直接给结论）：
  帧率 ≥ 相机帧率（相机 60~120fps 时下行建议 ≥100Hz），间隔抖动 < 3ms
  CRC 通过率 100%
  |q| 与 1 的偏差 < 1e-3
  state.yaw 与 q 反算出的 yaw 一致（据此判定单位是度还是弧度）
"""

import argparse
import math
import os
import select
import struct
import sys
import termios
import time

FRAME_LEN = 43
HEAD = b"SP"
FMT = "<2sB4f5fHH"
MODE_NAME = {0: "IDLE", 1: "AUTO_AIM", 2: "SMALL_BUFF", 3: "BIG_BUFF"}


# ---------------------------------------------------------------- 协议

def crc16(data):
    """与 tools/crc.cpp get_crc16 逐位一致：反射 0x8408，初值 0xFFFF，无最终异或。"""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc


def parse_frame(buf):
    """解析 43 字节；返回 (dict, err)。err 为 'short' / 'head' / 'crc' / None。"""
    if len(buf) < FRAME_LEN:
        return None, "short"
    if buf[0:2] != HEAD:
        return None, "head"
    (head, mode, qw, qx, qy, qz, yaw, yaw_vel, pitch, pitch_vel, bspeed, bcount, crc) = struct.unpack(
        FMT, buf[:FRAME_LEN]
    )
    calc = crc16(buf[: FRAME_LEN - 2])
    if calc != crc:
        return {"crc_calc": calc, "crc_recv": crc}, "crc"
    return {
        "mode": mode,
        "q": (qw, qx, qy, qz),
        "yaw": yaw,
        "yaw_vel": yaw_vel,
        "pitch": pitch,
        "pitch_vel": pitch_vel,
        "bullet_speed": bspeed,
        "bullet_count": bcount,
    }, None


def ypr_from_quat(qw, qx, qy, qz):
    """R = Rz(yaw)·Ry(pitch)·Rx(roll)，与 tools::eulers(q, 2, 1, 0) 同构。返回弧度。"""
    n = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
    if n < 1e-9:
        return 0.0, 0.0, 0.0
    qw, qx, qy, qz = qw / n, qx / n, qy / n, qz / n
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    sinp = max(-1.0, min(1.0, 2 * (qw * qy - qz * qx)))
    pitch = math.asin(sinp)
    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    return yaw, pitch, roll


# ---------------------------------------------------------------- 串口

def open_port(path, baud):
    if not os.path.exists(path):
        sys.exit("[FAIL] 设备不存在: %s\n       检查 udev 规则 / 是否插好，或 ls /dev/ttyACM* /dev/ttyUSB*" % path)
    try:
        fd = os.open(path, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    except PermissionError:
        sys.exit("[FAIL] 没有读权限: %s\n       sudo usermod -aG dialout $USER 后重新登录，或 udev 里加 MODE=\"0666\"" % path)
    except OSError as e:
        sys.exit("[FAIL] 打开失败: %s (%s)\n       若 C++ 程序正在跑，串口已被独占——改用 gimbal_tap.py 旁路" % (path, e))

    speed = getattr(termios, "B%d" % baud, None)
    if speed is None:
        sys.exit("[FAIL] 不支持的波特率: %d" % baud)
    a = termios.tcgetattr(fd)
    a[0] = 0                                          # iflag: 关掉 XON/XOFF 与换行转换
    a[1] = 0                                          # oflag
    a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    a[3] = 0                                          # lflag: 关掉回显/行缓冲
    a[4] = a[5] = speed
    a[6][termios.VMIN] = 0
    a[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, a)
    termios.tcflush(fd, termios.TCIFLUSH)
    return fd


# ---------------------------------------------------------------- 主逻辑

def main():
    p = argparse.ArgumentParser(description="视觉/电控串口链路体检（只读）")
    p.add_argument("--port", default="/dev/gimbal")
    p.add_argument("--baud", type=int, default=115200,
                   help="默认 115200：io::Gimbal 从不调用 setBaudrate，取 serial 库默认值")
    p.add_argument("--duration", type=float, default=5.0, help="采样秒数")
    p.add_argument("--dump", type=int, default=0, help="打印前 N 帧原始字节（与电控对表用）")
    p.add_argument("--file", default="", help="离线回放：直接解析抓包文件，不打开串口")
    p.add_argument("--json", action="store_true", help="只输出机器可读结果")
    args = p.parse_args()

    T0 = time.time()
    online = not args.file

    buf = bytearray()
    frames = []          # (t, dict)
    crc_fail = 0
    resync = 0
    total_bytes = [0]
    dumped = [0]

    def consume(chunk):
        """喂字节流，尽量切出合法帧。"""
        nonlocal crc_fail, resync
        total_bytes[0] += len(chunk)
        buf.extend(chunk)
        while True:
            idx = buf.find(HEAD)
            if idx < 0:
                # 没有帧头，保留最后 1 字节防止 'S' 被截断
                if len(buf) > 1:
                    resync += len(buf) - 1
                    del buf[:-1]
                return
            if idx > 0:
                resync += idx
                del buf[:idx]
            if len(buf) < FRAME_LEN:
                return
            data, err = parse_frame(bytes(buf))
            if err == "crc":
                crc_fail += 1
                del buf[:1]          # 可能是假帧头，滑一个字节重找
                continue
            if err is not None:
                del buf[:1]
                continue
            frames.append((time.time(), data))
            if dumped[0] < args.dump:
                print("[dump] %s" % " ".join("%02x" % b for b in buf[:FRAME_LEN]))
                dumped[0] += 1
            del buf[:FRAME_LEN]

    if args.file:
        # 离线回放：电控侧抓的字节流 / 串口工具存下来的 bin
        if not os.path.exists(args.file):
            sys.exit("[FAIL] 文件不存在: %s" % args.file)
        with open(args.file, "rb") as f:
            consume(f.read())
    else:
        fd = open_port(args.port, args.baud)
        t_end = time.time() + args.duration
        while time.time() < t_end:
            r, _, _ = select.select([fd], [], [], 0.05)
            if not r:
                continue
            try:
                chunk = os.read(fd, 4096)
            except OSError:
                break
            if not chunk:
                continue
            consume(chunk)
        os.close(fd)

    # ---------------- 统计
    elapsed = time.time() - T0
    n = len(frames)
    result = {
        "port": args.file or args.port, "baud": args.baud, "seconds": round(elapsed, 2),
        "bytes": total_bytes[0], "frames": n, "crc_fail": crc_fail, "resync_bytes": resync,
        "verdict": [], "notes": [],
    }

    def add(level, msg):
        result["verdict"].append("%s %s" % (level, msg))

    if n == 0:
        if total_bytes[0] == 0:
            add("[FAIL]", "零字节：电控根本没发数据")
            result["notes"] += [
                "确认下位机在发（示波器/逻辑分析仪量 TX），以及 TX-RX 是否交叉、GND 是否共地",
                "确认设备节点对应的是这颗 USB 转串口（ls -l /dev/serial/by-id/）",
            ]
        else:
            add("[FAIL]", "收到 %d 字节但 0 个合法帧" % total_bytes[0])
            if crc_fail > 0:
                result["notes"].append("有帧头但 CRC 全错 → CRC 参数不一致（初值/反射/有无最终异或）或位错")
            else:
                result["notes"].append("连帧头都没有 → 波特率不匹配，或电控发的不是这套协议")
            result["notes"].append("换波特率再试：--baud 9600 / 115200 / 921600 / 1000000")
        print_report(result, args.json)
        return 2

    # 帧率 / 间隔（离线回放时没有真实时间轴，跳过）
    fps = gap_med = gap_max = 0.0
    stalls = 0
    if online:
        span = frames[-1][0] - frames[0][0]
        fps = (n - 1) / span if span > 1e-6 else 0.0
        gaps = [(frames[i + 1][0] - frames[i][0]) * 1000 for i in range(n - 1)]
        gaps_sorted = sorted(gaps)
        gap_med = gaps_sorted[len(gaps_sorted) // 2] if gaps_sorted else 0.0
        gap_max = gaps_sorted[-1] if gaps_sorted else 0.0
        stalls = sum(1 for g in gaps if g > max(3 * gap_med, 20))

    # 四元数 / 角度
    qnorm = [math.sqrt(sum(c * c for c in f["q"])) for _, f in frames]
    qnorm_dev = max(abs(v - 1.0) for v in qnorm)
    eulers = [ypr_from_quat(*f["q"]) for _, f in frames]

    # 单位判定：拿 yaw 偏离 0 的样本比 |state-度| 与 |state-弧度|
    def wrap(d):
        while d > 180:
            d -= 360
        while d < -180:
            d += 360
        return d

    deg_err, rad_err, samples = [], [], 0
    for (_, f), (qyaw, _, _) in zip(frames, eulers):
        yaw_deg = math.degrees(qyaw)
        if abs(yaw_deg) < 5:      # 接近 0 时分不出单位
            continue
        samples += 1
        deg_err.append(abs(wrap(f["yaw"] - yaw_deg)))
        rad_err.append(abs(wrap(f["yaw"] - math.radians(yaw_deg))))

    unit = None
    if samples >= 5:
        e_deg = sum(deg_err) / len(deg_err)
        e_rad = sum(rad_err) / len(rad_err) * 57.3      # 统一换算成"度"再比
        if e_deg < 3.0 and e_rad > 10.0:
            unit = "deg"
        elif e_rad < 3.0 and e_deg > 10.0:
            unit = "rad"
        elif e_deg < 3.0 and e_rad < 3.0:
            unit = "ambig"
        else:
            unit = "mismatch"
        result["unit_err_deg"] = round(e_deg, 2)
        result["unit_err_rad"] = round(e_rad, 2)

    modes = {}
    for _, f in frames:
        modes[f["mode"]] = modes.get(f["mode"], 0) + 1
    speeds = [f["bullet_speed"] for _, f in frames]
    counts = [f["bullet_count"] for _, f in frames]
    bcount_wrap = sum(1 for i in range(n - 1) if counts[i + 1] < counts[i])

    result.update({
        "fps": round(fps, 1), "gap_median_ms": round(gap_med, 2),
        "gap_max_ms": round(gap_max, 2), "stalls": stalls,
        "crc_fail_rate": round(crc_fail / max(crc_fail + n, 1), 4),
        "qnorm_max_dev": round(qnorm_dev, 5),
        "yaw_range": [round(math.degrees(min(e[0] for e in eulers)), 1),
                      round(math.degrees(max(e[0] for e in eulers)), 1)],
        "pitch_range": [round(math.degrees(min(e[1] for e in eulers)), 1),
                        round(math.degrees(max(e[1] for e in eulers)), 1)],
        "modes": {MODE_NAME.get(k, "非法%d" % k): v for k, v in modes.items()},
        "bullet_speed": [round(min(speeds), 2), round(max(speeds), 2)],
        "bullet_count": [int(min(counts)), int(max(counts))],
        "unit": unit,
    })

    # ---------------- 判定
    if not online:
        add("[OK]", "离线回放 %d 帧，字节流可完整切帧" % n)
    elif fps >= 100:
        add("[OK]", "帧率 %.0f Hz，够 100Hz 控制回路用" % fps)
    elif fps >= 50:
        add("[WARN]", "帧率 %.0f Hz：能跑，但相机 60fps 以上时 q(t) 插值会频繁外推" % fps)
    else:
        add("[WARN]", "帧率仅 %.0f Hz：过低，云台会觉得指令一顿一顿的" % fps)

    if not online:
        pass
    elif gap_max < 3 * max(gap_med, 1) and stalls == 0:
        add("[OK]", "帧间隔稳定（中位 %.2f ms，最大 %.2f ms）" % (gap_med, gap_max))
    else:
        add("[WARN]", "帧间隔抖动大：中位 %.2f ms / 最大 %.2f ms，>3×中位的断点 %d 次"
            % (gap_med, gap_max, stalls))

    crc_rate = crc_fail / max(crc_fail + n, 1)
    if crc_rate < 0.001:
        add("[OK]", "CRC 通过率 %.2f%%" % (100 * (1 - crc_rate)))
    else:
        add("[FAIL]", "CRC 失败 %d 帧（%.1f%%）——参数或线路有问题"
            % (crc_fail, 100 * crc_rate))
        r_notes = [
            "逐项对：poly 0x8408（0x1021 反射）、初值 0xFFFF、refin/refout=true、xorout=0x0000",
            "对应标准名 CRC-16/MCRF4XX。STM32 HAL 的 CRC 外设默认不反射，直接算会对不上",
            "发送端把 crc 按小端放在帧尾，覆盖帧头到 bullet_count 共 41 字节",
        ]
        result["notes"] += r_notes

    if qnorm_dev < 1e-3:
        add("[OK]", "四元数模长偏差 %.1e（正常）" % qnorm_dev)
    else:
        add("[FAIL]", "四元数模长偏差 %.1e：CBoard 侧阈值是 1e-2，超了会被丢并刷 Invalid q" % qnorm_dev)

    if unit == "deg":
        add("[WARN]", "下位机 yaw/pitch 是**度**（state.yaw 与 q 反算角度一致，误差 %.2f°）" % result["unit_err_deg"])
        result["notes"] += [
            "源码把 GimbalState.yaw 直接当弧度用（buff_aimer.cpp:127 的 limit_rad(yaw - gs.yaw)、",
            "auto_buff_debug_mpc.cpp:140 的 gs.yaw * 57.3 都假定弧度）。若下位机发度：",
            "  · 自瞄主路（planner）不受影响——它只用 bullet_speed，yaw 是绝对角直接下发；",
            "  · 打符的 yaw_acc 前馈会差 57 倍 → 建议下位机改成发弧度，或改 read_thread 乘 M_PI/180。",
        ]
    elif unit == "rad":
        add("[OK]", "下位机 yaw/pitch 是**弧度**（与代码内部用法一致，误差 %.2f°）" % result["unit_err_rad"])
    elif unit == "mismatch":
        add("[FAIL]", "state.yaw 和四元数对不上（度假设差 %.0f°、弧度假设差 %.0f°）"
            % (result["unit_err_deg"], result["unit_err_rad"]))
        result["notes"] += [
            "可能 1：下位机的 q 与 yaw 不同源（q 来自 IMU，yaw 来自编码器/步进计数）→ 电控要保证两者同一零点",
            "可能 2：yaw 有固定零偏 → 先让云台指正前方，看 q 反算 yaw 是否为 0、state.yaw 是否为 0",
            "可能 3：state.yaw 单位既不是度也不是弧度（比如 0.01° 或 编码器计数）→ 必须让电控明确",
        ]
    else:
        add("[WARN]", "云台几乎没动（yaw 全在 ±5° 内），单位判定不出来——让电控把云台转 30° 再测一次")

    if any(k.startswith("非法") for k in result["modes"]):
        add("[FAIL]", "mode 出现非法值：%s（只有 0/1/2/3）" % result["modes"])

    bs_lo, bs_hi = result["bullet_speed"]
    if 10 <= bs_lo and bs_hi <= 25:
        add("[OK]", "弹速 %.1f~%.1f m/s，落在 planner 可用区间 [10, 25]" % (bs_lo, bs_hi))
    else:
        add("[FAIL]", "弹速 %.1f~%.1f m/s 超出 [10, 25]：planner.cpp:31 会**静默改成 22**，弹道全错还看不出原因"
            % (bs_lo, bs_hi))

    if bcount_wrap:
        add("[WARN]", "bullet_count 有 %d 次回绕（正常，16 位计数）" % bcount_wrap)

    print_report(result, args.json)
    return 0 if not any(v.startswith("[FAIL]") for v in result["verdict"]) else 1


def print_report(r, as_json):
    if as_json:
        import json
        print(json.dumps(r, ensure_ascii=False, indent=2))
        return
    print("=" * 62)
    print("串口链路体检  %s @ %d" % (r["port"], r["baud"]))
    print("采样 %.1fs  收到 %d 字节 / %d 帧" % (r["seconds"], r["bytes"], r["frames"]))
    print("-" * 62)
    for line in r["verdict"]:
        print(" ", line)
    if r["notes"]:
        print("-" * 62)
        for line in r["notes"]:
            print(" ", line)
    print("=" * 62)


if __name__ == "__main__":
    sys.exit(main())
