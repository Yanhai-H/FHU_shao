#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""功能4 配套：主动向下位机下发一帧/一段指令。

两种玩法
--------
1) 走服务（推荐）：serial_io.py 正在跑，本脚本只发 JSON 指令给它，
   由它独占串口去写。好处是收发在同一个进程里，Foxglove 面板能立刻看到
   你发出去的指令和下位机的响应，形成闭环。

2) 直连（--direct）：serial_io.py 没开的时候，本脚本自己打开串口写。
   注意串口是独占资源，这时别再开别的程序（包括 C++ 主程序）。

安全约定
--------
· 默认 mode=1（控制云台、不开火）。mode=2 必须再加 --fire 才发得出去。
· 不带 -t 就是"一直发"，Ctrl-C 结束；退出前会补一帧 mode=0 放行云台。
· 想确认自己发的是什么字节：加 --print-bytes。

常用
----
    ./tx.py --status                       # 问一下服务在不在、收了多少帧
    ./tx.py --mode 1 --yaw 0 --pitch 0 -t 3      # 原地保持 3 秒（弧度）
    ./tx.py --deg --mode 1 --yaw 10 --pitch -3 -t 3   # 用度
    ./tx.py --mode 1 --rate 50                    # 一直发，Ctrl-C 停
    ./tx.py --stop                         # 立刻停发并放行
    ./tx.py --hex "53 50 00 00 00 00 00 ..."   # 原样下发（调协议用）
    ./tx.py --direct --port /dev/gimbal --mode 1 --yaw 0 -t 2
    ./tx.py -i                             # 交互式：打一行 "yaw pitch mode" 回车发
"""

import argparse
import json
import os
import socket
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import proto  # noqa: E402


def udp(req, host, port, timeout=1.5):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(timeout)
    try:
        s.sendto(json.dumps(req).encode(), (host, port))
    except OSError as e:
        return None, f"发不出去: {e}"
    try:
        data, _ = s.recvfrom(8192)
    except socket.timeout:
        return None, (f"{host}:{port} 没有响应 —— serial_io.py 没在跑？"
                      f"或它用的是别的 --ctrl-port")
    except OSError as e:
        return None, f"收不到响应: {e}"
    finally:
        s.close()
    try:
        return json.loads(data.decode("utf-8")), None
    except (UnicodeDecodeError, ValueError):
        return None, f"响应不是 JSON: {data[:80]!r}"


def show(resp, err):
    if err:
        print(f"[tx] ✗ {err}", file=sys.stderr)
        return 1
    mark = "ok " if resp.get("ok") else "fail"
    print(f"[tx] [{mark}] {resp.get('msg', '')}")
    st = resp.get("state")
    if st:
        print(f"[tx]   rx {st['rx_hz']} Hz / {st['rx_total']} 帧 / "
              f"{st['rx_bytes']} 字节 / CRC 错 {st['crc_err']}")
        print(f"[tx]   tx {'正在发' if st['tx_active'] else '未发'}"
              f" mode={st['tx_mode']} total={st['tx_total']}"
              f"  read_only={bool(st['read_only'])}")
        print(f"[tx]   ws:{st['ws_port']}  udp:{st['ctrl_port']}")
    return 0 if resp.get("ok") else 2


def build_payload(a):
    mode = a.mode
    if mode == 2 and not a.fire:
        print("[tx] ✗ mode=2 会真的开火。确认要发就再加 --fire", file=sys.stderr)
        return None
    req = {
        "cmd": "once" if a.once else "tx",
        "mode": mode,
        "yaw": a.yaw, "yaw_vel": a.yaw_vel, "yaw_acc": a.yaw_acc,
        "pitch": a.pitch, "pitch_vel": a.pitch_vel, "pitch_acc": a.pitch_acc,
        "rate": a.rate,
        "duration": a.duration,
        "unit": "deg" if a.deg else "rad",
    }
    if a.fire:
        req["fire_confirmed"] = True
    return req


# ---------------------------------------------------------------- 直连模式
def direct(a):
    """自己开串口写：不经过 serial_io.py。"""
    if not os.path.exists(a.port):
        print(f"[tx] ✗ 设备不存在: {a.port}", file=sys.stderr)
        return 1
    try:
        sp = proto.SerialPort(a.port, a.baud)
    except SystemExit as e:
        print(f"[tx] ✗ {e}", file=sys.stderr)
        return 1
    except Exception as e:                      # noqa: BLE001
        print(f"[tx] ✗ 打开 {a.port} 失败: {e}", file=sys.stderr)
        return 1

    frame = proto.build_tx(a.mode, a.yaw, a.yaw_vel, a.yaw_acc,
                           a.pitch, a.pitch_vel, a.pitch_acc)
    if a.print_bytes:
        print(f"[tx] {len(frame)} 字节: {frame.hex(' ')}")

    period = 1.0 / a.rate if a.rate > 0 else 0.0
    deadline = time.monotonic() + a.duration if a.duration > 0 else None
    n = 0
    print(f"[tx] 直连 {a.port} @ {a.baud}  mode={a.mode}"
          f"({'一直发' if not deadline else f'{a.duration}s'}，Ctrl-C 停)")
    try:
        while True:
            now = time.monotonic()
            if deadline and now >= deadline:
                break
            try:
                os.write(sp.fd, frame)
                n += 1
            except OSError as e:
                print(f"[tx] ✗ 写失败: {e}", file=sys.stderr)
                break
            if period <= 0:
                break
            time.sleep(period)
    except KeyboardInterrupt:
        pass
    finally:
        # 退出前放行，避免云台卡在最后一条指令上
        try:
            os.write(sp.fd, proto.build_tx(0, 0, 0, 0, 0, 0, 0))
            print("[tx] 已补发 mode=0 放行")
        except OSError:
            pass
        sp.close()
    print(f"[tx] 共发 {n} 帧")
    return 0


# ---------------------------------------------------------------- 交互模式
def interactive(a):
    print("[tx] 交互模式。输入: <yaw> <pitch> [mode]   例: 0 0 1")
    print("[tx] 回车 = 沿用上一次的值重发；输入 q 退出")
    yaw, pitch, mode = a.yaw, a.pitch, a.mode
    while True:
        try:
            line = input("yaw pitch [mode] > ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if line in ("q", "quit", "exit"):
            break
        if line:
            parts = line.replace(",", " ").split()
            try:
                if len(parts) >= 1:
                    yaw = float(parts[0])
                if len(parts) >= 2:
                    pitch = float(parts[1])
                if len(parts) >= 3:
                    mode = int(parts[2])
            except ValueError:
                print("[tx] 格式不对，例: 10 -3 1")
                continue
        req = {"cmd": "tx", "mode": mode, "yaw": yaw, "pitch": pitch,
               "rate": a.rate, "duration": 0,
               "unit": "deg" if a.deg else "rad"}
        resp, err = udp(req, a.host, a.ctrl_port)
        show(resp, err)
    resp, err = udp({"cmd": "stop"}, a.host, a.ctrl_port)
    show(resp, err)
    return 0


def main():
    p = argparse.ArgumentParser(
        description="向 MicroUSB 串口主动下发 VisionToGimbal 帧",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""示例:
  ./tx.py --status
  ./tx.py --mode 1 --yaw 0 --pitch 0 -t 3
  ./tx.py --deg --mode 1 --yaw 10 --pitch -3 --rate 50
  ./tx.py --stop
  ./tx.py --direct --port /dev/gimbal --mode 1 --yaw 0 --pitch 0 -t 2
""")
    p.add_argument("--mode", type=int, default=1, choices=(0, 1, 2),
                   help="0 不控制(放行) / 1 控云台不开火 / 2 控云台且开火（需 --fire）")
    p.add_argument("--yaw", type=float, default=0.0)
    p.add_argument("--pitch", type=float, default=0.0)
    p.add_argument("--yaw-vel", type=float, default=0.0, dest="yaw_vel")
    p.add_argument("--pitch-vel", type=float, default=0.0, dest="pitch_vel")
    p.add_argument("--yaw-acc", type=float, default=0.0, dest="yaw_acc")
    p.add_argument("--pitch-acc", type=float, default=0.0, dest="pitch_acc")
    p.add_argument("--rate", type=float, default=100.0,
                   help="下发频率 Hz，0 = 只发一帧")
    p.add_argument("-t", "--duration", type=float, default=0.0,
                   help="持续秒数，0 = 一直发到 Ctrl-C")
    p.add_argument("--deg", action="store_true",
                   help="yaw/pitch 按度解释（只影响 Foxglove 显示，字节里原样）")
    p.add_argument("--fire", action="store_true",
                   help="允许 mode=2（会真的开火）")
    p.add_argument("--once", action="store_true", help="只发一帧")
    p.add_argument("--stop", action="store_true", help="停止连续下发并放行")
    p.add_argument("--status", action="store_true", help="查询状态")
    p.add_argument("--hex", default=None, help="原样下发的十六进制字节")
    p.add_argument("--print-bytes", action="store_true", dest="print_bytes",
                   help="打印构造出来的字节（核对用）")
    p.add_argument("-i", "--interactive", action="store_true", help="交互式下发")
    p.add_argument("--direct", action="store_true",
                   help="自己开串口写（不用 serial_io.py）")
    p.add_argument("--port", default="/dev/gimbal", help="--direct 时的串口设备")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--host", default="127.0.0.1", help="UDP 控制目标地址")
    p.add_argument("--ctrl-port", type=int, default=9872, help="UDP 控制端口")
    a = p.parse_args()

    # ---- 直连：不需要服务
    if a.direct:
        if a.mode == 2 and not a.fire:
            print("[tx] ✗ mode=2 会真的开火。确认要发就再加 --fire", file=sys.stderr)
            return 2
        return direct(a)

    # ---- 其余都走 UDP 服务
    if a.status:
        resp, err = udp({"cmd": "status"}, a.host, a.ctrl_port)
        return show(resp, err)
    if a.stop:
        resp, err = udp({"cmd": "stop"}, a.host, a.ctrl_port)
        return show(resp, err)
    if a.hex:
        resp, err = udp({"cmd": "raw", "hex": a.hex}, a.host, a.ctrl_port)
        return show(resp, err)
    if a.interactive:
        return interactive(a)

    req = build_payload(a)
    if req is None:
        return 2
    if a.print_bytes:
        frame = proto.build_tx(a.mode, a.yaw, a.yaw_vel, a.yaw_acc,
                               a.pitch, a.pitch_vel, a.pitch_acc)
        print(f"[tx] {len(frame)} 字节: {frame.hex(' ')}")
    resp, err = udp(req, a.host, a.ctrl_port)
    return show(resp, err)


if __name__ == "__main__":
    sys.exit(main())
