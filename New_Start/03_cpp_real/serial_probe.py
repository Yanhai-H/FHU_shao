#!/usr/bin/python3
"""启动前串口预检：判定下位机到底有没有在发可解析的帧。

为什么需要它
------------
io::Gimbal 的 read_thread 在收不到数据时是这样跑的（io/gimbal/gimbal.cpp:130-170）：

    read_timeout 全为 0  ->  read() 立刻返回，读不满就 false
    失败只做 error_count++，循环里**没有 sleep**
    5000 次打满 -> reconnect(): close() -> sleep(1s) -> open()

于是「下位机没数据」会表现为：
    · 毫秒级刷满 5000 次，立刻触发重连
    · 重连里 close() 之后整整睡 1 秒，这 1 秒内主线程每 10ms 一次 send() 全部抛
      PortNotOpenedException  ->  你看到的一屏
      "Failed to write serial: PortNotOpenedException"

也就是说：**满屏的 write 失败是重连的副产品，真正的原因是 read 收不到东西。**

本工具在启动 C++ 之前先用 2~3 秒直接读串口，把原因讲清楚：
    0 字节          -> 下位机没发 / 线没插好 / TX-RX 接反
    有字节但无整帧  -> 波特率不对（字节错位，永远凑不出合法 CRC）
    有合法帧        -> OK，打印帧率和反解角度

只读，不写一个字节。退出码：0=OK 1=打不开 2=零字节 3=有字节无帧

用法
----
    ./serial_probe.py                          # 默认 /dev/gimbal @115200，2 秒
    ./serial_probe.py -p /dev/ttyUSB0 -b 921600 -t 3
    ./serial_probe.py --scan                   # 8 档速率逐个试，找出能出帧的那档
    ./serial_probe.py --json                   # 机器可读，供 start.sh 取结论
"""

import argparse
import importlib.util
import json
import os
import sys
import time

GIMBAL_LIVE = "/home/feihu/sp_vision_25/tools/gimbal_live.py"


def load_protocol():
    """复用 tools/gimbal_live.py 的协议实现。

    帧格式与 CRC 是和 C++ io/gimbal/gimbal.hpp 逐字节对齐过的，
    这里重写一份只会产生两个会各自漂移的实现。
    """
    spec = importlib.util.spec_from_file_location("_gimbal_live", GIMBAL_LIVE)
    if spec is None or spec.loader is None or not os.path.exists(GIMBAL_LIVE):
        sys.exit(f"[probe] 找不到协议模块: {GIMBAL_LIVE}")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


GL = load_protocol()
FRAME_LEN = GL.FRAME_LEN
BAUD_CANDIDATES = GL.BAUD_CANDIDATES


def sample(port, baud, seconds, verbose=False):
    """在给定波特率下采样一段时间，返回统计字典。"""
    try:
        sp = GL.SerialPort(port, baud)
    except SystemExit as e:
        return {"ok": False, "open_error": str(e)}
    except Exception as e:                       # 非 tty 设备 / termios 不支持该速率
        return {"ok": False, "open_error": f"[probe] 打开 {port} 失败: {e}"}

    n_bytes = 0
    n_head = 0
    frames = []
    keep = bytearray()
    t0 = time.time()
    first_raw = b""

    try:
        while time.time() - t0 < seconds:
            chunk = sp.read_available(4096)
            if not chunk:
                time.sleep(0.002)
                continue
            n_bytes += len(chunk)
            if not first_raw:
                first_raw = chunk[:16]
            keep.extend(chunk)

            # 滑窗找 'SP' 头，再按 43 字节整帧校验 CRC
            while True:
                i = keep.find(b"SP")
                if i < 0:
                    keep.clear()
                    break
                if i:
                    del keep[:i]
                if len(keep) < FRAME_LEN:
                    break
                cand = bytes(keep[:FRAME_LEN])
                info = GL.parse_frame(cand)
                if info is not None:
                    n_head += 1
                    if len(frames) < 200000:
                        frames.append(info)
                    del keep[:FRAME_LEN]
                else:
                    del keep[:1]      # 假头，跳过 1 字节继续找
    finally:
        sp.close()

    dt = max(1e-6, time.time() - t0)
    res = {
        "ok": True,
        "port": port,
        "baud": baud,
        "seconds": round(dt, 2),
        "bytes": n_bytes,
        "frames": len(frames),
        "hz": round(len(frames) / dt, 1),
        "first_raw_hex": first_raw.hex(" "),
    }
    if frames:
        last = frames[-1]
        yaw, pitch, _ = GL.quat_to_deg(last["q"])
        res.update({
            "mode": last["mode"],
            "quat_yaw_deg": round(yaw, 2),
            "quat_pitch_deg": round(pitch, 2),
            "yaw_raw": round(last["yaw"], 4),
            "pitch_raw": round(last["pitch"], 4),
            "bullet_speed": round(last["bullet_speed"], 2),
            "bullet_count": last["bullet_count"],
        })
    return res


MODE_NAMES = {0: "IDLE", 1: "AUTO_AIM", 2: "SMALL_BUFF", 3: "BIG_BUFF"}


def verdict(r):
    """把统计翻译成人话 + 退出码。"""
    if not r.get("ok"):
        return 1, "打不开串口", r.get("open_error", "").replace("[live] ", "")
    if r["bytes"] == 0:
        return 2, "下位机没有数据", (
            "整段采样一个字节都没收到。检查：下位机是否上电/在发、"
            "TX/RX 是否接反、线是否只充电不通数据"
        )
    if r["frames"] == 0:
        return 3, "收到字节但凑不出合法帧（波特率多半不对）", (
            f"共 {r['bytes']} 字节，无任何 CRC16 通过的帧。"
            f"前 16 字节: {r['first_raw_hex']}。用 --scan 找出正确速率"
        )
    return 0, "OK", f"{r['hz']} Hz，{r['seconds']}s 收到 {r['frames']} 帧，CRC 全过"


def main():
    ap = argparse.ArgumentParser(add_help=True, description="启动前串口预检（只读）")
    ap.add_argument("-p", "--port", default="/dev/gimbal")
    ap.add_argument("-b", "--baud", type=int, default=115200,
                    help="C++ io::Gimbal 用的是 serial.h 默认值，当前为 115200")
    ap.add_argument("-t", "--seconds", type=float, default=2.0)
    ap.add_argument("--scan", action="store_true", help="8 档速率逐个试")
    ap.add_argument("--json", action="store_true", help="输出 JSON")
    a = ap.parse_args()

    if not os.path.exists(a.port):
        if a.json:
            print(json.dumps({"ok": False, "verdict": "device_missing", "port": a.port},
                             ensure_ascii=False))
        else:
            print(f"[probe] 设备不存在: {a.port}")
            print("        先确认 /dev/gimbal 或 /dev/ttyUSB0：ls -l /dev/gimbal /dev/ttyUSB*")
        return 1

    if a.scan:
        print(f"[probe] 扫描 {len(BAUD_CANDIDATES)} 档速率（每档 {a.seconds}s，总共约 "
              f"{len(BAUD_CANDIDATES) * (a.seconds + 0.15):.0f}s）")
        best = None
        rows = []
        for b in BAUD_CANDIDATES:
            r = sample(a.port, b, a.seconds)
            if not r.get("ok"):
                print(f"  打不开: {r.get('open_error')}")
                return 1
            tag = f"{r['frames']:5d} 帧 {r['hz']:6.1f} Hz" if r["frames"] else \
                  ("无字节" if r["bytes"] == 0 else f"{r['bytes']} 字节但无整帧")
            print(f"  {b:>7d}  {tag}")
            rows.append(r)
            if r["frames"] and (best is None or r["frames"] > best["frames"]):
                best = r

        if a.json:
            print(json.dumps({"ok": bool(best), "scan": rows,
                              "best_baud": best["baud"] if best else None},
                             ensure_ascii=False))
            return 0 if best else 3
        print()
        if best:
            print(f"[probe] 结论：下位机在发，正确速率 {best['baud']}，{best['hz']} Hz")
            print(f"        C++ 侧要跟着改：io/serial/include/serial/serial.h 的默认波特率，"
                  f"或让下位机改成 C++ 现在用的 115200")
            return 0
        print("[probe] 结论：8 档速率都凑不出合法帧 —— 不是速率问题，")
        print("        更像是数据线只充电、TX/RX 接反、或下位机根本没在发")
        return 3

    r = sample(a.port, a.baud, a.seconds)
    code, title, detail = verdict(r)

    if a.json:
        out = dict(r)
        out.update({"verdict": title, "detail": detail, "exit": code})
        print(json.dumps(out, ensure_ascii=False))
        return code

    print(f"[probe] {a.port} @ {a.baud}  采样 {r.get('seconds', a.seconds)}s（只读）")
    if code != 1:
        print(f"        字节 {r.get('bytes', 0)}   合法帧 {r.get('frames', 0)}"
              f"   {r.get('hz', 0)} Hz")
    mark = "OK  " if code == 0 else "FAIL"
    print(f"  [{mark}] {title}")
    if detail:
        print(f"         {detail}")
    if code == 0:
        print(f"         mode={r['mode']}({MODE_NAMES.get(r['mode'], '?')})  "
              f"四元数反解 yaw={r['quat_yaw_deg']}°  pitch={r['quat_pitch_deg']}°")
        print(f"         原始字段 yaw={r['yaw_raw']}  pitch={r['pitch_raw']}  "
              f"弹速={r['bullet_speed']}  弹数={r['bullet_count']}")
        print("         注意：原始 yaw/pitch 的单位由下位机决定，四元数反解一定是度")
    elif code == 3:
        print("         下一步：./serial_probe.py --scan")
    elif code == 2:
        print("         下一步：确认下位机在发数据；用 cat 看有没有字节")
    return code


if __name__ == "__main__":
    sys.exit(main())
