#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""功能4 配套：命令行体检 —— 到底"能不能收""能不能发"，不看 Foxglove 也能判。

三个层次，按需选：

    ./io_check.py               只读 2 秒，回答「收得到吗」
    ./io_check.py --tx-test    读 → 发一帧「原地保持」→ 再读，回答「发得通吗」
    ./io_check.py --scan       8 档波特率逐个试，找出能出帧的那档

--tx-test 为什么是"原地保持"
---------------------------
下发的 yaw/pitch 直接填下位机刚发上来的 raw 值，mode 填 1（控制但不打弹），
所以云台的目标就是它现在的位置 —— 不会甩、不会打弹，但仍然能让下位机
的 mode 从 0 变成 1。**mode 变了，就是"我们的字节确实被它收到并接受了"最强的证据。**

如果它的 mode 本来就不是 0（正在自瞄），那就没有"变 1"可看，退而判
「下发期间上行帧率不掉、CRC 错不增」，说明双向没互相干扰。

退出码：0 OK / 1 打不开 / 2 零字节 / 3 有字节但无合法帧 / 4 收到帧但下发无回显
"""

import argparse
import json
import os
import select
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import proto          # noqa: E402
import serial_io      # noqa: E402  复用它的 SerialLink（滑窗/CRC 与 Foxglove 侧完全一致）

MODE_NAMES = proto.MODE_NAME
BAUDS = [921600, 460800, 230400, 115200, 57600, 38400, 19200, 9600]


def collect(link, seconds):
    """在 seconds 内持续读，返回 (新增帧数, 新增字节数)。"""
    f0, b0 = link.n_frames, link.n_bytes
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        try:
            r, _, _ = select.select([link.fd], [], [], 0.02)
        except (OSError, ValueError):
            break
        if not r:
            continue
        chunk = link.read_chunk()
        if chunk:
            link.take(link.feed(chunk), time.monotonic())
    return link.n_frames - f0, link.n_bytes - b0


def verdict(link, n_new, b_new, secs):
    if link.n_bytes == 0:
        return 2, "下位机没有数据", (
            "整段采样一个字节都没收到。检查：下位机是否上电/在发、TX/RX 是否接反、"
            "线是否只充电不通数据")
    if link.n_frames == 0:
        return 3, "收到字节但凑不出合法帧（波特率多半不对）", (
            f"共 {link.n_bytes} 字节，无任何 CRC16 通过的帧。用 --scan 找正确速率")
    return 0, "OK", f"{n_new / max(secs, 1e-6):.1f} Hz，{secs:.1f}s 收到 {n_new} 帧，CRC 全过"


def main():
    ap = argparse.ArgumentParser(
        description="串口收发体检（只读 / 收发双向）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""示例:
  ./io_check.py                          # 只读 2 秒
  ./io_check.py --tx-test                # 收发双向验证（会让云台原地保持约 0.5 秒）
  ./io_check.py --scan                   # 扫 8 档波特率
  ./io_check.py --json                   # 机器可读，供脚本取结论
""")
    ap.add_argument("-p", "--port", default="/dev/gimbal")
    ap.add_argument("-b", "--baud", type=int, default=115200)
    ap.add_argument("-t", "--seconds", type=float, default=2.0, help="只读采样时长")
    ap.add_argument("--tx-test", action="store_true",
                    help="额外做一次主动下发验证（mode=1 原地保持，不开火）")
    ap.add_argument("--tx-seconds", type=float, default=0.5,
                    help="下发持续时间，默认 0.5s")
    ap.add_argument("--scan", action="store_true", help="8 档速率逐个试")
    ap.add_argument("--json", action="store_true", help="输出 JSON")
    a = ap.parse_args()

    if not os.path.exists(a.port):
        msg = f"设备不存在: {a.port}"
        if a.json:
            print(json.dumps({"ok": False, "verdict": "device_missing", "port": a.port},
                             ensure_ascii=False))
        else:
            print(f"[check] {msg}")
            print("        确认: ls -l /dev/gimbal /dev/ttyUSB*")
        return 1

    # ---------------------------------------------------------------- 扫速率
    if a.scan:
        print(f"[check] 扫描 {len(BAUDS)} 档速率（每档 {a.seconds}s）")
        best = None
        rows = []
        try:
            link = serial_io.SerialLink(a.port, BAUDS[0], read_only=True)
        except SystemExit as e:
            print(f"[check] {e}")
            return 1
        except Exception as e:                      # noqa: BLE001
            print(f"[check] 打开失败: {e}")
            return 1
        try:
            for b in BAUDS:
                try:
                    link.sp.set_baud(b)
                except SystemExit as e:
                    print(f"  {b:>7d}  {e}")
                    continue
                f0, b0 = link.n_frames, link.n_bytes
                c0 = link.n_crc
                collect(link, a.seconds)
                nf, nb = link.n_frames - f0, link.n_bytes - b0
                tag = (f"{nf:5d} 帧 {nf / a.seconds:6.1f} Hz" if nf
                       else ("无字节" if nb == 0 else f"{nb} 字节但无整帧"))
                print(f"  {b:>7d}  {tag}")
                rows.append({"baud": b, "frames": nf, "bytes": nb})
                if nf and (best is None or nf > best["frames"]):
                    best = {"baud": b, "frames": nf, "bytes": nb}
        finally:
            link.close()

        if a.json:
            print(json.dumps({"ok": bool(best), "scan": rows,
                              "best_baud": best["baud"] if best else None},
                             ensure_ascii=False))
            return 0 if best else 3
        print()
        if best:
            print(f"[check] 下位机在发，正确速率 {best['baud']}，"
                  f"{best['frames'] / a.seconds:.1f} Hz")
            print(f"        C++ 侧改 io/serial/include/serial/serial.h 的默认值，"
                  f"或让下位机改成 115200")
            return 0
        print("[check] 8 档都凑不出合法帧 —— 不是速率问题，"
              "更像数据线只充电 / TX-RX 接反 / 下位机根本没在发")
        return 3

    # ---------------------------------------------------------------- 采集
    try:
        link = serial_io.SerialLink(a.port, a.baud, read_only=not a.tx_test)
    except SystemExit as e:
        print(f"[check] {e}")
        return 1
    except Exception as e:                          # noqa: BLE001
        print(f"[check] 打开 {a.port} 失败: {e}")
        return 1

    print(f"[check] {a.port} @ {a.baud} 8N1 "
          f"（{'收发双向' if a.tx_test else '只读'}）")
    try:
        n_new, b_new = collect(link, a.seconds)
        code, title, detail = verdict(link, n_new, b_new, a.seconds)
        rx_hz = n_new / max(a.seconds, 1e-6)
        base_mode = link.last_frame["mode"] if link.last_frame else -1
        base_yaw = link.last_frame["yaw"] if link.last_frame else 0.0
        base_pitch = link.last_frame["pitch"] if link.last_frame else 0.0
        base_cnt = link.last_frame["bullet_count"] if link.last_frame else 0

        result = {
            "ok": code == 0, "port": a.port, "baud": a.baud,
            "bytes": link.n_bytes, "frames": link.n_frames,
            "hz": round(rx_hz, 2), "crc_err": link.n_crc, "head_err": link.n_head,
            "verdict": title, "detail": detail,
        }

        # ------------------------------------------------------ 下发验证
        tx_info = None
        if a.tx_test and code == 0:
            deadline = time.monotonic() + a.tx_seconds
            period = 0.01
            next_t = time.monotonic()
            n_tx = 0
            # 原地保持：目标就是它自己当前的 raw 角，mode=1（控制、不开火）
            frame = proto.build_tx(1, base_yaw, 0, 0, base_pitch, 0, 0)
            crc0 = link.n_crc
            f0 = link.n_frames
            while time.monotonic() < deadline:
                now = time.monotonic()
                if now >= next_t:
                    link.write(frame, now)
                    n_tx += 1
                    next_t += period
                try:
                    r, _, _ = select.select([link.fd], [], [], 0.004)
                except (OSError, ValueError):
                    break
                if r:
                    chunk = link.read_chunk()
                    if chunk:
                        link.take(link.feed(chunk), time.monotonic())

            during_frames = link.n_frames - f0
            during_hz = during_frames / a.tx_seconds
            during_crc = link.n_crc - crc0
            seen_mode = link.last_frame["mode"] if link.last_frame else -1
            seen_cnt = link.last_frame["bullet_count"] if link.last_frame else 0

            # 立刻放行，别把云台留在被抓住的状态
            rel = proto.build_tx(0, 0, 0, 0, 0, 0, 0)
            for _ in range(5):
                link.write(rel, time.monotonic())
                time.sleep(0.01)
            collect(link, 0.3)
            after_mode = link.last_frame["mode"] if link.last_frame else -1

            if base_mode != 0:
                echoed = None
                reason = (f"下位机本来就是 mode={base_mode}"
                          f"({MODE_NAMES.get(base_mode, '?')})，没有「变 1」可对比")
            elif seen_mode == 1:
                echoed = True
                reason = "下发后下位机 mode 由 0 变 1 —— 它确实收到并接受了指令"
            else:
                echoed = False
                reason = (f"下发后下位机 mode 仍是 {seen_mode}，没有回显确认"
                          f"（有的下位机不回显 mode，这不能断定失败）")

            tx_info = {
                "sent_frames": n_tx, "sent_hz": round(n_tx / a.tx_seconds, 1),
                "write_err": link.write_err,
                "during_rx_hz": round(during_hz, 2),
                "during_crc_err": during_crc,
                "base_mode": base_mode, "mode_seen": seen_mode,
                "mode_after_release": after_mode,
                "echoed": echoed, "reason": reason,
                "bullet_count_before": base_cnt, "bullet_count_after": seen_cnt,
                "frame_hex": frame.hex(" "),
            }
            result["tx_test"] = tx_info
            # 收到帧、也发了，但下位机没任何反应 —— 单列一个退出码，别混在 OK 里
            if echoed is False:
                code = 4
                result["ok"] = False
                result["verdict"] = "收到帧，但下发没有回显"
                result["detail"] = reason

        link.close()
    except KeyboardInterrupt:
        link.close()
        return 130

    # ---------------------------------------------------------------- 输出
    if a.json:
        print(json.dumps(result, ensure_ascii=False))
        return code

    print(f"        字节 {result['bytes']}   合法帧 {result['frames']}"
          f"   CRC 错 {result['crc_err']}   帧头误判 {result['head_err']}")
    print(f"  [{' ok ' if code == 0 else 'fail'}] {title}")
    if detail:
        print(f"         {detail}")
    if code == 0:
        lf = link.last_frame
        print(f"         mode={lf['mode']}({MODE_NAMES.get(lf['mode'], '?')})  "
              f"raw yaw={lf['yaw']:.4f} pitch={lf['pitch']:.4f}  "
              f"弹速={lf['bullet_speed']:.2f} 弹数={lf['bullet_count']}")
    if tx_info:
        print()
        print(f"  [{' ok ' if tx_info['echoed'] else ' -- '}] 下发验证")
        print(f"         发了 {tx_info['sent_frames']} 帧 @ {tx_info['sent_hz']}Hz"
              f"（mode=1 原地保持），写失败 {tx_info['write_err']} 次")
        print(f"         下发期间上行 {tx_info['during_rx_hz']} Hz，"
              f"新增 CRC 错 {tx_info['during_crc_err']}")
        print(f"         {tx_info['reason']}")
        print(f"         下发帧: {tx_info['frame_hex']}")
        if tx_info["echoed"] is None and tx_info["during_crc_err"]:
            print("         ⚠ 下发期间出现 CRC 错：串口可能是半双工/有回环，"
                  "检查接线与下位机收发切换")
    if code == 3:
        print("         下一步：./io_check.py --scan")
    if code == 2:
        print("         下一步：确认下位机在发；用 cat 看有没有字节")
    return code


if __name__ == "__main__":
    sys.exit(main())
