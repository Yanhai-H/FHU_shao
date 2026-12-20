#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""go.py —— 定点移动：给一个 map 系坐标，车自己走过去，到了自动停下。

用法
    /usr/bin/python3 go.py 1.5 -0.4                # 走到 (1.5, -0.4)
    /usr/bin/python3 go.py 1.5 -0.4 --timeout 60   # 单点最多走 60 秒
    /usr/bin/python3 go.py --tour 1,0 1,1 0,1      # 依次走三个点（巡逻）
    /usr/bin/python3 go.py --loop 1,0 1,1          # 巡逻，走完最后一点回到第一点
    /usr/bin/python3 go.py -i                      # 交互：反复输入 "x y"
    /usr/bin/python3 go.py --stop                  # 立刻停车并清目标

坐标是 **map 系**（雷达首次成功定位处为原点，x 为当时正前方，单位米）。
到点后不再发速度：Python 侧判定 dist ≤ arrive(0.35 m) → mode=0，车停下。

为什么还要连 WebSocket
    目标点一条 UDP 就发出去了，但"到了没有"只有 /nav/status 知道。
    连不上不影响下发，只是看不到进度、也没法判断到达。

退出码：0 到达 / 2 超时 / 3 被取消 / 4 服务不在
"""

import argparse
import json
import math
import os
import socket
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))          # 仓库根（_run/ 在这里）


# --------------------------------------------------------------- 目标点下发
def send_goal(x, y, port=9876, host="127.0.0.1"):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.sendto(json.dumps({"x": float(x), "y": float(y)}).encode(), (host, port))
    finally:
        s.close()


def send_clear(port=9876, host="127.0.0.1"):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.sendto(json.dumps({"clear": True}).encode(), (host, port))
    finally:
        s.close()


# ------------------------------------------------------- 纯逻辑（可单测，不碰网络）
def goal_match(status, target, tol=0.25):
    """状态里的 goal 是不是我刚发的那个点。

    刚发完目标、服务端还没处理的头几百毫秒里，/nav/status 里躺着的是**上一个**目标，
    它的 goal_dist 可能是 0.1 → 会误判"已到达"。必须先确认 goal 对得上。
    """
    g = status.get("goal")
    if not g or target is None:
        return False
    return abs(float(g[0]) - float(target[0])) <= tol and abs(float(g[1]) - float(target[1])) <= tol


def pose_dist(status, target):
    """当前位姿到目标的直线距离（米）。位姿是 map 系，2 Hz 左右更新。"""
    pose = status.get("pose")
    if not pose or len(pose) < 2 or target is None:
        return None
    try:
        return math.hypot(float(pose[0]) - float(target[0]), float(pose[1]) - float(target[1]))
    except (TypeError, ValueError):
        return None


def is_arrived(status, target, arrive=0.35):
    """到达判定要三条都试。

    只认 goal_dist 不够：服务端到点时会走 `Navigator.replan()` 的
    `self.goal = None` + `guide = "已到达目标"` —— 此时 status 里 **goal 和 goal_dist
    都是 None**，只靠 goal_dist 会一直等到超时。
    """
    guide = status.get("guide") or ""
    d = status.get("goal_dist")
    if goal_match(status, target) and d is not None and float(d) <= arrive:
        return True
    pd = pose_dist(status, target)
    # 位姿已经到点，并且"目标确实生效过"或"服务端明说已到达"才算，
    # 否则一条历史遗留的 "已到达目标" 会在刚发目标时误判。
    if pd is not None and pd <= arrive:
        return goal_match(status, target) or "已到达" in guide
    return False


def fmt_line(status, target, elapsed):
    """一行进度：位姿 / 剩余 / 路径长度 / 建议速度 / 导航提示"""
    pose = status.get("pose") or [0, 0, 0]
    yaw = float(pose[2]) * 57.2957795 if len(pose) > 2 else 0.0
    d = status.get("goal_dist")
    if d is None:
        d = pose_dist(status, target)      # goal_dist 为 None 时用位姿算，别显示 "?"
    dist = "  ?  " if d is None else "%5.2f" % d
    return ("[%5.1fs] 位姿(%5.2f,%5.2f) yaw%+5.1f°  剩余 %sm  路径%4.1fm  "
            "vx%+.2f vy%+.2f w%+.2f  %s"
            % (elapsed, float(pose[0]), float(pose[1]), yaw, dist,
               float(status.get("path_len") or 0.0),
               float(status.get("vx") or 0.0), float(status.get("vy") or 0.0),
               float(status.get("w") or 0.0),
               status.get("guide") or status.get("state") or ""))


def guess_ws_port(explicit=None):
    if explicit:
        return int(explicit)
    for p in (os.path.join(ROOT, "_run", "ws_port"), os.path.join(HERE, "_run", "ws_port")):
        try:
            with open(p) as f:
                return int(f.read().strip())
        except (OSError, ValueError):
            continue
    return 8765


# ------------------------------------------------------------------ WS 订阅
class StatusFeed:
    """订阅 /nav/status，只保留最新一条。连不上就降级（不阻断目标下发）。"""

    def __init__(self, host, port, timeout=3.0):
        self.ok = False
        self.err = ""
        self.latest = None
        self._c = None
        self._sid = {}
        self._sub = {}
        self._want = {"/nav/status", "/nav/scene"}
        try:
            from ws_probe import WSClient
            self._mod = __import__("ws_probe")
            self._c = WSClient(host, port, timeout=timeout)
            self.ok = True
        except Exception as e:                      # noqa: BLE001
            self.err = str(e)
        # 建连后马上把订阅发出去：等 advertise 太慢（要等它推过来），
        # 而且 /nav/status 是 JSON 通道，服务端一定在通道表里。
        if self.ok:
            self._subscribe_known()

    def _subscribe_known(self, budget=1.0):
        """先读 advertise 拿 channelId；读不到就退化成只收帧（无法订阅）。"""
        deadline = time.time() + budget
        while time.time() < deadline:
            try:
                op, pl = self._c.recv(deadline)
            except Exception as e:                  # noqa: BLE001
                self.ok, self.err = False, str(e)
                return
            if pl is None:
                continue
            if op == 1:
                try:
                    msg = json.loads(pl)
                except ValueError:
                    continue
                if isinstance(msg, dict) and msg.get("op") == "advertise":
                    self._subscribe(msg)
                    return

    def pump(self, budget=0.25):
        """收一批消息，返回是否收到新状态。"""
        if not self.ok:
            return False
        got = False
        deadline = time.time() + budget
        while time.time() < deadline:
            try:
                op, pl = self._c.recv(deadline)
            except Exception as e:                  # noqa: BLE001
                self.ok, self.err = False, str(e)
                return False
            if pl is None:
                break
            # 关键：数据帧是 WebSocket **opcode 2（二进制）**，不是 1。
            # 服务端把每个消息包成 0x01(消息类型) + sid(u32) + ts(u64) + JSON。
            # 只有 advertise/serverInfo 这类控制消息才是 opcode 1 的文本帧。
            if op == 1:
                try:
                    msg = json.loads(pl)
                except ValueError:
                    continue
                if isinstance(msg, dict) and msg.get("op") == "advertise":
                    self._subscribe(msg)
            elif op == 2:
                r = self._mod.parse_server_binary(pl)
                if not r:
                    continue
                sid, _ts, data = r
                if self._sub.get(sid) != "/nav/status":
                    continue
                try:
                    self.latest = json.loads(data)
                    got = True
                except ValueError:
                    pass
        return got

    def _subscribe(self, adv):
        subs, sid = [], 100
        for ch in adv.get("channels", []):
            if ch.get("topic") in self._want:
                self._sub[sid] = ch["topic"]      # 订阅必须用 channelId，不是 topic
                subs.append({"id": sid, "channelId": ch["id"]})
                sid += 1
        if subs:
            self._c.send_text(json.dumps({"op": "subscribe", "subscriptions": subs}))


# ------------------------------------------------------------------ 单点导航
def navigate(x, y, args, feed, label=""):
    """走到 (x,y)，阻塞直到到达/超时/取消。返回 0 到达 / 2 超时 / 3 取消。"""
    target = (float(x), float(y))
    send_goal(x, y, args.goal_port, args.goal_host)
    print("\n→ %s目标 (%.2f, %.2f)" % (label, x, y), flush=True)

    t0 = time.time()
    last_print = 0.0
    no_path_since = None
    warned_no_path = False
    seen_goal = False       # 是否已经在状态里看到"我发的这个目标"
    while True:
        elapsed = time.time() - t0
        if elapsed > args.timeout:
            print("\n[超时] %.0f 秒没到 (%.2f, %.2f)" % (args.timeout, x, y), flush=True)
            return 2
        feed.pump(0.25)
        st = feed.latest
        if st is not None:
            match = goal_match(st, target)
            if match:
                seen_goal = True
            # 先判到达：服务端到点后会把 goal 清成 None（replan 里就是这么写的），
            # 所以"goal 变 None"既可能是到达、也可能是被取消 —— 看 guide 区分。
            if is_arrived(st, target, args.arrive):
                print("\n[到达] (%.2f, %.2f) 用时 %.1fs%s"
                      % (x, y, elapsed,
                         "" if st.get("goal_dist") is None
                         else "，剩余 %.2fm" % float(st["goal_dist"])), flush=True)
                return 0
            if seen_goal and st.get("goal") is None and "已到达" not in (st.get("guide") or ""):
                print("\n[取消] 服务端已清空目标（%s）" % (st.get("guide") or ""), flush=True)
                return 3
            # 有目标但没路径：多半是目标落在未建图区域，或净空不足 —— 早点说清楚
            if goal_match(st, target) and not float(st.get("path_len") or 0.0):
                if no_path_since is None:
                    no_path_since = elapsed
                elif not warned_no_path and elapsed - no_path_since > 3.0:
                    warned_no_path = True
                    print("\n[提示] 规划不出路径：%s" % (st.get("guide") or "未知原因"), flush=True)
                    print("       目标可能在建图范围外/墙后。先在 Foxglove 的 map 面板看地图，"
                          "或把目标改到已探明区域。", flush=True)
            else:
                no_path_since = None
                warned_no_path = False
            if elapsed - last_print >= args.period:
                print(fmt_line(st, target, elapsed), flush=True)
                last_print = elapsed
        elif elapsed - last_print >= args.period:
            print("[%5.1fs] 等 /nav/status…（连不上可视化服务？目标仍已发出）" % elapsed, flush=True)
            last_print = elapsed


# ------------------------------------------------------------------ 主流程
def parse_points(strs):
    pts = []
    for s in strs:
        parts = s.replace("，", ",").replace(" ", ",").split(",")
        parts = [p for p in parts if p]
        if len(parts) != 2:
            raise SystemExit("点格式应为 x,y（收到 %r）" % s)
        pts.append((float(parts[0]), float(parts[1])))
    return pts


def main():
    ap = argparse.ArgumentParser(
        description="定点移动：给 map 系坐标，车自己走过去，到了停下",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="示例：\n"
               "  %(prog)s 1.5 -0.4\n"
               "  %(prog)s --tour 1,0 1,1 0,1 --timeout 60\n"
               "  %(prog)s -i\n")
    ap.add_argument("x", nargs="?", type=float, help="目标 x（米，map 系）")
    ap.add_argument("y", nargs="?", type=float, help="目标 y（米，map 系）")
    ap.add_argument("--tour", nargs="+", metavar="x,y", help="依次走多个点")
    ap.add_argument("--loop", action="store_true", help="--tour 走完后回到第一点、无限循环")
    ap.add_argument("-i", "--interactive", action="store_true", help="交互模式，反复输入 x y")
    ap.add_argument("--stop", action="store_true", help="立刻停车并清目标")
    ap.add_argument("--goal-port", type=int, default=9876)
    ap.add_argument("--goal-host", default="127.0.0.1")
    ap.add_argument("--ws-port", type=int, default=None, help="默认读 _run/ws_port")
    ap.add_argument("--ws-host", default="127.0.0.1")
    ap.add_argument("--arrive", type=float, default=0.35, help="到点判定半径 m")
    ap.add_argument("--timeout", type=float, default=180.0, help="单点超时 s")
    ap.add_argument("--period", type=float, default=1.0, help="进度打印间隔 s")
    ap.add_argument("--keep", action="store_true", help="Ctrl+C 时保留目标（默认清目标停车）")
    args = ap.parse_args()

    if args.stop:
        send_clear(args.goal_port, args.goal_host)
        print("已发送 clear → %s:%d（车按 mode=0 停车）" % (args.goal_host, args.goal_port))
        return 0

    feed = StatusFeed(args.ws_host, guess_ws_port(args.ws_port))
    if not feed.ok:
        print("[warn] 连不上可视化服务（%s）：目标照发，但看不到进度、判断不了到达"
              % feed.err, flush=True)

    try:
        if args.interactive:
            print("交互模式：输入 'x y' 设目标；clear 清目标；stop 停车；q 退出")
            while True:
                try:
                    line = input("go> ").strip()
                except EOFError:
                    break
                if not line:
                    continue
                if line in ("q", "quit", "exit"):
                    break
                if line in ("clear", "stop", "停车", "停"):
                    send_clear(args.goal_port, args.goal_host)
                    print("已清目标（停车）")
                    continue
                try:
                    parts = line.replace("，", ",").replace(" ", ",").split(",")
                    parts = [p for p in parts if p]
                    if len(parts) != 2:
                        raise ValueError
                    navigate(float(parts[0]), float(parts[1]), args, feed)
                except ValueError:
                    print("格式：x y（例如 1.5 -0.4）")
                except KeyboardInterrupt:
                    send_clear(args.goal_port, args.goal_host)
                    print("\n已取消当前目标（停车）")
            return 0

        if args.tour:
            pts = parse_points(args.tour)
            i = 0
            while True:
                x, y = pts[i % len(pts)]
                rc = navigate(x, y, args, feed, label="[%d/%d] " % (i % len(pts) + 1, len(pts)))
                if rc == 3:
                    return 3
                if rc == 2:
                    send_clear(args.goal_port, args.goal_host)
                    print("已停车（超时不再继续走）", flush=True)
                    return 2
                i += 1
                if i >= len(pts):
                    if not args.loop:
                        print("巡逻完成", flush=True)
                        return 0
                    i = 0

        if args.x is None or args.y is None:
            ap.print_help()
            return 0
        return navigate(args.x, args.y, args, feed)

    except KeyboardInterrupt:
        if args.keep:
            print("\n已退出（目标保留）")
        else:
            send_clear(args.goal_port, args.goal_host)
            print("\n已退出并清目标（停车）")
        return 3


if __name__ == "__main__":
    sys.exit(main())
