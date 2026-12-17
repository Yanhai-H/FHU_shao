#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""给 OpenCV 弹窗自动按回车（打穿 calibrate_handeye 的 waitKey(0)）

calibrate_handeye / calibrate_robotworld_handeye 每读一张图都会：
    cv::imshow("Press any to continue", drawing);
    cv::waitKey(0);
采集 10~20 张时手按很烦，start.sh 默认在后台跑本脚本自动推进；
想自己逐张看识别结果就加 --manual。

实现：libX11 找标题含 "Press any to continue" 的窗口 → 置焦点 →
libXtst XTestFakeKeyEvent 发回车。不依赖 xdotool。
"""

import argparse
import ctypes
import signal
import sys
import time
from ctypes import (CFUNCTYPE, POINTER, byref, c_char_p, c_int, c_uint, c_ulong,
                    c_void_p)

_stop = False


def _on_signal(signum, frame):
    global _stop
    _stop = True


def main(argv=None):
    ap = argparse.ArgumentParser(description="自动给 OpenCV 窗口发回车")
    ap.add_argument("--title", default="Press any to continue",
                    help="匹配的窗口标题子串（默认 Press any to continue）")
    ap.add_argument("--interval", type=float, default=0.25, help="扫描间隔秒（默认 0.25）")
    ap.add_argument("--timeout", type=float, default=0.0, help="最多运行秒数（0=一直）")
    args = ap.parse_args(argv)

    try:
        X11 = ctypes.CDLL("libX11.so.6")
        Xtst = ctypes.CDLL("libXtst.so.6")
    except OSError as exc:
        print("[auto] 加载 libX11/libXtst 失败: %s" % exc, file=sys.stderr)
        return 2

    X11.XOpenDisplay.argtypes = [c_char_p]
    X11.XOpenDisplay.restype = c_void_p
    X11.XDefaultRootWindow.argtypes = [c_void_p]
    X11.XDefaultRootWindow.restype = c_ulong
    X11.XQueryTree.argtypes = [c_void_p, c_ulong, POINTER(c_ulong), POINTER(c_ulong),
                               POINTER(POINTER(c_ulong)), POINTER(c_uint)]
    X11.XFetchName.argtypes = [c_void_p, c_ulong, POINTER(c_char_p)]
    X11.XFetchName.restype = c_int
    X11.XSetInputFocus.argtypes = [c_void_p, c_ulong, c_int, c_ulong]
    X11.XRaiseWindow.argtypes = [c_void_p, c_ulong]
    X11.XKeysymToKeycode.argtypes = [c_void_p, c_ulong]
    X11.XKeysymToKeycode.restype = c_uint
    X11.XFlush.argtypes = [c_void_p]
    Xtst.XTestFakeKeyEvent.argtypes = [c_void_p, c_uint, c_int, c_ulong]

    # 窗口可能还没映射完就置焦点，会报 BadMatch；默认错误处理会直接退出进程
    ERR = CFUNCTYPE(c_int, c_void_p, c_void_p)
    X11.XSetErrorHandler.argtypes = [ERR]

    @ERR
    def _ignore_err(display, event):
        return 0

    X11.XSetErrorHandler(_ignore_err)

    d = X11.XOpenDisplay(None)
    if not d:
        print("[auto] 打不开 X display（DISPLAY 未设置？）", file=sys.stderr)
        return 2
    root = X11.XDefaultRootWindow(d)
    kc = X11.XKeysymToKeycode(d, 0xFF0D)  # Return

    def walk(win, out):
        r = c_ulong()
        p = c_ulong()
        ch = POINTER(c_ulong)()
        n = c_uint()
        if not X11.XQueryTree(d, win, byref(r), byref(p), byref(ch), byref(n)):
            return
        for i in range(n.value):
            c = ch[i]
            name = c_char_p()
            if X11.XFetchName(d, c, byref(name)) and name.value:
                if args.title in name.value.decode("utf-8", "replace"):
                    out.append(c)
            walk(c, out)

    signal.signal(signal.SIGTERM, _on_signal)
    signal.signal(signal.SIGINT, _on_signal)

    t0 = time.time()
    sent = 0
    while not _stop:
        if args.timeout > 0 and time.time() - t0 > args.timeout:
            break
        out = []
        try:
            walk(root, out)
        except Exception:
            out = []
        for w in out:
            X11.XRaiseWindow(d, w)
            X11.XFlush(d)
            X11.XSetInputFocus(d, w, 2, 0)  # RevertToParent
            X11.XFlush(d)
            time.sleep(0.02)
            Xtst.XTestFakeKeyEvent(d, kc, 1, 0)
            Xtst.XTestFakeKeyEvent(d, kc, 0, 0)
            X11.XFlush(d)
            sent += 1
        time.sleep(max(0.05, args.interval))
    print("[auto] 已发送回车 %d 次" % sent, flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
