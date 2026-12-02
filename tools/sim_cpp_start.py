#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""sim_cpp_start.py —— 模拟「C++ 主程序启动后」的 Plotter 数据流，供 Foxglove 可视化

和 sim_cboard.py 的分工
--------------------------------------------------------------------
sim_cboard.py      模拟 *CAN 物理层*：四元数帧、弹速帧、上下行频率   -> /sim/*
本脚本             模拟 *应用层*：EKF 状态、残差、云台响应、指令角     -> /plotter/*

字段来源（只读，未改动任何原始代码）
--------------------------------------------------------------------
tasks/auto_aim/multithread/commandgener.cpp:56-66   ~500Hz 指令帧
    t                自启动以来的秒数
    cmd_yaw          command.yaw * 57.3             (deg)
    cmd_pitch        command.pitch * 57.3           (deg)
    shoot            bool
    horizon_distance sqrt(x²+z²)                    (m)

src/mt_auto_aim_debug.cpp:132-159                   相机帧率 状态帧
    EKF  : x vx y vy z vz a(deg) w r l h  last_id
    残差 : residual_yaw residual_pitch residual_distance residual_angle
           nis nees nis_fail nees_fail recent_nis_failures
    云台 : gimbal_yaw gimbal_pitch (deg)  bullet_speed

两路报文独立发送，和真实 C++ 行为一致（两个线程各自 plot，不合并）。

用法
--------------------------------------------------------------------
  终端 1  source /opt/ros/humble/setup.bash
          /usr/bin/python3 tools/plotter_bridge.py --port 9870 --prefix /plotter
  终端 2  ros2 run foxglove_bridge foxglove_bridge
  终端 3  /usr/bin/python3 tools/sim_cpp_start.py

  Foxglove Studio -> ws://localhost:8765 -> Import from file -> C++启动模拟布局.json

真机已经在跑 C++ 时不要用 9870（会撞端口），改用：
          sim_cpp_start.py --port 9872
并把 bridge 也一起换：--port 9872 --prefix /plotter_sim
"""

import argparse
import json
import math
import os
import random
import socket
import sys
import time

CMD_HZ = 500.0     # commandgener 的 2ms 节拍
STATE_HZ = 100.0   # 相机帧率，海康 1440x1080 常见值


class Rig:
    """一个虚拟目标 + 一个虚拟云台，产生物理上自洽的状态量。"""

    def __init__(self, args):
        self.args = args
        self.t = 0.0
        # 目标：绕监测点做匀速圆周 + 竖直小幅抖动，模拟机器人横移
        self.r = args.radius
        self.w = args.omega
        self.z = 0.85
        # 云台一阶滞后
        self.gimbal_yaw = 0.0
        self.gimbal_pitch = 0.0
        self.last_fire = -1e9

    # ---------------------------------------------------------- 目标真实状态
    def truth(self, t):
        th = self.w * t
        x = self.r * math.cos(th)
        y = self.r * math.sin(th)
        z = self.z + 0.06 * math.sin(2 * math.pi * 0.9 * t)
        vx = -self.r * self.w * math.sin(th)
        vy = self.r * self.w * math.cos(th)
        vz = 0.06 * 2 * math.pi * 0.9 * math.cos(2 * math.pi * 0.9 * t)
        yaw = math.degrees(math.atan2(y, x))
        pitch = math.degrees(math.atan2(z, math.hypot(x, y)))
        return dict(x=x, y=y, z=z, vx=vx, vy=vy, vz=vz, yaw=yaw, pitch=pitch)

    # ---------------------------------------------------------- 云台
    def step_gimbal(self, cmd_yaw, cmd_pitch, dt):
        """一阶惯性环节：时间常数 tau，模拟真实云台的跟随滞后。"""
        tau = self.args.gimbal_tau
        k = dt / (tau + dt) if tau > 0 else 1.0
        self.gimbal_yaw += (cmd_yaw - self.gimbal_yaw) * k
        self.gimbal_pitch += (cmd_pitch - self.gimbal_pitch) * k

    # ---------------------------------------------------------- 状态帧
    def state_frame(self, n):
        tr = self.truth(self.t)
        rnd = random
        # EKF 相对真值的估计误差（几十毫弧度级）
        ex = rnd.gauss(0, 0.004)
        ey = rnd.gauss(0, 0.004)
        ez = rnd.gauss(0, 0.006)

        # 残差：新息角差，量级 0.1~0.5 度
        res_yaw = rnd.gauss(0, 0.16)
        res_pitch = rnd.gauss(0, 0.11)
        res_dist = rnd.gauss(0, 0.02)
        res_angle = rnd.gauss(0, 0.19)

        # NIS 近似 chi2(4)，均值 4；偶发超阈值
        nis = max(0.0, rnd.gauss(4.0, 1.6))
        nees = max(0.0, rnd.gauss(3.2, 1.3))
        nis_fail = 1 if nis > 9.5 else 0
        nees_fail = 1 if nees > 9.5 else 0

        return {
            "x": tr["x"] + ex,
            "vx": tr["vx"] + rnd.gauss(0, 0.02),
            "y": tr["y"] + ey,
            "vy": tr["vy"] + rnd.gauss(0, 0.02),
            "z": tr["z"] + ez,
            "vz": tr["vz"] + rnd.gauss(0, 0.02),
            "a": math.degrees(math.atan2(tr["vy"], tr["vx"])) + rnd.gauss(0, 1.2),
            "w": self.w + rnd.gauss(0, 0.05),
            "r": 0.133,
            "l": 0.056,
            "h": 0.127,
            "last_id": n % 7,
            "residual_yaw": res_yaw,
            "residual_pitch": res_pitch,
            "residual_distance": res_dist,
            "residual_angle": res_angle,
            "nis": nis,
            "nees": nees,
            "nis_fail": nis_fail,
            "nees_fail": nees_fail,
            "recent_nis_failures": 1 if (nis_fail and nees_fail) else 0,
            "gimbal_yaw": self.gimbal_yaw,
            "gimbal_pitch": self.gimbal_pitch,
            "bullet_speed": self.args.bullet_speed,
        }

    # ---------------------------------------------------------- 指令帧
    def cmd_frame(self, t0):
        tr = self.truth(self.t)
        # 预测提前量：用目标角速度做 lead（真实 aimer 也在做这件事）
        lead = self.args.lead
        cmd_yaw = tr["yaw"] + lead * self.w * 57.3 * 0.06
        # 弹道下坠补偿：距离越远抬得越高
        dist = math.hypot(tr["x"], tr["y"])
        drop = self.args.drop * dist
        cmd_pitch = tr["pitch"] + drop

        # 开火判据：云台是否真的指向目标（而不是指向超前指令）。
        # 真实 shooter 还看弹丸间隔，这里用冷却时间模拟，让 FIRE/HOLD 交替。
        dyaw = abs(tr["yaw"] - self.gimbal_yaw)
        dpitch = abs(tr["pitch"] - self.gimbal_pitch)
        aligned = (
            dyaw < self.args.fire_yaw_tol
            and dpitch < self.args.fire_pitch_tol
            and dist < self.args.fire_range
        )
        fire = aligned and (self.t - self.last_fire) >= self.args.fire_cooldown
        if fire:
            self.last_fire = self.t

        return {
            "t": self.t,
            "cmd_yaw": cmd_yaw,
            "cmd_pitch": cmd_pitch,
            "shoot": bool(fire),
            "horizon_distance": dist,
        }, cmd_yaw, cmd_pitch


def main():
    p = argparse.ArgumentParser(
        description="模拟 C++ 主程序的 Plotter 输出并推给 Foxglove（/plotter/*）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("--host", default="127.0.0.1", help="plotter_bridge 监听地址")
    p.add_argument("--port", type=int, default=9870, help="plotter_bridge 监听端口（C++ 默认 9870）")
    p.add_argument("--cmd-hz", type=float, default=CMD_HZ, help="指令帧频率，对应 commandgener")
    p.add_argument("--state-hz", type=float, default=STATE_HZ, help="状态帧频率，对应相机帧率")
    p.add_argument("--radius", type=float, default=4.2, help="目标圆周半径 m")
    p.add_argument("--omega", type=float, default=0.55, help="目标角速度 rad/s")
    p.add_argument("--lead", type=float, default=0.85, help="提前量系数，1.0 为全补偿")
    p.add_argument("--drop", type=float, default=0.12, help="每米弹道下坠补偿 deg/m")
    p.add_argument("--fire-range", type=float, default=8.0, help="开火距离阈值 m")
    p.add_argument("--fire-yaw-tol", type=float, default=0.4, help="开火 yaw 容差 deg")
    p.add_argument("--fire-pitch-tol", type=float, default=1.0, help="开火 pitch 容差 deg")
    p.add_argument("--fire-cooldown", type=float, default=0.12, help="发射冷却 s，模拟弹丸间隔")
    p.add_argument("--gimbal-tau", type=float, default=0.045, help="云台跟随时间常数 s")
    p.add_argument("--bullet-speed", type=float, default=15.0, help="弹速 m/s")
    p.add_argument("--duration", type=float, default=0.0, help="运行秒数，0 为一直跑")
    p.add_argument("--tick", type=float, default=0.001, help="主循环 tick 秒")
    p.add_argument("--quiet", action="store_true", help="不打印逐秒统计")
    args = p.parse_args()

    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    addr = (args.host, args.port)
    rig = Rig(args)

    print(f"[cpp-sim] 目标半径 {args.radius}m 角速度 {args.omega}rad/s")
    print(f"[cpp-sim] 指令帧 {args.cmd_hz:.0f}Hz + 状态帧 {args.state_hz:.0f}Hz"
          f" -> UDP {args.host}:{args.port}  (/plotter/*)")

    t0 = time.monotonic()
    next_cmd = t0
    next_state = t0
    stat_at = t0
    n_cmd = n_state = 0
    stat_cmd = stat_state = 0
    dt_prev = 0.0

    try:
        while True:
            now = time.monotonic()
            rig.t = now - t0
            if args.duration > 0 and rig.t >= args.duration:
                break

            if now >= next_cmd:
                frame, cy, cp = rig.cmd_frame(t0)
                dt = rig.t - dt_prev
                dt_prev = rig.t
                if dt <= 0:
                    dt = 1.0 / args.cmd_hz
                rig.step_gimbal(cy, cp, min(dt, 0.05))
                try:
                    udp.sendto(json.dumps(frame).encode(), addr)
                except OSError:
                    pass
                n_cmd += 1
                stat_cmd += 1
                next_cmd += 1.0 / args.cmd_hz
                if next_cmd < now:
                    next_cmd = now + 1.0 / args.cmd_hz

            if now >= next_state:
                frame = rig.state_frame(n_state)
                try:
                    udp.sendto(json.dumps(frame).encode(), addr)
                except OSError:
                    pass
                n_state += 1
                stat_state += 1
                next_state += 1.0 / args.state_hz
                if next_state < now:
                    next_state = now + 1.0 / args.state_hz

            if not args.quiet and now - stat_at >= 1.0:
                dt = now - stat_at
                tr = rig.truth(rig.t)
                err = tr["yaw"] - rig.gimbal_yaw
                print(f"[cpp-sim] t={rig.t:6.1f}s 指令 {stat_cmd / dt:5.0f}Hz 状态 "
                      f"{stat_state / dt:5.0f}Hz | 目标 yaw={tr['yaw']:+7.2f}° "
                      f"云台 {rig.gimbal_yaw:+7.2f}° 误差 {err:+6.2f}°")
                stat_at = now
                stat_cmd = stat_state = 0

            time.sleep(args.tick)

    except KeyboardInterrupt:
        pass
    finally:
        udp.close()
        print(f"\n[cpp-sim] 结束：指令帧 {n_cmd} 条，状态帧 {n_state} 条")


if __name__ == "__main__":
    main()
