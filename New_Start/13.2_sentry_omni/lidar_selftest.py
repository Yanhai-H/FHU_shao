#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""lidar_selftest.py —— 功能7 离线自检（不需要雷达、不需要 Foxglove）

这里造的是一个**只在自检进程里存在**的合成房间，用来验证算法与打包是否正确；
它永远不会被发布到 Foxglove —— 线上只有 Livox 真机点云，没有别的来源。

检查项：
  1. 建图/定位：给 30 帧带真实噪声的扫描，位姿误差必须收敛在 0.2 m 内；
  2. 路径规划：在已建好的空闲区设目标，A* 必须给出路径且首点贴近当前位置；
  3. 点云打包：base64 → float32 还原后点数/坐标必须与输入一致（误差 < 1e-5）；
  4. 地图 PNG：能解码，且障碍/空闲两种颜色都出现；
  5. 导航场景：实体 id 齐全，路径点数与 A* 一致；
  6. 状态消息：stamp_ns / age_ms / state 都是真实字段；
  7. 电控协议：29B 下发 / 47B 上报（含 timestamp_us）的编解码 + CRC 自校验。
"""
import base64
import math
import struct
import sys
import time
import zlib

import numpy as np

import elec_protocol as ep
import lidar_bridge as lb
import nav_scene

OK, FAIL = "  [OK]", "  [!!]"
failures = []


def check(cond, msg):
    print((OK if cond else FAIL) + " " + msg)
    if not cond:
        failures.append(msg)


def room_scan(pose, n_per_wall=280, noise=0.01, seed=0):
    """合成 8×6 m 房间的墙面回波（room 系），再变换到雷达系。"""
    rng = np.random.default_rng(seed)
    t = np.linspace(0, 1, n_per_wall)
    walls = [
        np.column_stack((np.full_like(t, -4.0), np.linspace(-3, 3, n_per_wall))),
        np.column_stack((np.full_like(t, 4.0), np.linspace(-3, 3, n_per_wall))),
        np.column_stack((np.linspace(-4, 4, n_per_wall), np.full_like(t, -3.0))),
        np.column_stack((np.linspace(-4, 4, n_per_wall), np.full_like(t, 3.0))),
    ]
    pts = np.vstack(walls)
    pts = pts + rng.normal(0, noise, pts.shape)
    # 房间系 → 雷达系：R(-yaw) (p - t)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    R = np.array([[c, s], [-s, c]])
    local = (pts - pose[:2]) @ R.T
    keep = np.linalg.norm(local, axis=1) < 25
    local = local[keep]
    return np.column_stack((local, np.full(len(local), 0.15))).astype(np.float32)


class FakeHub:
    """只记录，不发送。"""

    def __init__(self):
        self.topics = {}
        self.raw = {}

    def publish(self, topic, payload, ts_ns=None, schema_name="", schema_obj=None):
        self.topics.setdefault(topic, 0)
        self.topics[topic] += 1
        self.raw[topic] = (payload, ts_ns, schema_name)
        return None

    def push(self, topic, value, ts_ns=None):
        self.publish(topic, {"data": value}, ts_ns)


class Opts:
    lidar = False
    lidar_host = ""
    lidar_ip = ""
    z_min = -0.25
    z_max = 0.65
    clearance = 0.28
    goal_port = 0
    goal_host = "127.0.0.1"
    cloud_fps = 6.0
    cloud_max = 8000
    map_fps = 2.0
    map_scale = 2

    # 导航下发（13 B 'S','N'）：自检里 nav_port=0 不真发
    nav_port = 0
    nav_send = True
    nav_rate = 20.0
    nav_max_vx = 0.8
    nav_max_wz = 1.5
    nav_arrive = 0.35


def main():
    print("功能7 离线自检")
    hub = FakeHub()
    pub = lb.LidarPublisher(hub, Opts())          # 不 start()，手动喂帧
    truth = []

    print("-" * 60)
    print("1) 建图 / 定位（24 帧，真实 ICP）")
    for i in range(24):
        # 机器人沿 x 走 0.08 m/帧、y 走 0.02、前 10 帧缓慢转到 3°：这就是ground truth
        pos = np.array([0.08 * i, 0.02 * i, math.radians(3.0) * min(i, 10) / 10])
        truth.append(pos)
        frame = {"gen": 1, "stamp_ns": time.time_ns(),
                 "pts3d": room_scan(pos, seed=i), "pts2d": None, "raw_n": 0}
        frame["pts2d"] = frame["pts3d"][:, :2]
        pub._on_frame(frame)
    err = np.linalg.norm(pub.mapper.pose[:2] - truth[-1][:2])
    check(err < 0.20, "末帧位姿误差 %.3f m（阈值 0.20）" % err)
    check(pub.mapper.frames >= 20, "成功建图帧数 %d / 24" % pub.mapper.frames)
    st = pub.mapper.stats()
    check(st["cells_obs"] > 200, "命中栅格 %d 个（8×6 m 房间周长 28 m ÷ 0.1 m ≈ 280 格）"
          % st["cells_obs"])
    check(st["cells_free"] > 3000, "空闲栅格 %d 个" % st["cells_free"])

    print("-" * 60)
    print("2) 目的地导航（A* + 路径跟踪）")
    goal = (pub.mapper.pose[0] + 0.80, pub.mapper.pose[1] + 0.30)   # 房间内、正前方的空闲区
    check(pub.set_goal_text('{"x": %.2f, "y": %.2f}' % goal), "接收目标点")
    ok = pub.nav.replan(pub.mapper)
    check(ok, "A* 给出路径")
    if ok:
        check(len(pub.nav.path) >= 2, "路径点 %d 个" % len(pub.nav.path))
        check(pub.nav.path_len > 0.5, "路径长度 %.2f m" % pub.nav.path_len)
        head = np.linalg.norm(pub.nav.path[0] - pub.mapper.pose[:2])
        check(head < 0.35, "路径起点贴合当前位姿（%.2f m）" % head)
    pub.nav.tick(pub.mapper)
    check(pub.nav.holonomic and abs(pub.nav.w) < 1e-9 and abs(pub.nav.vx) > 0,
          "全向平移输出 vx=%.2f vy=%.2f m/s  w=%.2f rad/s（不旋转车体）"
          % (pub.nav.vx, pub.nav.vy, pub.nav.w))


    print("-" * 60)
    print("3) 点云打包（foxglove.PointCloud）")
    pts = np.array([[1.0, 2.0, 0.1], [-0.5, 0.25, -0.2]], np.float32)
    msg = lb.encode_points(pts, 123456789)
    raw = base64.b64decode(msg["data"])
    back = np.frombuffer(raw, "<f4").reshape(-1, 3)
    check(msg["point_stride"] == 12 and len(msg["fields"]) == 3, "stride=12、3 个字段")
    check(np.allclose(back, pts, atol=1e-6), "float32 往返无损")
    check(msg["timestamp"]["sec"] == 0 and msg["timestamp"]["nsec"] == 123456789,
          "时间戳按真实纳秒写入")
    check("contentEncoding" in lb.POINT_SCHEMA["properties"]["data"],
          "schema 带 contentEncoding=base64（否则面板解不出二进制）")

    print("-" * 60)
    print("4) 地图 PNG（CompressedImage）")
    png = lb.render_map_png(pub.mapper, pub.nav, scale=2)
    check(png is not None and png[:8] == b"\x89PNG\r\n\x1a\n", "PNG 头正确，%d 字节" % len(png or b""))
    import cv2
    img = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR)
    check(img.shape[:2] == (1200, 1200), "尺寸 %s（600 格 ×2）" % (img.shape[:2],))
    uniq = np.unique(img.reshape(-1, 3), axis=0)
    check(len(uniq) >= 4, "出现的颜色数 %d（未知/空闲/障碍/路径/机器人）" % len(uniq))
    check(bool((img == np.array([18, 18, 20], np.uint8)).all(axis=2).any()), "有障碍色")
    check(bool((img == np.array([196, 200, 200], np.uint8)).all(axis=2).any()), "有空闲色")

    print("-" * 60)
    print("5) 导航场景（SceneUpdate）")
    pub.nav.replan(pub.mapper)          # 目标还在，重算一次路径，场景里才有路径实体
    sc = nav_scene.build(time.time_ns(), pub.mapper.pose, pub.nav.path, pub.mapper.trail,
                         (1.0, 1.0))
    ids = [e["id"] for e in sc["entities"]]
    check("nav_robot" in ids and "nav_heading" in ids and "nav_trail" in ids,
          "实体 id: %s" % ", ".join(ids))
    ent = [e for e in sc["entities"] if e["id"] == "nav_path"]
    check(bool(ent) and len(ent[0]["lines"][0]["points"]) == len(pub.nav.path),
          "路径折线点数与 A* 一致（%d 点）" % (len(ent[0]["lines"][0]["points"]) if ent else 0))
    check(pub.set_goal_text('{"clear": true}') and pub.nav.goal is None, "清除目标")
    check(all(e["frame_id"] == "map" for e in sc["entities"]), "帧 id 统一为 map（不与视觉 world 混）")

    print("-" * 60)
    print("6) 状态消息与通道计数")
    st_msg = hub.raw["/nav/status"][0]
    check({"stamp_ns", "age_ms", "state", "pose"} <= set(st_msg), "状态字段齐全")
    check(st_msg["age_ms"] >= 0, "age_ms=%.1f（真实新鲜度）" % st_msg["age_ms"])
    for topic in ("/lidar/points", "/map/cells", "/map/image", "/nav/scene", "/nav/status"):
        check(hub.topics.get(topic, 0) > 0, "%s 已发布 %d 次" % (topic, hub.topics.get(topic, 0)))

    print("-" * 60)
    print("7) 与电控的串口协议（29B 下发 / 47B 上报，含 timestamp_us）")
    down = ep.encode_vision(True, True, 0.5, 1.0, 0.0, -0.2, 0.3, 0.0)
    check(len(down) == 29, "下发帧 %d 字节" % len(down))
    check(down[:2] == b"SP", "帧头 'S','P'")
    back = ep.decode_vision(down)
    check(abs(back["yaw"] - 0.5) < 1e-6 and back["fire"] is True, "下发帧解码一致")
    up = ep.encode_gimbal(1, (1.0, 0.0, 0.0, 0.0), 0.1, 0.2, -0.05, 0.0, 22.0, 7, 1234567)
    check(len(up) == 47, "上报帧 %d 字节" % len(up))
    g = ep.decode_gimbal(up)
    check(g["mode"] == 1 and abs(g["bullet_speed"] - 22.0) < 1e-6 and g["bullet_count"] == 7
          and g["timestamp_us"] == 1234567, "上报帧解码一致（含 timestamp_us）")
    bad = bytearray(up)
    bad[20] ^= 0xFF
    check(ep.decode_gimbal(bytes(bad)) is None, "CRC 错误能被拒（改 1 个字节）")

    print("-" * 60)
    print("8) 导航帧（13 B 'S','N'）与下发判定")
    nav = ep.encode_nav(1, 0.45, -0.20)
    check(len(nav) == 13 and nav[:2] == b"SN", "导航帧 %d 字节、帧头 'S','N'" % len(nav))
    check(ep.decode_nav(nav)["mode_str"] == "正常", "mode=1 解码为正常")
    check(ep.decode_nav(ep.encode_nav(0, 0.0, 0.0))["mode_str"] == "停车", "mode=0 解码为停车")
    badnav = bytearray(nav)
    badnav[2] ^= 0xFF
    check(ep.decode_nav(bytes(badnav)) is None, "导航帧 CRC 错误能被拒")

    print("-" * 60)
    print("9) 合并帧（38 B 'S','X'）：云台 + 导航一次 write")
    com = ep.encode_combined(1, 0.350, 0.0, 0.0, 0.120, 0.0, 0.0, 1, 0.375, 0.479)
    check(len(com) == 38 and com[:2] == b"SX",
          "合并帧 %d 字节、帧头 'S','X'" % len(com))
    # 云台段必须与 29 B 帧逐字节相同，电控迁移时字段不用重新倒
    plain = ep.encode_vision(True, False, 0.350, 0.0, 0.0, 0.120, 0.0, 0.0)
    check(com[2:27] == plain[2:27], "云台段（mode + 6×f32）与 29 B 帧逐字节一致")
    back = ep.decode_combined(com)
    check(back is not None and back["nav_mode"] == 1 and abs(back["vx"] - 0.375) < 1e-6
          and abs(back["pitch"] - 0.120) < 1e-6, "合并帧往返一致（云台 + 导航都对）")
    badcom = bytearray(com)
    badcom[30] ^= 0xFF
    check(ep.decode_combined(bytes(badcom)) is None, "合并帧 CRC 错误能被拒")
    got = ep.Parser().feed(com + plain + nav + b"\x53\x58" + b"\x00" * 8, dirn="down")
    check(len(got) == 3, "同一 read 里 38/29/13 三种帧都能分流（%d 帧）" % len(got))
    p2 = ep.Parser()
    ok2 = p2.feed(plain[:1], dirn="down") == [] and len(p2.feed(plain[1:], dirn="down")) == 1
    check(ok2, "帧头被 chunk 边界切开（'S' | 'P'）不丢帧")

    saved = (pub.receiver, pub.nav.goal, pub.nav.dist, pub.nav.vx, pub.nav.vy, pub.nav.w,
             pub.nav.path, pub.nav.guide)
    # 自检进程没 start()，pub.receiver 本身就是 None —— 不能拿它当"有雷达"来恢复，
    # 否则后面几个用例全被"无雷达 → 停车"提前 return 掉。用哨兵对象只满足"非 None"判定。
    fake_rx = object()
    pub.receiver = None
    check(pub._nav_command()[0] == 0, "无雷达 → 停车")
    pub.receiver = fake_rx
    pub.nav.goal = None
    check(pub._nav_command()[0] == 0, "无目标 → 停车")
    # 有目标但没路径（没地图/目标在未知区）：必须停车，不能发 mode=1 配零速
    pub.nav.goal = (2.0, 0.0); pub.nav.dist = 1.5
    pub.nav.path = np.empty((0, 2)); pub.nav.vx = pub.nav.vy = pub.nav.w = 0.0
    pub.nav.guide = "暂无可通行路径（目标在未知区或净空不足）"
    mode, vx, vy, wz, why = pub._nav_command()
    check(mode == 0 and vx == 0.0 and vy == 0.0 and wz == 0.0,
          "有目标无路径 → 停车（why=%s）" % why)
    # 有路径：限幅到配置上限
    pub.nav.path = np.array([[0.0, 0.0], [1.0, 0.0]])
    pub.nav.vx = 9.0; pub.nav.vy = -9.0; pub.nav.w = 0.0
    mode, vx, vy, wz, why = pub._nav_command()
    check(mode == 1 and abs(vx - 0.8) < 1e-9 and abs(vy + 0.8) < 1e-9 and wz == 0.0,
          "限幅到 vx=%.2f vy=%.2f wz=%.2f（why=%s）" % (vx, vy, wz, why))
    pub.nav.dist = 0.2
    check(pub._nav_command()[0] == 0, "到达 0.2 m → 停车")

    # ---- 手动点动通道：不经规划器，无雷达/无地图也能走（台架试底盘用）----
    pub.receiver = None
    pub.nav.goal = None
    check(pub.set_goal_text('{"vx":0.30,"vy":-0.15,"wz":0,"ttl_ms":300}'),
          "手动速度指令被接受（含 vy）")
    mode, vx, vy, wz, why = pub._nav_command()
    check(mode == 1 and abs(vx - 0.30) < 1e-6 and abs(vy + 0.15) < 1e-6 and wz == 0.0,
          "无雷达无地图也能手动走（vx=%.2f vy=%.2f，why=%s）" % (vx, vy, why))
    pub.set_goal_text('{"vx":9,"vy":-9,"wz":-9}')
    mode, vx, vy, wz, _ = pub._nav_command()
    check(mode == 1 and abs(vx - 0.8) < 1e-9 and abs(vy + 0.8) < 1e-9 and abs(wz + 1.5) < 1e-9,
          "手动也限幅到 vx=%.2f vy=%.2f wz=%.2f" % (vx, vy, wz))
    pub.manual = (0.5, 0.0, 0.0, time.monotonic() - 0.001)
    check(pub._nav_command()[0] == 0, "手动 ttl 超时 → 自动停车")
    pub.set_goal_text('{"vx":0.2,"vy":0,"wz":0}')
    pub.set_goal_text('{"stop":true}')
    check(pub.manual is None and pub._nav_command()[0] == 0, '{"stop":true} 立即停手动')
    pub.manual = None

    (pub.receiver, pub.nav.goal, pub.nav.dist, pub.nav.vx, pub.nav.vy, pub.nav.w,
     pub.nav.path, pub.nav.guide) = saved

    # ---- 10) 点云包解析：每点 14 B，CRC32 可能为 0（该固件未启用）----
    # 这两个都是真机踩过的坑：把每点当 18 B、或无条件校验 CRC，
    # 结果都是"雷达在发、接口有流量，但一包都解不出来"。
    import livox_mid360 as lm
    npt = 3
    body = np.zeros(npt, dtype=lm.XYZ)
    body["xyz"] = np.array([[1000, 0, 200], [2000, 500, 200], [3000, -300, 200]], "<i4")
    data = body.tobytes()
    total = 36 + len(data)
    hdr = bytearray(36)
    hdr[0] = 0
    struct.pack_into("<H", hdr, 1, total)     # length
    struct.pack_into("<H", hdr, 5, npt)       # count
    hdr[10] = 1                               # 数据类型 = 笛卡尔
    base = bytes(hdr) + data                  # 偏移 24..27 的 crc32 保持 0
    check(total == 36 + npt * 14, "每点 14 B（36 + 3*14 = %d）" % total)
    got = lm.point_packet(base)
    check(got is not None and got.shape == (npt, 3), "CRC=0（固件未启用）也能解析")
    if got is not None:
        check(tuple(got[1]) == (2000, 500, 200), "坐标按 mm 原样解出（%s）" % (tuple(got[1]),))

    wrong = bytearray(base)
    struct.pack_into("<I", wrong, 24, 0xDEADBEEF)      # 非零但错
    check(lm.point_packet(bytes(wrong)) is None, "CRC 非零且错 → 拒收")

    right = bytearray(base)
    struct.pack_into("<I", right, 24, zlib.crc32(bytes(right[28:])))
    check(lm.point_packet(bytes(right)) is not None, "CRC 非零且正确 → 通过")

    bad18 = bytearray(base)
    struct.pack_into("<H", bad18, 5, 2)                # 声称 2 点，长度却是 3 点的
    check(lm.point_packet(bytes(bad18)) is None, "长度与点数不符 → 拒收")

    # ---- 11) 定点移动工具 go.py 的判定逻辑 ----
    # 到点判定踩过的坑：服务端 replan() 到点后会把 goal 清成 None 并把 guide 写成
    # "已到达目标"，所以只认 goal_dist 会一直等到超时。
    print("-" * 60)
    print("11) 定点移动（go.py）的到达/取消判定")
    import go
    arr = {"goal": None, "pose": [0.01, 0.0, 0.0], "goal_dist": None,
           "path_len": 0.0, "guide": "已到达目标"}
    check(go.is_arrived(arr, (0.0, 0.0)), "goal 被清 + guide=已到达目标 + 位姿在点上 → 到达")
    far = {"goal": None, "pose": [3.0, 2.0, 0.0], "goal_dist": None,
           "path_len": 0.0, "guide": "已到达目标"}
    check(not go.is_arrived(far, (0.0, 0.0)), "旧状态喊已到达但位姿很远 → 不算到达")
    clr = {"goal": None, "pose": [0.0, 0.0, 0.0], "goal_dist": None, "guide": "未设目标"}
    check(not go.is_arrived(clr, (0.0, 0.0)), "清目标后 → 不算到达")
    run = {"goal": [0.8, 0.0], "pose": [0.0, 0.0, 0.0], "goal_dist": 0.8,
           "path_len": 0.8, "guide": "前行 · 剩余 0.80 m"}
    check(not go.is_arrived(run, (0.8, 0.0)), "在走 → 未到达")
    stale = {"goal": [0.0, 0.0], "goal_dist": 0.05, "pose": [0, 0, 0], "path_len": 0}
    check(not go.is_arrived(stale, (1.5, -0.4)), "上一个目标的残留状态 → 不算到达（防误判）")
    check(go.parse_points(["1,0", "1，1"]) == [(1, 0), (1, 1)], "巡逻点解析（中英文逗号）")

    print("-" * 60)
    if failures:
        print("自检失败 %d 项：" % len(failures))
        for f in failures:
            print("  - " + f)
        return 1
    print("自检全部通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
