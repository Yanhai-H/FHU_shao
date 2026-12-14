#!/usr/bin/python3
"""生成功能3 的三个 Foxglove 布局（纯数据文件，运行期不需要这个脚本）。

面板 id 与 2.42 版 Foxglove 对齐（已核对 /opt/Foxglove 的 app.asar）：
    Plot       配置 paths[] 里写 <topic>.data
    Indicator  单条 path，靠 rules 上色
    Image      配置 imageMode + imageTopic（旧版叫 ImageViewPanel，2.x 已改名 Image）

改面板就改这里的结构再重跑，别手改 JSON —— 手改最容易把 layout 写成字符串，
导入时报 "Unknown panel type: {"first":..."。
"""

import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))


def plot(title, series, ylabel="", width=20):
    return {
        "title": title,
        "showXAxis": True,
        "showYAxis": True,
        "xAxisVal": "timestamp",
        "xAxisLabel": "时间",
        "yAxisLabel": ylabel,
        "isSynced": True,
        "followingViewWidth": width,
        "legend": {"position": "floating", "visible": True},
        "paths": [
            {"value": p, "enabled": True, "timestampMethod": "receiveTime", "label": lab}
            for p, lab in series
        ],
    }


def indicator(path, rules, style="background", fallback="NO DATA", font=20):
    return {
        "path": path,
        "fallbackColor": "#6b7280",
        "fallbackLabel": fallback,
        "rules": [
            {"operator": op, "value": v, "rawValue": v, "color": c, "label": lab}
            for op, v, c, lab in rules
        ],
        "fontSize": font,
        "style": style,
    }


def image(topic):
    return {
        "imageMode": "fit",
        "imageTopic": topic,
        "flatColor": "#0b0d10",
        "backgroundColor": "#0b0d10",
        "rotation": 0,
        "flipHorizontal": False,
        "flipVertical": False,
        "synchronize": False,
    }


def tree(items):
    """把面板 id 列表折成 Foxglove 的二叉树（direction/splitPercentage）。"""
    if len(items) == 1:
        return items[0]
    mid = len(items) // 2
    return {"first": tree(items[:mid]), "second": tree(items[mid:]),
            "direction": "column", "splitPercentage": 50}


def build(name, panels, order=None):
    cfg = {}
    for pid, conf in panels.items():
        cfg[pid] = conf
    layout = tree(order or list(panels))
    return {"configById": cfg, "globalVariables": {}, "userNodes": {},
            "playbackConfig": {"speed": 1}, "layout": layout}


# ============================================================ 布局1：相机
cam = {
    "Indicator!impl": indicator(
        "/camera/camera_name.data",
        [("=", "hikrobot", "#2f7de1", "海康 HikRobot"),
         ("=", "mindvision", "#20a060", "迈德威视 MindVision")],
        fallback="未配置 camera_name"),
    "Indicator!gui": indicator(
        "/camera/image_ok.data",
        [("=", 1, "#20a060", "图像在传"),
         ("=", 0, "#e24b4a", "无窗口 / 未抓图")],
        style="bulb", fallback="图像通道未开"),
    "Plot!exp": plot("曝光与增益（io::Camera 实读）", [
        ("/camera/exposure_ms.data", "exposure_ms"),
        ("/camera/gain.data", "gain（hikrobot 用 gain，mindvision 用 gamma）"),
    ], "值"),
    "Plot!res": plot("配置分辨率（仅 USB 相机路径生效）", [
        ("/camera/image_width.data", "image_width"),
        ("/camera/image_height.data", "image_height"),
    ], "px"),
    "Plot!fov": plot("视场角 FOV", [
        ("/camera/fov_h.data", "fov_h"),
        ("/camera/fov_v.data", "fov_v"),
        ("/camera/new_fov_h.data", "new_fov_h"),
        ("/camera/new_fov_v.data", "new_fov_v"),
    ], "deg"),
    "Plot!intr": plot("内参 camera_matrix", [
        ("/camera/cam_fx.data", "fx"),
        ("/camera/cam_fy.data", "fy"),
        ("/camera/cam_cx.data", "cx"),
        ("/camera/cam_cy.data", "cy"),
    ], "px"),
    "Plot!dist": plot("畸变 distort_coeffs", [
        ("/camera/k1.data", "k1"),
        ("/camera/k2.data", "k2"),
        ("/camera/p1.data", "p1"),
        ("/camera/p2.data", "p2"),
        ("/camera/k3.data", "k3"),
    ], "系数"),
    "Plot!fps": plot("采集侧（抓图线程实测）", [
        ("/camera/image_fps.data", "抓图帧率"),
        ("/camera/image_kb.data", "JPEG 体积"),
    ], "Hz / KB"),
    "Plot!size": plot("实际画面尺寸", [
        ("/camera/image_w.data", "width"),
        ("/camera/image_h.data", "height"),
    ], "px"),
    "Indicator!roi": indicator(
        "/camera/use_roi_i.data",
        [("=", 1, "#f0a020", "ROI 已启用"), ("=", 0, "#3a3f4b", "ROI 关闭")],
        fallback="未配置 use_roi"),
    "Plot!usb": plot("USB 相机参数（sentry.yaml 有值，但 io::Camera 不读）", [
        ("/camera/usb_frame_rate.data", "usb_frame_rate"),
        ("/camera/usb_exposure.data", "usb_exposure"),
        ("/camera/usb_gain.data", "usb_gain"),
        ("/camera/usb_gamma.data", "usb_gamma"),
    ], "值"),
}

# ============================================================ 布局2：MicroUSB
gim = {
    "Plot!up": plot("上行（下位机 → 视觉）：云台实际角", [
        ("/gimbal/up_yaw_deg.data", "yaw"),
        ("/gimbal/up_pitch_deg.data", "pitch"),
    ], "deg", 20),
    "Plot!dn": plot("下行（视觉 → 下位机）：规划指令角", [
        ("/gimbal/dn_yaw_deg.data", "yaw 指令"),
        ("/gimbal/dn_pitch_deg.data", "pitch 指令"),
    ], "deg", 20),
    "Plot!err": plot("跟随误差 = 指令 − 实际（串口往返 + 机械响应）", [
        ("/gimbal/follow_err_yaw.data", "yaw 误差"),
        ("/gimbal/follow_err_pitch.data", "pitch 误差"),
    ], "deg", 20),
    "Plot!vel": plot("角速度", [
        ("/gimbal/up_yaw_vel.data", "上行 yaw_vel"),
        ("/gimbal/dn_yaw_vel.data", "下行 yaw_vel"),
        ("/gimbal/up_pitch_vel.data", "上行 pitch_vel"),
        ("/gimbal/dn_pitch_vel.data", "下行 pitch_vel"),
    ], "rad/s"),
    "Plot!rate": plot("链路速率", [
        ("/gimbal/link_hz.data", "plotter 包率"),
        ("/gimbal/rx_hz.data", "串口上行帧率"),
        ("/gimbal/tx_hz.data", "串口下行帧率"),
    ], "Hz"),
    "Plot!gap": plot("链路间隔与陈旧标志", [
        ("/gimbal/link_gap_ms.data", "包间隔"),
        ("/gimbal/link_stale.data", "stale(1=超 500ms)"),
    ], "ms / 0-1"),
    "Indicator!mode": indicator(
        "/gimbal/mode_name.data",
        [("=", "AUTO_AIM", "#e24b4a", "自瞄"),
         ("=", "SMALL_BUFF", "#f0a020", "小符"),
         ("=", "BIG_BUFF", "#a855f7", "大符"),
         ("=", "IDLE", "#3a3f4b", "空闲")],
        style="bulb", fallback="无原始帧（未开 --tap）"),
    "Indicator!fire": indicator(
        "/gimbal/dn_fire.data",
        [("=", 1, "#e24b4a", "开火"), ("=", 0, "#3a3f4b", "不发弹")],
        style="bulb", fallback="无 fire 字段"),
    "Plot!ammo": plot("弹速与累计弹数（需 --tap）", [
        ("/gimbal/bullet_speed.data", "弹速"),
        ("/gimbal/bullet_count.data", "累计弹数"),
    ], "m/s / 发"),
    "Plot!crc": plot("CRC / 帧头错误（需 --tap）", [
        ("/gimbal/crc_err.data", "总错误"),
        ("/gimbal/rx_crc_err.data", "上行 CRC 错"),
        ("/gimbal/tx_crc_err.data", "下行 CRC 错"),
    ], "次"),
    "Indicator!src": indicator(
        "/gimbal/up_source.data",
        [("=", 2, "#20a060", "串口原始帧"), ("=", 1, "#2f7de1", "plotter 推导")],
        fallback="未知来源"),
}
gim_order = ["Plot!up", "Plot!dn", "Plot!err", "Indicator!mode", "Indicator!fire",
             "Plot!vel", "Plot!rate", "Plot!gap", "Plot!ammo", "Plot!crc", "Indicator!src"]

# ============================================================ 布局3：视觉
vis = {
    "Image!img": image("/debug/image"),
    "Plot!tgt": plot("目标角（tracker 输出）", [
        ("/plotter/target_yaw_deg.data", "target_yaw"),
        ("/plotter/target_pitch_deg.data", "target_pitch"),
    ], "deg"),
    "Plot!yaw3": plot("yaw 三方对比：目标 / 规划 / 云台", [
        ("/plotter/target_yaw_deg.data", "目标"),
        ("/plotter/plan_yaw_deg.data", "规划"),
        ("/plotter/gimbal_yaw_deg.data", "云台实际"),
    ], "deg"),
    "Plot!pit3": plot("pitch 三方对比", [
        ("/plotter/target_pitch_deg.data", "目标"),
        ("/plotter/plan_pitch_deg.data", "规划"),
        ("/plotter/gimbal_pitch_deg.data", "云台实际"),
    ], "deg"),
    "Plot!kf": plot("卡尔曼状态 z / vz", [
        ("/plotter/target_z.data", "z"),
        ("/plotter/target_vz.data", "vz"),
    ], "m / m·s⁻¹"),
    "Plot!w": plot("旋转角速度 w（小陀螺）", [
        ("/plotter/w.data", "w"),
    ], "rad/s"),
    "Plot!vel": plot("规划角速度", [
        ("/plotter/plan_yaw_vel.data", "yaw_vel"),
        ("/plotter/plan_pitch_vel.data", "pitch_vel"),
    ], "rad/s"),
    "Plot!acc": plot("规划角加速度", [
        ("/plotter/plan_yaw_acc.data", "yaw_acc"),
        ("/plotter/plan_pitch_acc.data", "pitch_acc"),
    ], "rad/s²"),
    "Indicator!fire": indicator(
        "/plotter/fire.data",
        [("=", 1, "#e24b4a", "开火"), ("=", 0, "#3a3f4b", "待发")],
        style="bulb", fallback="无 fire 字段"),
    "Indicator!fired": indicator(
        "/plotter/fired.data",
        [("=", 1, "#f0a020", "弹丸已出"), ("=", 0, "#2b2f36", "未出弹")],
        style="bulb", fallback="无 fired 字段"),
    "Plot!rate": plot("帧率与链路", [
        ("/camera/image_fps.data", "图像 fps"),
        ("/plotter/link_hz.data", "plot 包率"),
    ], "Hz"),
}
vis_order = ["Image!img", "Plot!yaw3", "Plot!pit3", "Plot!tgt", "Plot!kf", "Plot!w",
             "Plot!vel", "Plot!acc", "Plot!rate", "Indicator!fire", "Indicator!fired"]

FILES = {
    "layout_1_camera.json": build("camera", cam,
                                  ["Indicator!impl", "Indicator!gui", "Indicator!roi",
                                   "Plot!exp", "Plot!res", "Plot!fov", "Plot!intr",
                                   "Plot!dist", "Plot!fps", "Plot!size", "Plot!usb"]),
    "layout_2_gimbal.json": build("gimbal", gim, gim_order),
    "layout_3_vision.json": build("vision", vis, vis_order),
}


def main():
    for fn, data in FILES.items():
        path = os.path.join(HERE, fn)
        with open(path, "w", encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False, indent=2)
        refs = set()
        for p in data["configById"].values():
            for s in p.get("paths", []):
                refs.add(s["value"])
            if "path" in p:
                refs.add(p["path"])
            if "imageTopic" in p:
                refs.add(p["imageTopic"])
        print(f"{fn:26s} 面板 {len(data['configById']):2d}  引用 {len(refs):2d} 个通道")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
