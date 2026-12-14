#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""生成功能4 的两个 Foxglove 布局（纯数据文件，运行期不依赖本脚本）。

    布局1 layout_1_link.json   链路体检看板：收得到吗 / 发得出去吗
    布局2 layout_2_loop.json   收发闭环：我发的角 vs 云台实际角

面板 id 与 Foxglove 2.42 对齐：
    Plot        配置 paths[]，每条写 <topic>.data
    Indicator   单条 path，靠 rules 上色（新版没有 topicPath 这个键）
    layout      必须是嵌套对象（写成字符串会 Unknown panel type）

改面板就改这里再跑一遍，别手改 JSON。
"""

import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))


def plot(title, series, ylabel="", width=30):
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


def tree(items):
    if len(items) == 1:
        return items[0]
    mid = len(items) // 2
    return {"first": tree(items[:mid]), "second": tree(items[mid:]),
            "direction": "column", "splitPercentage": 50}


def build(panels, order):
    return {"configById": panels, "globalVariables": {}, "userNodes": {},
            "playbackConfig": {"speed": 1}, "layout": tree(order)}


# ============================================================ 布局1：链路体检
link = {
    "Indicator!rxalive": indicator(
        "/io/rx_alive.data",
        [("=", 1, "#20a060", "正在收到帧"),
         ("=", 0, "#e24b4a", "0.5 秒内无帧")],
        style="bulb", fallback="还没数据"),
    "Indicator!verdict": indicator(
        "/io/rx_verdict.data",
        [("=", "OK", "#20a060", "OK 收帧正常"),
         ("=", "STALLED", "#f0a020", "STALLED 掉帧"),
         ("=", "DATA_NO_FRAME", "#f0a020", "有字节无帧 · 速率错"),
         ("=", "NO_BYTES", "#e24b4a", "零字节 · 没接上")],
        fallback="NO DATA"),
    "Indicator!armed": indicator(
        "/io/tx_armed.data",
        [("=", 1, "#2f7de1", "允许下发"),
         ("=", 0, "#3a3f4b", "只读模式")],
        style="bulb", fallback="NO DATA"),
    "Indicator!mode": indicator(
        "/io/rx_mode_name.data",
        [("=", "AUTO_AIM", "#e24b4a", "下位机：自瞄"),
         ("=", "SMALL_BUFF", "#f0a020", "下位机：小符"),
         ("=", "BIG_BUFF", "#a855f7", "下位机：大符"),
         ("=", "IDLE", "#3a3f4b", "下位机：空闲")],
        fallback="未收到帧"),
    "Plot!rate": plot("双向速率：收得到 = rx 有绿线", [
        ("/io/rx_hz.data", "rx 上行帧率"),
        ("/io/tx_hz.data", "tx 下发帧率（未发时为 0）"),
    ], "Hz"),
    "Plot!count": plot("累计计数", [
        ("/io/rx_total.data", "收帧总数"),
        ("/io/rx_bytes.data", "收字节总数"),
    ], "个 / 字节"),
    "Plot!crc": plot("错误计数（持续增长 = 速率或接线有问题）", [
        ("/io/rx_crc_err.data", "CRC 校验失败"),
        ("/io/rx_head_err.data", "帧头误判（滑动重同步次数）"),
    ], "次"),
    "Plot!age": plot("最近一帧距今（看抖动，别只看平均帧率）", [
        ("/io/rx_last_age_ms.data", "rx 帧龄 ms"),
        ("/io/tx_last_age_ms.data", "tx 帧龄 ms"),
    ], "ms"),
    "Plot!att": plot("上行姿态（四元数反解，一定是度）", [
        ("/io/rx_yaw_deg.data", "yaw"),
        ("/io/rx_pitch_deg.data", "pitch"),
        ("/io/rx_roll_deg.data", "roll"),
    ], "deg"),
    "Plot!ball": plot("弹道与弹数", [
        ("/io/rx_bullet_speed.data", "弹速"),
        ("/io/rx_bullet_count.data", "累计弹数"),
    ], "m/s / 发"),
}
link_order = ["Indicator!rxalive", "Indicator!verdict", "Plot!rate", "Plot!count",
              "Plot!crc", "Indicator!armed", "Indicator!mode", "Plot!att",
              "Plot!ball", "Plot!age"]

# ============================================================ 布局2：收发闭环
loop = {
    "Plot!cmpy": plot("yaw：我发的指令 vs 云台实际（两条重合 = 跟随正常）", [
        ("/io/tx_yaw_deg.data", "下发指令 yaw"),
        ("/io/rx_yaw_deg.data", "上行实际 yaw"),
    ], "deg"),
    "Plot!cmpp": plot("pitch：指令 vs 实际", [
        ("/io/tx_pitch_deg.data", "下发指令 pitch"),
        ("/io/rx_pitch_deg.data", "上行实际 pitch"),
    ], "deg"),
    "Plot!err": plot("跟随误差 = 实际 − 指令（含串口往返 + 机械响应）", [
        ("/io/err_yaw_deg.data", "yaw 误差"),
        ("/io/err_pitch_deg.data", "pitch 误差"),
    ], "deg"),
    "Plot!rate": plot("收发速率同时有值 = 双向都通", [
        ("/io/rx_hz.data", "rx 上行"),
        ("/io/tx_hz.data", "tx 下发"),
    ], "Hz"),
    "Plot!totals": plot("累计帧数", [
        ("/io/tx_total.data", "已下发帧"),
        ("/io/rx_total.data", "已收到帧"),
    ], "帧"),
    "Plot!cmdvel": plot("下发的角速度/角加速度（VisionToGimbal 里的 4 个字段）", [
        ("/io/tx_yaw_vel.data", "yaw_vel"),
        ("/io/tx_pitch_vel.data", "pitch_vel"),
        ("/io/tx_yaw_acc.data", "yaw_acc"),
        ("/io/tx_pitch_acc.data", "pitch_acc"),
    ], "raw 单位"),
    "Plot!att": plot("上行姿态", [
        ("/io/rx_yaw_deg.data", "yaw"),
        ("/io/rx_pitch_deg.data", "pitch"),
    ], "deg"),
    "Plot!errs": plot("链路错误", [
        ("/io/tx_err.data", "写失败次数"),
        ("/io/rx_crc_err.data", "上行 CRC 错"),
    ], "次"),
    "Indicator!txmode": indicator(
        "/io/tx_mode_name.data",
        [("=", "TRACK_FIRE", "#e24b4a", "下发：开火"),
         ("=", "TRACK", "#2f7de1", "下发：控云台"),
         ("=", "RELEASE", "#3a3f4b", "下发：放行 mode=0")],
        fallback="还没发过"),
    "Indicator!tfire": indicator(
        "/io/tx_fire.data",
        [("=", 1, "#e24b4a", "FIRE"), ("=", 0, "#3a3f4b", "不发弹")],
        style="bulb", fallback="还没发过"),
}
loop_order = ["Plot!cmpy", "Plot!cmpp", "Indicator!txmode", "Indicator!tfire",
              "Plot!err", "Plot!rate", "Plot!totals", "Plot!cmdvel",
              "Plot!att", "Plot!errs"]

FILES = {
    "layout_1_link.json": build(link, link_order),
    "layout_2_loop.json": build(loop, loop_order),
}


def main():
    for fn, data in FILES.items():
        with open(os.path.join(HERE, fn), "w", encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False, indent=2)
        refs = set()
        for p in data["configById"].values():
            for s in p.get("paths", []):
                refs.add(s["value"])
            if "path" in p:
                refs.add(p["path"])
        print(f"{fn:24s} 面板 {len(data['configById']):2d}  引用 {len(refs):2d} 个通道")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
