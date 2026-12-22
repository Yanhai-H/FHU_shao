#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""
tune_schema.py —— 功能13.2 调参字段单一真源（与 sentry_noros / sentry_ros2 的 apply_control 对齐）

功能13.2 相比 13：新增 control.json 的 "yaml" 段（sentry.yaml 里除标定外的参数热覆盖）
与 /startup 启动项覆盖（写 startup_overrides.yaml，下次启动由 gen_config 合并）。

C++ 的 apply_control 里 bool/string 字段用 j.value(key, fallback)，类型不符会抛
nlohmann::json::type_error（未被 catch）→ 直接把 sentry 进程带崩。
所以任何写入 control.json 的入口（WS publish / tune.py）都先过这里的 sanitize()：
  · 未知键丢弃（避免垃圾字段越积越多）
  · 数值字段要求 number（排除 bool），按 apply_control 的 clamp 范围夹紧
  · int 字段取整；bool 字段必须是 true/false；frame_mode 必须是 auto/merged/omni/legacy
  · 顶层 camera 必须是对象，只保留 6 个已知子键

注意：apply_control 对缺键 = 保持当前值，所以调用方应只传**改动的键**。
"""

import json
import math
import os

# ---------------------------------------------------------------------------
# 字段表（范围 / 类型完全照抄 src/sentry_ros2.cpp:438-514）
#   type: "float" | "int" | "bool" | "enum"
#   enum 的 opts 为允许值列表
# ---------------------------------------------------------------------------
FIELDS = {
    # ---- 算法（转发 auto_aim::tuning()）
    "yolo_conf":          {"type": "float", "min": -1.0, "max": 1.0, "default": -1.0},
    "ekf_accel_var":      {"type": "float", "min": 1.0, "max": 1e4, "default": 100.0},
    "ekf_angular_var":    {"type": "float", "min": 1.0, "max": 1e4, "default": 400.0},
    "ekf_meas_scale":     {"type": "float", "min": 0.05, "max": 20.0, "default": 1.0},
    "min_detect_count":   {"type": "int", "min": -1, "max": 50, "default": -1},
    "max_temp_lost":      {"type": "int", "min": -1, "max": 500, "default": -1},
    "delay_time":         {"type": "float", "min": -1.0, "max": 1.0, "default": -1.0},
    "yaw_offset_deg":     {"type": "float", "min": -10.0, "max": 10.0, "default": 0.0},
    "pitch_offset_deg":   {"type": "float", "min": -10.0, "max": 10.0, "default": 0.0},
    "shoot_gate_deg":     {"type": "float", "min": 0.05, "max": 30.0, "default": 2.0},
    # ---- 运行
    "mode_override":      {"type": "int", "min": -1000, "max": 1000, "default": -1},
    "fire_enable":        {"type": "bool", "default": True},
    "bullet_speed_sim":   {"type": "float", "min": 10.0, "max": 30.0, "default": 22.0},
    "sim_yaw_deg":        {"type": "float", "min": -360.0, "max": 360.0, "default": 0.0},
    "sim_pitch_deg":      {"type": "float", "min": -90.0, "max": 90.0, "default": 0.0},
    "sim_sweep":          {"type": "bool", "default": False},
    "img_fps":            {"type": "float", "min": 1.0, "max": 60.0, "default": 15.0},
    "jpeg_quality":       {"type": "int", "min": 20, "max": 95, "default": 70},
    "img_max_side":       {"type": "int", "min": 320, "max": 1920, "default": 800},
    "publish_images":     {"type": "bool", "default": True},
    # ---- 导航 / 帧
    "nav_enable":         {"type": "bool", "default": True},
    # 运动选项：车体朝向（大 yaw）是否固定（true=全向平移 wz=0；false=差速转向 vy=0）。
    # 由 Python lidar_bridge.set_nav_fix_yaw 热切（C++ 不读此键，不参与 apply_control）
    "nav_fix_yaw":        {"type": "bool", "default": True},
    # 实车轴映射只在 Python 下发前生效；当前左右正确、前后相反，故默认 -1。
    "nav_vx_sign":        {"type": "enum", "opts": (-1, 1), "default": -1},
    "nav_max_vx":         {"type": "float", "min": 0.05, "max": 3.0, "default": 1.2},
    "nav_max_vy":         {"type": "float", "min": 0.05, "max": 3.0, "default": 1.2},
    "nav_max_wz":         {"type": "float", "min": 0.05, "max": 6.0, "default": 2.0},
    "nav_timeout_ms":     {"type": "float", "min": 50.0, "max": 5000.0, "default": 500.0},
    "nav_rate_hz":        {"type": "float", "min": 1.0, "max": 50.0, "default": 20.0},
    # 29B 云台帧独立节拍：0=跟图像帧（≈相机 fps），>0=固定 Hz（仅非合并模式生效）
    "tx_rate_hz":         {"type": "float", "min": 0.0, "max": 500.0, "default": 0.0},
    "frame_mode":         {"type": "enum", "opts": ("auto", "merged", "omni", "legacy"), "default": "omni"},
    "ros2_enable":        {"type": "bool", "default": True},
}

# C++ 侧不 clamp 的相机项：这里给宽松的合法区间防手滑（真正的范围由相机 SDK 定）
CAMERA_FIELDS = {
    "exposure_ms":    {"type": "float", "min": -1.0, "max": 1e5, "default": -1.0},
    "gain":           {"type": "float", "min": -1.0, "max": 100.0, "default": -1.0},
    "throughput_mbs": {"type": "float", "min": -1.0, "max": 1e4, "default": -1.0},
    "max_fps":        {"type": "float", "min": -1.0, "max": 1e3, "default": -1.0},
    "roi_w":          {"type": "int", "min": -1, "max": 1e4, "default": -1},
    "roi_h":          {"type": "int", "min": -1, "max": 1e4, "default": -1},
}


# ---------------------------------------------------------------------------
# 功能13.2：control.json 的 "yaml" 段 —— sentry.yaml 里除标定外的参数热覆盖
#   语义：出现在 control.json 的 yaml 对象里 = 覆盖；删掉/置 null = 恢复 yaml 原值
#   不做上下限夹紧，只校验类型（C++ 端类型不符会直接忽略，不会崩）
# ---------------------------------------------------------------------------
YAML_FIELDS = {
    "enemy_color":                {"type": "enum", "opts": ("red", "blue")},
    "threshold":                  {"type": "float"},
    "use_traditional":            {"type": "bool"},
    "use_roi":                    {"type": "bool"},
    "max_angle_error":            {"type": "float"},
    "min_lightbar_ratio":         {"type": "float"},
    "max_lightbar_ratio":         {"type": "float"},
    "min_lightbar_length":        {"type": "float"},
    "min_armor_ratio":            {"type": "float"},
    "max_armor_ratio":            {"type": "float"},
    "max_side_ratio":             {"type": "float"},
    "max_rectangular_error":      {"type": "float"},
    "outpost_max_temp_lost_count": {"type": "int"},
    "yaw_offset":                 {"type": "float"},
    "pitch_offset":               {"type": "float"},
    "comming_angle":              {"type": "float"},
    "leaving_angle":              {"type": "float"},
    "left_yaw_offset":            {"type": "float"},
    "right_yaw_offset":           {"type": "float"},
    "decision_speed":             {"type": "float"},
    "high_speed_delay_time":      {"type": "float"},
    "low_speed_delay_time":       {"type": "float"},
    "first_tolerance":            {"type": "float"},
    "second_tolerance":           {"type": "float"},
    "judge_distance":             {"type": "float"},
    "auto_fire":                  {"type": "bool"},
}
ROI_FIELDS = ("x", "y", "width", "height")

# ---------------------------------------------------------------------------
# 功能13.2：启动项（写 startup_overrides.yaml，下次 start.sh 生成配置时合并）
#   这些参数 C++ 只在启动时读一次，运行中改不了；改这里 = 下次启动生效
# ---------------------------------------------------------------------------
STARTUP_FIELDS = {
    "yolo_name": "str", "classify_model": "str",
    "yolo11_model_path": "str", "yolov8_model_path": "str", "yolov5_model_path": "str",
    "device": "str", "camera_name": "str", "vid_pid": "str", "com_port": "str",
    "can_interface": "str",
    "image_width": "int", "image_height": "int",
    "fov_h": "float", "fov_v": "float",
    "usb_frame_rate": "float", "usb_exposure": "float", "usb_gamma": "float", "usb_gain": "float",
    "quaternion_canid": "int", "bullet_speed_canid": "int", "send_canid": "int",
    "mode": "int",
}


def _is_num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _coerce(key, name, spec, v, out, warns, clamp=True):
    """把单个值按 spec 校验/夹紧写入 out[key]；不合法返回 False 并记录警告（name 用于提示）

    clamp=False 时只校验类型（有限数值 / int 取整），不做 min/max 夹紧（功能13 要求数值可任意改）。
    """
    t = spec["type"]
    if t == "bool":
        if not isinstance(v, bool):
            warns.append("%s: 需要 true/false，收到 %r（已忽略）" % (name, v))
            return False
        out[key] = v
        return True
    if t == "enum":
        opts = spec["opts"]
        # 常规枚举是字符串；nav_vx_sign 用数值枚举 (-1, 1)，保留数值类型写盘。
        if isinstance(v, bool) or v not in opts:
            warns.append("%s: 只能是 %s，收到 %r（已忽略）" %
                         (name, "/".join(str(o) for o in opts), v))
            return False
        out[key] = v
        return True
    if not _is_num(v):
        warns.append("%s: 需要数值，收到 %r（已忽略）" % (name, v))
        return False
    val = float(v)
    if clamp:
        lo, hi = spec["min"], spec["max"]
        c = min(max(val, lo), hi)
        if c != val:
            warns.append("%s: %r 超出 [%s, %s]，已夹紧为 %s" % (name, v, lo, hi, c))
        val = c
    if t == "int":
        out[key] = int(round(val))
    else:
        out[key] = val
    return True


def sanitize(data, clamp=False):
    """校验 WS/CLI 传来的增量补丁 → (clean_dict, warnings)

    clean_dict 结构仍保持原始层级（camera / yaml 为嵌套 dict），只含合法字段。
    clamp=False（功能13.2 默认）：数值不按 min/max 夹紧，只要求是有限数值；int 取整。
    yaml 段里值为 None 表示「清除该覆盖、恢复 yaml 原值」。
    """
    clean = {}
    warns = []
    if not isinstance(data, dict):
        return clean, ["顶层必须是 JSON 对象"]
    for k, v in data.items():
        if k == "camera":
            if not isinstance(v, dict):
                warns.append("camera: 需要对象（如 {\"exposure_ms\": 2.0}），已忽略")
                continue
            cam = {}
            for ck, cv in v.items():
                spec = CAMERA_FIELDS.get(ck)
                if spec is None:
                    warns.append("camera.%s: 未知字段（已忽略）" % ck)
                    continue
                _coerce(ck, "camera." + ck, spec, cv, cam, warns, clamp=clamp)
            if cam:
                clean["camera"] = cam
            continue
        if k == "yaml":
            if not isinstance(v, dict):
                warns.append("yaml: 需要对象（如 {\"threshold\": 150}），已忽略")
                continue
            yclean = {}
            for yk, yv in v.items():
                if yk == "roi":
                    if yv is None:
                        yclean["roi"] = None
                        continue
                    if not isinstance(yv, dict):
                        warns.append("yaml.roi: 需要对象 {x,y,width,height}（已忽略）")
                        continue
                    roi = {}
                    for rk, rv in yv.items():
                        if rk not in ROI_FIELDS:
                            warns.append("yaml.roi.%s: 未知字段（已忽略）" % rk)
                            continue
                        if rv is None:
                            roi[rk] = None
                            continue
                        if not _is_num(rv):
                            warns.append("yaml.roi.%s: 需要数值，收到 %r（已忽略）" % (rk, rv))
                            continue
                        roi[rk] = int(round(float(rv)))
                    if roi:
                        yclean["roi"] = roi
                    continue
                spec = YAML_FIELDS.get(yk)
                if spec is None:
                    warns.append("yaml.%s: 未知字段（已忽略）" % yk)
                    continue
                if yv is None:
                    yclean[yk] = None
                    continue
                _coerce(yk, "yaml." + yk, spec, yv, yclean, warns, clamp=False)
            if yclean:
                clean["yaml"] = yclean
            continue
        spec = FIELDS.get(k)
        if spec is None:
            warns.append("%s: 未知字段（已忽略）" % k)
            continue
        _coerce(k, k, spec, v, clean, warns, clamp=clamp)
    return clean, warns


def sanitize_startup(data):
    """校验 /startup（启动项覆盖）补丁 → (clean_dict, warnings)；None = 清除覆盖"""
    clean, warns = {}, []
    if not isinstance(data, dict):
        return clean, ["顶层必须是 JSON 对象"]
    for k, v in data.items():
        t = STARTUP_FIELDS.get(k)
        if t is None:
            warns.append("%s: 未知启动项（已忽略）" % k)
            continue
        if v is None:
            clean[k] = None
            continue
        if t == "str":
            if not isinstance(v, str) or not v.strip():
                warns.append("%s: 需要非空字符串，收到 %r（已忽略）" % (k, v))
                continue
            clean[k] = v.strip()
        elif t == "bool":
            if not isinstance(v, bool):
                warns.append("%s: 需要 true/false（已忽略）" % k)
                continue
            clean[k] = v
        elif t == "int":
            if not _is_num(v):
                warns.append("%s: 需要数值（已忽略）" % k)
                continue
            clean[k] = int(round(float(v)))
        else:
            if not _is_num(v):
                warns.append("%s: 需要数值（已忽略）" % k)
                continue
            clean[k] = float(v)
    return clean, warns


def deep_merge(base, patch):
    """把 patch 合并进 base 的副本（camera 做一层嵌套合并，其余覆盖）"""
    out = dict(base) if isinstance(base, dict) else {}
    for k, v in patch.items():
        if k == "camera" and isinstance(v, dict):
            cam = dict(out.get("camera") or {}) if isinstance(out.get("camera"), dict) else {}
            cam.update(v)
            out["camera"] = cam
        else:
            out[k] = v
    return out


def read_control(path):
    """读 control.json；不存在/解析失败/非对象 → {}"""
    try:
        with open(path, "r", encoding="utf-8") as f:
            d = json.load(f)
        return d if isinstance(d, dict) else {}
    except (OSError, ValueError):
        return {}


def write_control(path, d):
    """原子写（.tmp + os.replace），C++ 200ms 轮询永远读不到半截文件"""
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(d, f, ensure_ascii=False, indent=2)
        f.write("\n")
    os.replace(tmp, path)


def defaults():
    """Control 结构体的全部默认值（扁平 + camera 嵌套）"""
    d = {k: spec["default"] for k, spec in FIELDS.items()}
    d["camera"] = {k: spec["default"] for k, spec in CAMERA_FIELDS.items()}
    return d
