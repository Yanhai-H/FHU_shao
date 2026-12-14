#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""按应用层程序检查 yaml 配置的必需键。

用法:
    ./启动/check_config.py --program=auto_aim_debug_mpc --config=build/cpu_cfg/standard3.yaml

退出码: 0 齐全 / 1 有缺失 / 2 无法检查(PyYAML 缺失或文件打不开)

键清单来自各功能组构造函数实际读取的键，见:
    io/camera.cpp        camera_name, exposure_ms, gain|gamma, vid_pid
    io/cboard.cpp        quaternion_canid, bullet_speed_canid, send_canid, can_interface
    io/gimbal/gimbal.cpp com_port
    tasks/auto_aim/yolo* yolo_name, device, threshold, min_confidence, use_roi, roi.x/y/width/height, <yolo>_model_path, use_traditional
    tasks/auto_aim/solver R_gimbal2imubody, R_camera2gimbal, t_camera2gimbal, camera_matrix, distort_coeffs
    tasks/auto_aim/tracker enemy_color, min_detect_count, max_temp_lost_count, outpost_max_temp_lost_count
    tasks/auto_aim/aimer  yaw_offset, pitch_offset, comming_angle, leaving_angle, high/low_speed_delay_time, decision_speed
    tasks/auto_aim/shooter first/second_tolerance, judge_distance, auto_fire
    tasks/auto_aim/planner fire_thresh, max_yaw_acc, Q_yaw, R_yaw, max_pitch_acc, Q_pitch, R_pitch
    tasks/auto_buff/*      model, yaw_offset, pitch_offset, fire_gap_time, predict_time
"""
import argparse
import os
import sys

try:
    import yaml
except ImportError:
    print("  [--] 未安装 PyYAML，跳过配置体检")
    sys.exit(2)

GROUP_KEYS = {
    "cboard": [
        "quaternion_canid", "bullet_speed_canid", "send_canid", "can_interface",
    ],
    "gimbal": ["com_port"],
    "solver": [
        "R_gimbal2imubody", "R_camera2gimbal", "t_camera2gimbal",
        "camera_matrix", "distort_coeffs",
    ],
    "tracker": [
        "enemy_color", "min_detect_count", "max_temp_lost_count",
        "outpost_max_temp_lost_count",
    ],
    "aimer": [
        "yaw_offset", "pitch_offset", "comming_angle", "leaving_angle",
        "high_speed_delay_time", "low_speed_delay_time", "decision_speed",
    ],
    "shooter": [
        "first_tolerance", "second_tolerance", "judge_distance", "auto_fire",
    ],
    "planner": [
        "yaw_offset", "pitch_offset", "fire_thresh", "decision_speed",
        "high_speed_delay_time", "low_speed_delay_time",
        "max_yaw_acc", "Q_yaw", "R_yaw",
        "max_pitch_acc", "Q_pitch", "R_pitch",
    ],
    "buff": [
        "model", "yaw_offset", "pitch_offset", "fire_gap_time", "predict_time",
    ],
}

PROGRAM_GROUPS = {
    "standard":            ["camera", "cboard", "yolo", "solver", "tracker", "aimer", "shooter"],
    "mt_standard":         ["camera", "cboard", "yolo", "solver", "tracker", "aimer", "shooter"],
    "mt_auto_aim_debug":   ["camera", "cboard", "yolo", "solver", "tracker", "aimer", "shooter"],
    "uav":                 ["camera", "cboard", "yolo", "solver", "tracker", "aimer", "shooter"],
    "uav_debug":           ["camera", "cboard", "yolo", "solver", "tracker", "aimer", "shooter"],
    "standard_mpc":        ["camera", "gimbal", "yolo", "solver", "tracker", "planner"],
    "auto_aim_debug_mpc":  ["camera", "gimbal", "yolo", "solver", "tracker", "planner"],
    "auto_buff_debug":     ["camera", "cboard", "solver", "buff"],
    "auto_buff_debug_mpc": ["camera", "gimbal", "solver", "buff"],
    "auto_aim_test":       ["yolo", "solver", "tracker", "aimer"],
    "auto_buff_test":      ["solver", "buff"],
    "camera_test":         ["camera"],
    "camera_detect_test":  ["camera", "yolo"],
    "planner_test":        ["planner"],
    "planner_test_offline": ["planner"],
}

CAMERA_FIELDS = {
    "hikrobot":   ["camera_name", "exposure_ms", "gain", "vid_pid"],
    "mindvision": ["camera_name", "exposure_ms", "gamma", "vid_pid"],
}


def yolo_keys(cfg):
    name = cfg.get("yolo_name", "yolov5")
    keys = [
        "yolo_name", "device", "threshold", "min_confidence", "use_roi",
        "roi.x", "roi.y", "roi.width", "roi.height", "%s_model_path" % name,
    ]
    if name == "yolov5":
        keys.append("use_traditional")
    return keys


def camera_keys(cfg):
    name = cfg.get("camera_name", "hikrobot")
    return CAMERA_FIELDS.get(name, ["camera_name", "exposure_ms", "vid_pid"])


def get_nested(cfg, dotted):
    cur = cfg
    for part in dotted.split("."):
        if not isinstance(cur, dict) or part not in cur or cur[part] is None:
            return False
        cur = cur[part]
    return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--program", required=True)
    ap.add_argument("--config", required=True)
    args = ap.parse_args()

    groups = PROGRAM_GROUPS.get(args.program)
    if groups is None:
        print("  [--] 未登记的程序 %s，跳过配置体检" % args.program)
        return 0

    try:
        with open(args.config, "r", encoding="utf-8") as f:
            cfg = yaml.safe_load(f) or {}
    except Exception as exc:  # noqa: BLE001
        print("  [!!] 无法读取配置 %s: %s" % (args.config, exc))
        return 2

    needed = []
    for g in groups:
        if g == "camera":
            needed += camera_keys(cfg)
        elif g == "yolo":
            needed += yolo_keys(cfg)
        else:
            needed += GROUP_KEYS[g]

    # 去重保序
    seen = set()
    ordered = [k for k in needed if not (k in seen or seen.add(k))]
    missing = [k for k in ordered if not get_nested(cfg, k)]

    shown = os.path.relpath(args.config)
    if not missing:
        print("  [ok] 配置体检通过（%d 个必需键，%s）" % (len(ordered), shown))
        return 0

    print("  [!!] 配置缺 %d 个必需键（%s）:" % (len(missing), shown))
    for k in missing:
        print("       - %s" % k)
    hints = {
        "com_port": "CAN 版配置没有 com_port；串口版请改用 configs/standard3.yaml",
        "fire_thresh": "缺 planner 段；sentry.yaml 是旧 CAN 配置，规划器请用 standard3.yaml",
        "model": "缺 buff_detector 段；打符请用 standard3.yaml",
        "gain": "camera_name=hikrobot 需要 gain",
        "gamma": "camera_name=mindvision 需要 gamma",
    }
    printer = False
    for k in missing:
        if k in hints:
            if not printer:
                print("    建议:")
                printer = True
            print("       * %s: %s" % (k, hints[k]))
    return 1


if __name__ == "__main__":
    sys.exit(main())
