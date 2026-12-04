#!/usr/bin/python3
"""生成「能真正跑起来」的运行配置：补 com_port、从补丁配置借缺失键、降级 GPU。

为什么需要它
    configs/sentry.yaml 是 CBoard 时代的配置，`*_mpc` 这条路（io::Gimbal +
    新 planner）要的几个键它根本没有。直接拿 sentry.yaml 起 auto_aim_debug_mpc，
    走到 planner 构造就会看到 `[YAML] fire_thresh not found!` 然后 exit(1)。

三种可选做法里选了第三种
    1. 改 configs/sentry.yaml        —— 动项目文件，换机器就不对
    2. 让用户自己补                 —— 补哪个、补多少值全靠猜
    3. 另存一份生成件 _gen/*.run.yaml —— 缺的键从标准配置借，逐条打印出来

借键原则
    只在「原配置没有这个键」时借，原配置有的值一律不动；
    --defaults 默认 configs/standard3.yaml（唯一带齐 mpc 键的配置）。
"""

import argparse
import os
import sys

try:
    import yaml
except ImportError:
    sys.exit("[gen_config] 缺少 PyYAML（sudo apt install python3-yaml）")

# auto_aim_debug_mpc 这条链路上各构造函数真正会读的键（按读取点整理）
REQUIRED = [
    # io::Gimbal
    "com_port",
    # io::Camera
    "camera_name", "exposure_ms", "vid_pid",
    # auto_aim::YOLO / yolov5
    "yolo_name", "device", "threshold", "min_confidence", "use_roi", "use_traditional",
    # auto_aim::Tracker
    "enemy_color", "min_detect_count", "max_temp_lost_count", "outpost_max_temp_lost_count",
    # auto_aim::Planner
    "yaw_offset", "pitch_offset", "fire_thresh", "decision_speed",
    "high_speed_delay_time", "low_speed_delay_time",
    "max_yaw_acc", "Q_yaw", "R_yaw", "max_pitch_acc", "Q_pitch", "R_pitch",
    # auto_aim::Solver
    "R_gimbal2imubody", "R_camera2gimbal", "t_camera2gimbal",
    "camera_matrix", "distort_coeffs",
]


def load(path):
    with open(path, "r", encoding="utf-8") as f:
        d = yaml.safe_load(f) or {}
    if not isinstance(d, dict):
        sys.exit(f"[gen_config] {path} 顶层不是映射，解析失败")
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", required=True, help="选中的配置（如 configs/sentry.yaml）")
    ap.add_argument("--dst", default="", help="输出路径；--report 时可省略")
    ap.add_argument("--defaults", default="configs/standard3.yaml",
                    help="缺失键的借用来源；传空字符串则不借")
    ap.add_argument("--com-port", default="", help="写入的 com_port（tap 模式会是 pty 路径）")
    ap.add_argument("--default-com-port", default="/dev/gimbal")
    ap.add_argument("--device", default="CPU", choices=["CPU", "GPU", "keep"])
    ap.add_argument("--report", action="store_true", help="只报告不写文件（给 check.sh 用）")
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()

    if not os.path.isfile(args.src):
        sys.exit(f"[gen_config] 找不到配置 {args.src}")
    cfg = load(args.src)
    changes = []

    # ---- 1. 从 donor 借缺失键
    if args.defaults:
        donor_path = args.defaults
        if not os.path.isabs(donor_path) and not os.path.isfile(donor_path):
            # 允许在 sp_vision_25 根目录之外调用
            alt = os.path.join(os.path.dirname(os.path.abspath(args.src)), "..", donor_path)
            donor_path = os.path.normpath(alt)
        if os.path.isfile(donor_path):
            donor = load(donor_path)
            borrowed = [k for k in donor if k not in cfg]
            for k in borrowed:
                cfg[k] = donor[k]
            if borrowed:
                changes.append(f"从 {os.path.basename(donor_path)} 借来 {len(borrowed)} 个缺失键: "
                               + ", ".join(borrowed))
        else:
            changes.append(f"借键来源不存在: {donor_path}")

    # ---- 2. com_port：io::Gimbal 的硬依赖
    want = args.com_port or args.default_com_port
    if "com_port" not in cfg:
        cfg["com_port"] = want
        changes.append(f"com_port 缺失 → 写入 {want}")
    elif args.com_port and cfg["com_port"] != want:
        changes.append(f"com_port {cfg['com_port']} → {want}")
        cfg["com_port"] = want

    # ---- 3. device 降级（与 run_test.sh 一致）
    if args.device in ("CPU",) and str(cfg.get("device", "")).upper() == "GPU":
        cfg["device"] = "CPU"
        changes.append("device: GPU → CPU（与 run_test.sh 行为一致）")
    elif args.device == "GPU" and str(cfg.get("device", "")).upper() != "GPU":
        cfg["device"] = "GPU"
        changes.append("device → GPU（显式指定）")

    # ---- 4. 还差什么
    missing = [k for k in REQUIRED if k not in cfg]
    if str(cfg.get("camera_name")) == "hikrobot" and "gain" not in cfg:
        missing.append("gain")
    if str(cfg.get("camera_name")) == "mindvision" and "gamma" not in cfg:
        missing.append("gamma")
    roi = cfg.get("roi") or {}
    if not isinstance(roi, dict) or any(k not in roi for k in ("x", "y", "width", "height")):
        missing.append("roi.{x,y,width,height}")

    if not args.quiet:
        for c in changes:
            print(f"[gen_config] {c}")
        if missing:
            print(f"[gen_config] {chr(33)} 仍缺 {len(missing)} 个必读键: {', '.join(missing)}")
        elif not args.report:
            print("[gen_config] 必读键齐全")

    if missing:
        return 4
    if args.report:
        return 0
    if not args.dst:
        sys.exit("[gen_config] 需要 --dst")

    os.makedirs(os.path.dirname(os.path.abspath(args.dst)), exist_ok=True)
    with open(args.dst, "w", encoding="utf-8") as f:
        yaml.safe_dump(cfg, f, allow_unicode=True, sort_keys=False)
    if not args.quiet:
        print(f"[gen_config] 已生成 {args.dst}（{len(cfg)} 个键）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
