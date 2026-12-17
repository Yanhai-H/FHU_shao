#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""手眼标定质量校验：把标定结果代回去，看标定板在世界系里是否"不动"

原理
----
采集时标定板固定在墙上/支架上（世界系静止），只有云台在转。给定标定结果
(R_camera2gimbal, t_camera2gimbal) 后，对每一帧：
    板在相机系  T_board2cam  ← findCirclesGrid + solvePnP(IPPE)
    相机在云台系 T_camera2gimbal
    云台在世界系 R_gimbal2world ← 四元数 q
    ⇒ 板在世界系 T_board2world = T_gimbal2world · T_camera2gimbal · T_board2cam
如果标定结果准确，所有帧算出来的 T_board2world 应该几乎相同。
位置/姿态离散度越小越好；明显偏大说明结果不可靠（姿态变化太少、板子动过、
内参不对或时间没对上）。

用法
----
  /usr/bin/python3 verify.py --data-dir _run/img_with_q \
      --config _run/calibration_handeye.yaml --result _run/handeye_result.yaml
"""

import argparse
import math
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))


def quat_wxyz_to_R(w, x, y, z):
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-9:
        return None
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=float)


def rot_angle_deg(R):
    c = max(-1.0, min(1.0, (float(np.trace(R)) - 1.0) / 2.0))
    return math.degrees(math.acos(c))


def read_q_txt(path):
    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        parts = fh.read().split()
    if len(parts) < 4:
        return None
    try:
        return tuple(float(v) for v in parts[:4])
    except ValueError:
        return None


def main(argv=None):
    ap = argparse.ArgumentParser(description="手眼标定质量校验（板子世界位姿离散度）")
    ap.add_argument("--data-dir", required=True, help="采集目录（1.jpg + 1.txt ...）")
    ap.add_argument("--config", required=True, help="合并配置 _run/calibration_handeye.yaml")
    ap.add_argument("--result", default=os.path.join(HERE, "_run", "handeye_result.yaml"),
                    help="手眼标定结果 yaml")
    args = ap.parse_args(argv)

    try:
        import cv2
    except Exception as exc:
        print("[错误] import cv2 失败: %s" % exc)
        return 2
    try:
        with open(args.config, "r", encoding="utf-8") as fh:
            cfg = yaml.safe_load(fh)
        with open(args.result, "r", encoding="utf-8") as fh:
            res = yaml.safe_load(fh)
    except Exception as exc:
        print("[错误] 读配置/结果失败: %s" % exc)
        return 2

    cols = int(cfg["pattern_cols"])
    rows = int(cfg["pattern_rows"])
    dist = float(cfg["center_distance_mm"])
    K = np.array(cfg["camera_matrix"], dtype=float).reshape(3, 3)
    D = np.array(cfg["distort_coeffs"], dtype=float).reshape(-1, 1)
    R_g2ib = np.array(cfg.get("R_gimbal2imubody", [1, 0, 0, 0, 1, 0, 0, 0, 1]),
                      dtype=float).reshape(3, 3)
    R_c2g = np.array(res["R_camera2gimbal"], dtype=float).reshape(3, 3)
    t_c2g_mm = np.array(res["t_camera2gimbal"], dtype=float).reshape(3) * 1000.0

    obj = np.array([[j * dist, i * dist, 0.0] for i in range(rows) for j in range(cols)],
                   dtype=np.float64)

    rs, ts, reproj, qs = [], [], [], []
    total = 0
    miss_detect = 0
    miss_q = 0
    i = 1
    while True:
        img_path = os.path.join(args.data_dir, "%d.jpg" % i)
        q_path = os.path.join(args.data_dir, "%d.txt" % i)
        if not os.path.exists(img_path):
            break
        total += 1
        img = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
        q = read_q_txt(q_path) if os.path.exists(q_path) else None
        if img is None:
            miss_detect += 1
            i += 1
            continue
        if q is None:
            miss_q += 1
            i += 1
            continue
        R_imu = quat_wxyz_to_R(*q)
        if R_imu is None:
            miss_q += 1
            i += 1
            continue
        ok, centers = cv2.findCirclesGrid(img, (cols, rows), None)
        if not ok or centers is None or len(centers) != cols * rows:
            miss_detect += 1
            i += 1
            continue
        try:
            ok_pnp, rvec, tvec = cv2.solvePnP(obj, centers, K, D, flags=cv2.SOLVEPNP_IPPE)
        except Exception:
            ok_pnp = False
        if not ok_pnp:
            miss_detect += 1
            i += 1
            continue
        R_b2c, _ = cv2.Rodrigues(rvec)
        t_b2c = tvec.reshape(3)

        proj, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
        err = np.linalg.norm(proj.reshape(-1, 2) - centers.reshape(-1, 2), axis=1)
        reproj.append((float(np.mean(err)), float(np.max(err)), i))

        R_g2w = R_g2ib.T @ R_imu @ R_g2ib
        R_b2w = R_g2w @ R_c2g @ R_b2c
        t_b2w = R_g2w @ (R_c2g @ t_b2c + t_c2g_mm)
        rs.append((i, R_b2w))
        ts.append((i, t_b2w))
        qs.append((i, R_imu))
        i += 1

    print("[校验] 扫描 %d 组，成功 %d 组（未识别 %d，四元数缺失 %d）"
          % (total, len(rs), miss_detect, miss_q))
    if len(rs) < 3:
        print("[判定] 差：有效帧不足 3 组，无法校验/标定")
        return 1

    if reproj:
        mean_r = float(np.mean([r[0] for r in reproj]))
        worst = max(reproj, key=lambda r: r[1])
        print("[校验] 单帧重投影误差: 平均 %.3f px，最大 %.3f px（帧 %d）"
              % (mean_r, worst[1], worst[2]))

    # 云台姿态变化范围：手眼标定需要云台转到不同姿态，只动一点点解不出来
    if len(qs) >= 2:
        rot_spread = 0.0
        for a in range(len(qs)):
            for b in range(a + 1, len(qs)):
                rot_spread = max(rot_spread, rot_angle_deg(qs[a][1].T @ qs[b][1]))
        print("[校验] 云台姿态变化范围: %.2f°（两帧之间最大转角；<10° 太小，解不可靠）"
              % rot_spread)
        if rot_spread < 10.0:
            print("[警告] 云台姿态变化太小（<10°）：请让云台在 yaw/pitch 方向明显转动后"
                  "再采集，每张姿态差至少 10~20°，共 10~20 个姿态")

    t_mean = np.mean([t for _, t in ts], axis=0)
    M = np.sum([R for _, R in rs], axis=0)
    U, _, Vt = np.linalg.svd(M)
    R_mean = U @ np.diag([1.0, 1.0, np.linalg.det(U @ Vt)]) @ Vt

    pos_errs, rot_errs = [], []
    for (idx, R), (_, t) in zip(rs, ts):
        pos_errs.append((float(np.linalg.norm(t - t_mean)), idx))
        rot_errs.append((rot_angle_deg(R_mean.T @ R), idx))
    pos_rms = math.sqrt(float(np.mean([e * e for e, _ in pos_errs])))
    rot_rms = math.sqrt(float(np.mean([e * e for e, _ in rot_errs])))
    pos_max = max(pos_errs, key=lambda x: x[0])
    rot_max = max(rot_errs, key=lambda x: x[0])

    print("[校验] 标定板世界位姿离散度（板子没动，越接近 0 越好）:")
    print("       位置 RMS %.2f mm / 最大 %.2f mm（帧 %d）"
          % (pos_rms, pos_max[0], pos_max[1]))
    print("       姿态 RMS %.3f° / 最大 %.3f°（帧 %d）"
          % (rot_rms, rot_max[0], rot_max[1]))
    print("       板中心均值 (云台世界系): [%.1f, %.1f, %.1f] mm"
          % (t_mean[0], t_mean[1], t_mean[2]))

    if pos_rms < 5.0 and rot_rms < 1.0:
        print("[判定] 好：结果自洽（位置 < 5 mm 且姿态 < 1°）")
        return 0
    if pos_rms < 20.0 and rot_rms < 3.0:
        print("[判定] 一般：可接受，但建议补拍更多不同姿态（尤其 pitch/roll）")
        return 0
    print("[判定] 差：离散度偏大，建议检查——标定板是否固定、姿态变化是否够大、"
          "内参是否与当前分辨率匹配、保存时云台是否停稳")
    return 1


if __name__ == "__main__":
    sys.exit(main())
