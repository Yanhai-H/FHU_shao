# 功能14：哨兵纯视觉（复制功能7，无雷达，43B/29B 串口协议）

从 `07_sentry_lidar_foxglove` 复制并裁剪：**保留功能7 的全部视觉能力**（YOLO 识别、
EKF、PnP 装甲板中心距离、3D 场景、Foxglove 桥、viewer.html、`io::Gimbal` 串口），
**去掉雷达/建图/导航**（不探测/不启动 Livox Mid-360S、不发 `/lidar/* /map/* /nav/*`、
布局与查看器里没有雷达面板），串口固定用 **43B 上行 + 29B 下行** 那份协议。

```
07_sentry_lidar_foxglove   ← 不动（视觉 + 雷达建图/导航 + 13B/38B 帧）
14_sentry_serial_foxglove  ← 本功能：纯视觉 + 43B 上行 / 29B 下行
```

## 与功能7 的区别

| | 功能7 | 功能14 |
|---|---|---|
| 雷达（Livox Mid-360S） | 有（建图 / A\* / 导航） | **无**（不探测、不启动、无相关话题） |
| 下行串口帧 | 云台 29B + 导航 13B（或合并 38B `'S','X'`） | **只有 29B `'S','P'` 云台帧** |
| 上行串口帧 | 43B `'S','P'` `GimbalToVision` | 同左 |
| C++ 启动参数 | `--nav-port=9877`（合并模式） | 固定 `--nav-port=0`（只发 29B 云台帧） |
| Foxglove 布局 | 21 面板（含雷达 3D / 地图 / 导航） | **14 面板**（纯视觉，见下） |
| viewer.html | 视觉 3D + PnP + 雷达 3D + 导航目标 | 视觉 3D + PnP + 图像 + JSON |
| 运行目录 | `_run/` | `_run/14_serial/`（与功能7 隔离） |

---

## 1. 一键启动

```bash
cd /home/feihu/sp_vision_25
New_Start/14_sentry_serial_foxglove/start.sh            # 自检 → 生成配置/布局 → 启可视化 → 跑哨兵
New_Start/14_sentry_serial_foxglove/start.sh --check    # 只自检，不启动
New_Start/14_sentry_serial_foxglove/start.sh --no-foxglove  # 只跑哨兵
New_Start/14_sentry_serial_foxglove/start.sh --no-camera --no-serial  # 无硬件验证链路（黑图 + 虚拟云台）
New_Start/14_sentry_serial_foxglove/start_hik.sh        # 海康专用（带 MVS 库检查 + camera_probe 预检 + 曝光/增益覆盖）
```

参数：`-c <配置>`、`--device <CPU|GPU>`、`--com-port <路径>`、`--keep-device`、
`--ws-port <端口>`、`--no-foxglove` / `--foxglove`、`--no-camera`、`--no-serial`、`--check`。
其余参数原样透传给 `build/sentry_noros`（如 `--nav-port=0` 已由脚本固定传入）。

运行文件在 `_run/14_serial/`：`sentry.run.yaml`、`control.json`、`ws_port`、`viz.log`、
`layout.log`、`foxglove.log`。

---

## 2. 通信协议：43B 上行 / 29B 下行（`io/gimbal/gimbal.hpp`）

- **上行（电控 → 视觉）43 字节**：`GimbalToVision`
  `head[2]='S','P'` + `mode` + `q[4]`(wxyz) + `yaw` + `yaw_vel` + `pitch` + `pitch_vel`
  + `bullet_speed` + `bullet_count(u16)` + `crc16`（CRC-16/MCRF4XX）
- **下行（视觉 → 电控）29 字节**：`VisionToGimbal`
  `head[2]='S','P'` + `mode`(0 不控 / 1 控云台不开火 / 2 控云台且开火)
  + `yaw` + `yaw_vel` + `yaw_acc` + `pitch` + `pitch_vel` + `pitch_acc` + `crc16`

功能14 **不发送** 13B `'S','N'` 导航帧，也**不走** 38B `'S','X'` 合并帧；
`start.sh` 固定给 C++ 传 `--nav-port=0`，`sentry_noros` 里没有导航链路 → 只发 29B 云台帧。
字段与编解码参考 `elec_protocol.py`（`--selftest` 可离线自检，`--monitor /dev/gimbal` 可只读监听）。

---

## 3. 数据链与话题

```
相机 → sentry_noros（C++）
        ├─ UDP 9870 JSON  → foxglove_sentry.py → Foxglove WS 8765
        ├─ UDP 9874 原图 JPEG 分片
        ├─ UDP 9875 标注图 JPEG 分片
        └─ 串口 /dev/gimbal：收 43B、发 29B
```

| 话题 | 类型 | 内容 |
|---|---|---|
| `/camera/raw` `/camera/annotated` | CompressedImage | 原图 / 标注图 |
| `/camera/pose` | PoseInFrame | 相机位姿（3D 跟随） |
| `/scene` | SceneUpdate | 装甲板 / 目标 / 瞄准点 / 弹道 / PnP 黄十字 / 云台坐标轴 |
| `/sentry/*` | 标量 | mode / serial_ok / camera_ok / fps / yolo_ms / 跟随误差 / tx_* 等 |
| `/sentry/pnp` | JSON | PnP 距离汇总（`dist_cam / dist_gimbal / gimbal_xyz / armors`） |
| `/sentry/raw` | JSON | 全量字段 |

**无** `/lidar/*`、`/map/*`、`/nav/*` 话题。

Foxglove 布局 `layout.json`（14 面板，`make_layout.py --check` 已校验）：
`3D!vision`、`Image!ann`、`Image!raw`、`Plot!pnp`、`Plot!sentry`、`Plot!perf`、`Plot!tx`、
`Indicator!mode/cam/ser/lock/fire`、`RawMessages!pnp`、`RawMessages!raw`。

反向控制：Foxglove Publish 面板发 `/tuning`（或 `/cmd`），字段同 `control.json`，
服务端写入 `_run/14_serial/control.json`，C++ 200ms 内热加载（曝光/增益/YOLO 阈值/EKF/图像限速等）。

**下行 29B 发送节拍**：`control.json` 的 `tx_rate_hz`（1–500Hz，热调）——
`start.sh` 默认写入 **60**，C++ 按固定周期重发最近一帧云台指令，没有新图像也照发，
与相机帧率解耦；`0` = 跟随图像帧（旧行为）。仅对 29B 云台帧生效（`merged` 38B 模式不受影响）。

---

## 4. 实时查看器 `viewer.html`（不依赖 Foxglove）

```bash
# 启动 start.sh 后（端口看 _run/14_serial/ws_port，默认 8765）：
# 浏览器打开：
file:///home/feihu/sp_vision_25/New_Start/14_sentry_serial_foxglove/viewer.html?ws=ws://127.0.0.1:8765
```

内容：顶部状态灯（WS / MODE / CAM / SER / LOCK / fps / 消息速率）、
视觉 3D（左键拖拽旋转 / 滚轮缩放 / `R` 复位）、PnP 装甲板中心距离看板
（相机→中心大数字、云台→中心、EKF 距离、解算数量、卷尺实测对比 Δ、30s 曲线）、
标注图 / 相机原图、`/sentry/raw` JSON。

---

## 5. 验证（不需要雷达/相机）

```bash
cd /home/feihu/sp_vision_25/New_Start/14_sentry_serial_foxglove
/usr/bin/python3 foxglove_sentry.py --selftest      # 3D 打包 + JPEG 重组 + 通道注册
/usr/bin/python3 make_layout.py --check             # 布局 14 面板校验
/usr/bin/python3 ws_grab.py --schema-only --port 8765 --timeout 4   # 通道 schema 检查（需先起服务）
./start.sh --check                                  # 启动自检
./start.sh --no-camera --no-serial --no-foxglove    # 无硬件跑链路（日志应有 29B 帧模式、无雷达）
```

---

## 6. 文件说明

| 文件 | 作用 |
|---|---|
| `start.sh` | 一键启动（无雷达版；固定 `--nav-port=0` 走 43/29 协议；`_run/14_serial`） |
| `start_hik.sh` | 海康专用启动（MVS 库检查 + `camera_probe` 取帧预检 + 曝光/增益写 control.json） |
| `foxglove_sentry.py` | 功能7 桥接裁剪版（去掉 lidar_bridge / `/lidar/*` `/map/*` `/nav/*`；保留视觉/PnP/3D/调参） |
| `scene3d.py` | 3D 场景构建（原样复制功能7，含 PnP 黄十字） |
| `make_layout.py` / `layout.json` | 无雷达布局生成器 / 生成的 14 面板布局 |
| `viewer.html` | 功能7 查看器裁剪版（去掉雷达 3D / 地图 / 导航目标区） |
| `gen_config.py` | 生成运行配置（补 `com_port`、`device: CPU`） |
| `ws_probe.py` / `ws_grab.py` | 通道探针 / WS 抓帧与 schema 检查 |
| `elec_protocol.py` | 43B/29B（及 13B/38B）协议参考实现 + 监听工具 |

未复制：`lidar_bridge.py`、`livox_mid360.py`、`slam2d.py`、`nav_scene.py`、`go.py`、
`lidar_selftest.py`（均属雷达/建图/导航，功能14 不用）。
