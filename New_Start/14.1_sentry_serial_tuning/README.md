# 功能14.1：功能14（纯视觉 47B(含时间戳)/29B 串口）+ 功能13.1 全参数调参

`功能14` 的**纯视觉、无雷达、无导航**通信（上行 **47B(含 timestamp_us) `'S','P'`** / 下行 **29B `'S','P'`**，
`--nav-port=0` 永不发 13B `'S','N'` / 38B `'S','X'` 帧），叠加上 `功能13.1` 的整套调参能力：

- `control.json` 热调（算法 / 运行 / 相机 / **串口下行节拍 `tx_rate_hz`**）
- `sentry.yaml` 除标定外**全部参数热覆盖**（`control.json` 的 `yaml` 段，删掉即恢复原值）
- **启动项覆盖**（`startup_overrides.yaml`）：`yolo_name/device/camera_name/com_port/usb_*/...` 下次启动生效
- **卡尔曼预测计算**（tune.html 里输入距离/速度/转速/弹速/延时 → 推荐 `(v1, v2, R×)` 与 `delay_time`）
- **相机 USB 满速**（`gen_config.py` 默认写 `usb_throughput_limit_mbs=0 / usb_max_fps=0 / usb_pixel_format=BayerRG8 / usb_roi=0x0`）
- **PlotJuggler 4 适配**（`--plotjuggler`：独立精简 WS 端 `/sentry/raw` 10Hz，自动建 6 个曲线页签；自动修流缓冲）

运行目录 **`_run/14.1_serial/`**（与功能14 `_run/14_serial/`、功能13.1 `_run/13.1_usbmax/` 隔离）。
⚠ 9870/9874/9875 是 C++ 写死的 UDP 端口，因此**同一时刻只能跑一个哨兵进程**（14 / 14.1 / 13.1 不要同时启动）。

| | 功能14 | 功能13.1 | **功能14.1** |
|---|---|---|---|
| 雷达 / 建图 / 导航 | 无 | 有（Livox） | **无** |
| 串口帧 | 47B（含 timestamp_us）上行 / 29B 下行 | 47B + 29B + 13B / 38B | **47B（含 timestamp_us）上行 / 29B 下行**（固定 `--nav-port=0`） |
| control.json 热调 | 基础（含 `tx_rate_hz`） | 全量 33 项 + 导航 | **21 项 control + 6 项相机（含 `tx_rate_hz`）**，无导航字段 |
| sentry.yaml 热覆盖 | 无 | 26 键（含 roi 4 项=30 项） | **同 13.1** |
| 启动项 / 卡尔曼预测 / PlotJuggler | 无 | 有 | **有** |
| 布局 | 14 面板（无雷达） | 含雷达/地图 | **17 面板（无雷达，含 Plot!cam / Plot!imu / RawMessages!cam）** |
| 运行目录 | `_run/14_serial/` | `_run/13.1_usbmax/` | **`_run/14.1_serial/`** |

---

## 1. 一键启动

```bash
cd /home/feihu/sp_vision_25
bash New_Start/14.1_sentry_serial_tuning/start.sh              # 自检 → 配置 → 可视化 → 跑哨兵
bash New_Start/14.1_sentry_serial_tuning/start.sh --check      # 只自检（不启动）
bash New_Start/14.1_sentry_serial_tuning/start.sh --no-foxglove   # 只跑哨兵
bash New_Start/14.1_sentry_serial_tuning/start.sh --no-camera --no-serial   # 无硬件验链路
bash New_Start/14.1_sentry_serial_tuning/start_hik.sh          # 海康专用（MVS/取帧预检 + 曝光/增益）
```

常用参数（完整 `--help`）：
`-c <配置>`、`--device <CPU|GPU>`、`--com-port <路径>`、`--keep-device`、
`--usb-throughput <MB/s>`（0=最大）、`--usb-fps <fps>`（0=最大）、`--usb-pixel-format <名>`、
`--usb-roi <WxH>`（0x0=全幅）、`--no-usb-max`（不写 usb_* 项）、
`--no-foxglove`、`--foxglove`、`--no-camera`、`--no-serial`、`--check`、`--ws-port <端口>`、
`--plotjuggler|--pj`、`--no-plotjuggler|--no-pj`、`--pj-ws-port <端口>`。
未知参数原样透传给 `build/sentry_noros`。

启动后控制台会打印：
- `_run/14.1_serial/control.json`（默认 `{"tx_rate_hz": 60}`）
- `tune.html` 地址（默认 `ws://127.0.0.1:8765`，被占自动顺延；实际见 `_run/14.1_serial/ws_port`）
- `layout.json`、PlotJuggler 专用端口（默认 8767，见 `_run/14.1_serial/pj_ws_port`）

---

## 2. 通信（与功能14 完全一致：47B（含 timestamp_us）上行 / 29B 下行）

```
相机 → sentry_noros（C++）
        ├─ UDP 9870 JSON  → tune141_bridge.py → Foxglove WS 8765
        ├─ UDP 9874 原图 JPEG 分片
        ├─ UDP 9875 标注图 JPEG 分片
        └─ 串口 /dev/gimbal：收 47B（含 timestamp_us） 'S','P'，发 29B 'S','P'（--nav-port=0）
```

- **上行 47B（含 timestamp_us）**：`GimbalToVision`，`head[2]='S','P'` + mode + q[4] + yaw/yaw_vel/pitch/pitch_vel + bullet_speed + bullet_count(u16) + timestamp_us(u32，MCU DWT 微秒时间戳，71.6min 回绕) + crc16（CRC-16/MCRF4XX）。下位机固件节拍 ~10Hz。
- **下行 29B**：`VisionToGimbal`，`head[2]='S','P'` + mode + yaw/yaw_vel/yaw_acc + pitch/pitch_vel/pitch_acc + crc16。**发送节拍由 `control.json` 的 `tx_rate_hz` 控制**：
  - `60`（14.1 默认）：固定 60Hz 独立节拍，没有新图像也重发最近一帧指令，**与相机帧率无关**；
  - `0`：旧行为，跟随图像帧逐帧发（被相机 fps 钳在 ~59Hz）；
  - 其它 `1–500`：按指定 Hz 重发；串口 0.3s 内没收到合法 47B（serial_live=false）时不发。
- **不发** 13B `'S','N'` 导航帧，**不走** 38B `'S','X'` 合并帧；C++ 收到 `--nav-port=0` 只走 29B 云台帧分支。
- 字段编解码参考 `elec_protocol.py`（`--selftest` 离线自检，`--monitor /dev/gimbal` 只读监听）；
  `debug_console.html` 提供字节级串口/WS 调试（含 47B/29B 模板）。
- 波特率：`io::Gimbal` 不显式设波特率，用 serial 库默认 115200（/dev/gimbal 通常为 STM32 CDC `0483:5740`）。实际以 `stty -F /dev/gimbal -a` 为准。

---

## 3. 调参入口

### 3.1 `tune.html`（主入口）

```
file:///home/feihu/sp_vision_25/New_Start/14.1_sentry_serial_tuning/tune.html?ws=ws://127.0.0.1:<端口>
```

- **算法（10 项）**：`yolo_conf`、`ekf_accel_var`、`ekf_angular_var`、`ekf_meas_scale`、
  `min_detect_count`、`max_temp_lost`、`delay_time`、`yaw_offset_deg`、`pitch_offset_deg`、
  `shoot_gate_deg`（⚠ 当前 C++ 无消费点）
- **运行（11 项）**：`mode_override`、`fire_enable`、`bullet_speed_sim`、`sim_yaw_deg`、`sim_pitch_deg`、
  `sim_sweep`、`img_fps`、`jpeg_quality`、`img_max_side`、`publish_images`、**`tx_rate_hz`**
- **相机（6 项）**：`camera.exposure_ms`、`camera.gain`、`camera.throughput_mbs`、`camera.max_fps`、
  `camera.roi_w`、`camera.roi_h`
- **sentry.yaml 热覆盖（26 键 + roi 4 子键）**：`enemy_color`、`threshold`、`use_traditional`、`use_roi`、
  `roi.{x,y,width,height}`、`max_angle_error`、`min/max_lightbar_ratio`、`min_lightbar_length`、
  `min/max_armor_ratio`、`max_side_ratio`、`max_rectangular_error`、`outpost_max_temp_lost_count`、
  `yaw_offset`、`pitch_offset`、`comming_angle`、`leaving_angle`、`left/right_yaw_offset`、
  `decision_speed`、`high/low_speed_delay_time`、`first/second_tolerance`、`judge_distance`、`auto_fire`
- **启动项（22 项）**：写 `_run/14.1_serial/startup_overrides.yaml`，**下次 start.sh 生效**
  （`gen_config.py --overrides`）；删掉该文件即恢复 `sentry.yaml` 原值。
- **卡尔曼预测计算**：输入距离/速度/转速/弹速/延时/噪声/机动，按同款 Piecewise White Noise 模型
  遍历 `(v1, v2, R×)` 给推荐值，可一键应用到 EKF。
- **导出 YAML**：control 生效值 + `yaml_overrides` + `yaml` 当前生效值 + `startup_overrides`。
- **状态回显**：`/tuning/state` 4Hz 广播 `control` + `yaml` 原值 + `config`（运行/源/生成时间）+ `startup`。
- **可选图像预览**：tune.html 顶部「实时图像预览」默认关闭；可分别打开**原始图像**（订阅 `/camera/raw`）与**二值化图像**（订阅 `/camera/binary`，桥接按当前生效 `threshold` 用 BGR2GRAY + THRESHOLD_BINARY 现算，需 cv2/numpy），并显示**原始图像帧率**、**二值化帧率**与 **YOLO 反馈帧率**（`/sentry/raw` 实测）。

### 3.2 直接写 `control.json`（与 tune.html 等价，200ms 热加载）

`_run/14.1_serial/control.json`，示例：

```json
{"tx_rate_hz": 60, "yolo_conf": 0.6, "max_temp_lost": 15, "fire_enable": false,
 "camera": {"exposure_ms": 1.2, "gain": 18.0, "max_fps": 30},
 "yaml": {"threshold": 170, "use_roi": true, "roi": {"x": 420, "y": 50, "width": 600, "height": 600}}}
```

注意：**bool 字段必须写 true/false**（写 0/1 会让 C++ 的 `j.value()` 抛 `type_error` 崩进程；
通过 tune141_bridge 的 publish 会先经 `tune_schema.sanitize()` 拦截类型错误）。数值字段不夹紧。

### 3.3 Foxglove Publish 面板

发 `/tuning`（或 `/cmd`），data 同 `control.json` 字段；发 `/startup` 写启动项覆盖；发 `/camera/tune` 写相机。
`tune141_bridge.py` 每次写入前先从磁盘重读，不会覆盖手工改过的字段；写入经 `tune_schema` 校验。

---

## 4. 相机满速（沿用 13 系列）

- `gen_config.py` 默认写入：`usb_throughput_limit_mbs: 0.0`（关闭限制）、`usb_max_fps: 0.0`（最大帧率）、
  `usb_pixel_format: BayerRG8`、`usb_roi_width/height: 0`（全幅 3072×2048）。`--no-usb-max` 可整段不写。
- 实测（`MV-CS060-10UC-PRO`）：USB 5000 Mbps / 3072×2048 BayerRG8 6MB/帧 / 59.6fps ≈ **375 MB/s**；
  该型号无 `DeviceLinkThroughputLimit` 节点（0x80000106），自动跑满。
- 帧率上限 / ROI 可在 `tune.html`「相机」卡片热调（`camera.max_fps`、`camera.roi_w/h`），
  或 `camera/throughput_mbs`（本型号不支持时 UI 会提示）。
- 曝光/增益：`--exposure`/`--gain` 写 `control.json` 热生效；`tune.html` 或 `start_hik.sh` 均可。

---

## 5. PlotJuggler 4

```bash
bash New_Start/14.1_sentry_serial_tuning/start.sh --plotjuggler   # 启动并自动连接（交互终端不加参数会问 [y/N]）
/usr/bin/python3 New_Start/14.1_sentry_serial_tuning/pj_connect.py --status
/usr/bin/python3 New_Start/14.1_sentry_serial_tuning/pj_connect.py --stop
# 实时流下要放大查看历史：冻结/恢复（等价于点左侧 Stream 页的暂停流按钮）
/usr/bin/python3 New_Start/14.1_sentry_serial_tuning/pj_connect.py --freeze
/usr/bin/python3 New_Start/14.1_sentry_serial_tuning/pj_connect.py --resume
```

`tune141_bridge.py --pj-ws-port` 另开精简 WS 端（默认 8767，只 advertise `/sentry/raw`，10Hz 数值字段；含 47B 时间戳派生字段），
避免 PlotJuggler 的 Foxglove Bridge 插件在无数据通道上卡订阅。自动建 6 个曲线页签：
**航向角预测与跟随（yaw/pitch）/ 检测位置与预测位置 / 卡尔曼与距离 / 通信与下行（打弹延迟、tx_seq 等）/ IMU 时间戳与对齐 / 相机与 USB**。
`start.sh --pj-ws-port N` 可改端口；被占自动顺延并写 `_run/14.1_serial/pj_ws_port`。

- **航向角预测与跟随**：`pred_yaw_deg / cmd_yaw_deg / gimbal_yaw_deg / err_yaw_deg / pred_pitch_deg / cmd_pitch_deg / gimbal_pitch_deg / err_pitch_deg / aim_valid / tg_yaw / tg_w`
- **检测位置与预测位置**：`pnp_world_x/y/z / pnp_gimbal_x/y/z`（PnP 检测位置）、`tg_x/y/z`（EKF 目标中心）、`aim_x/y/z`（预测瞄准点）、`pnp_count / target_lock`
- **卡尔曼 / 距离**：`target_num / target_lock / armor_count / tg_x/y/z / tg_vx/vy/vz / tg_yaw / tg_w / tg_r / tg_dist / pnp_dist / pnp_gimbal_dist`
- **通信与打弹延迟**：`rx_hz / fps / loop_ms / yolo_ms / tx_age_ms / delay_s / pred_dt_s / fly_s / tx_seq / tx_sent / tx_mode / bullet_speed / bullet_count / cmd_fire / aim_valid`
  （`delay_s` = 实际使用的发弹延迟；`pred_dt_s` = 处理耗时+延迟的总预测提前量；`fly_s` = 弹丸飞行时间）
- **IMU 时间戳与对齐**：`imu_ts_gap_ms / imu_age_ms / rx_hz / q_img_sync / imu_ts_valid / tx_age_ms / loop_ms / fps`（`imu_ts_gap_ms` = 相邻 47B 帧 MCU 时间戳差；`q_img_sync` = `query_q(img_t)` 命中 1/回退 0；原始 `imu_ts_us` 见 `/sentry/raw` 与调参页 `stImu`）
- **实时流下放大查看历史（会跳回全范围）**：PlotJuggler 4 的流每 50ms 都会发 `samplesIngested(live=true)`（即使没有新样本），`PlotWidget` 收到就对相关曲线 `resetZoom()` 回到全范围 —— 所以实时流下框选/滚轮放大 50ms 内就被重置；按空格暂停「回放」也没用（流仍在跑），流缓冲改 999s 只保留历史不能阻止复位。正确做法：**点左侧 Sources → Stream 页的暂停流按钮（Pause streaming，⏸，在 999 sec 左边）** 冻结数据后拖拽框选/滚轮/时间轴放大，查完再点一次恢复（暂停期间数据会合并回同一数据集，视图跟回最新）。命令行可用 `pj_connect.py --freeze` / `--resume` 自动点同一个按钮（MCP 截图模板匹配 + XTest；模板在 `New_Start/pj_templates/`，需 cv2/numpy 和 X11；定位失败时会提示手动点）。`pj_connect.py --freeze` 只控制 PlotJuggler，不影响 Foxglove 调参页和哨兵运行；`--stream-buffer` 仍默认写 999 秒（`--stream-buffer N`，`0`=不改），配置只在启动时读取（已开窗口用 `--restart`）。

---

## 6. 数据链与话题

| 话题 | 类型 | 内容 |
|---|---|---|
| `/camera/raw` `/camera/annotated` | CompressedImage | 原图 / 标注图（受 `img_fps` 限速） |
| `/camera/pose` | PoseInFrame | 相机位姿（世界系，3D 跟随） |
| `/scene` | SceneUpdate | 装甲板 / 目标 / 瞄准点 / 弹道 / PnP 黄十字 |
| `/sentry/*` | 标量 | mode / serial_ok / camera_ok / fps / rx_hz / imu_ts_* / imu_age_ms / q_img_sync / yolo_ms / dist / pnp_* / aim_* / cmd_* / tx_* / cam_* … |
| `/sentry/raw` | JSON | 全量字段（PlotJuggler / 调参页 / 查看器用） |
| `/sentry/pnp` | JSON | PnP 距离汇总 |
| `/tuning/state`、`/startup` | 调参专用 | 4Hz 磁盘状态 / 启动项覆盖写入 |

| `/cam/*`、`/cam/stats` | 标量 / JSON | 相机 USB 链路 / 吞吐 / 帧率 / 带宽（功能13 的相机面板数据；曝光/增益/吞吐/ROI 在 `tune.html` 热调） |

无 `/lidar/*`、`/map/*`、`/nav/*` 话题。Foxglove 布局 `layout.json` 17 面板
（`3D!vision`、`Image!ann/raw`、`Plot!sentry/perf/pnp/tx/imu/cam`、5×Indicator、`RawMessages!raw/pnp/cam`）。

---

## 7. 文件说明

| 文件 | 作用 |
|---|---|
| `start.sh` | 一键启动（14.1 主入口；`RUN=_run/14.1_serial`；tune141_bridge + 配置/布局/启动项 + PlotJuggler） |
| `start_hik.sh` | 海康专用启动（MVS 检查 + camera_probe 预检 + `--exposure`/`--gain` 写 control.json + 调参桥） |
| `tune141_bridge.py` | 调参可视化服务：复用 `foxglove_sentry.py`，补磁盘重读 / `tune_schema` 校验 / `/tuning/state` 4Hz / `/startup` / PlotJuggler 精简 WS 端 |
| `tune_schema.py` | 字段单一真源：control 21 + camera 6 + yaml 26（+roi 4）+ startup 22 的类型/范围校验 |
| `tune.html` | 调参页面（27 control 项 + yaml 热覆盖 + 启动项 + 卡尔曼预测 + 导出 YAML） |
| `foxglove_sentry.py` | 功能14 的可视化桥（47B/29B，无雷达/导航；默认 `_run/14.1_serial/...`） |
| `gen_config.py` | 运行配置生成（默认写 usb 满速键 + `--overrides startup_overrides.yaml` 合并） |
| `make_layout.py` / `layout.json` | 17 面板无雷达布局生成器 / 生成结果（含 Plot!cam / Plot!imu / RawMessages!cam） |
| `scene3d.py` | 3D 场景构建（含 PnP 黄十字） |
| `viewer.html` | 单文件实时查看器（3D 视觉 + PnP 距离 + 图像 + JSON；相机传输/曝光/增益调参在 `tune.html`） |
| `pj_connect.py` | PlotJuggler 4 MCP 自动连接 + 6 页签 + 流缓冲 999s + `--freeze/--resume` 自动点暂停流按钮（放大查看历史）（`--launch/--status/--stop/--unload/--no-tabs/--stream-buffer/--restart`） |
| `elec_protocol.py` | 47B/29B（及 13B/38B）协议参考实现 + 监听工具 |
| `debug_console.html` | 字节级串口/WS 调试台（47B/29B 模板） |
| `ws_probe.py` / `ws_grab.py` | WS 通道探针 / 抓帧与 schema 校验 |

未复制（属雷达/建图/导航，功能14.1 不用）：`lidar_bridge.py`、`livox_mid360.py`、`slam2d.py`、`nav_scene.py`、`go.py`、`lidar_selftest.py`、`通信协议.md`。

---

## 8. 验证

```bash
cd /home/feihu/sp_vision_25
bash New_Start/14.1_sentry_serial_tuning/start.sh --check       # 自检（生成 _run/14.1_serial + layout.json）
/usr/bin/python3 New_Start/14.1_sentry_serial_tuning/tune141_bridge.py --selftest
/usr/bin/python3 New_Start/14.1_sentry_serial_tuning/foxglove_sentry.py --selftest
bash New_Start/14.1_sentry_serial_tuning/start.sh --no-camera --no-serial --no-foxglove   # 链路（虚拟云台）
```

已做过的验证（本机无相机/无 /dev/gimbal 时）：
- `py_compile` 全部 Python、`bash -n start.sh start_hik.sh`、tune.html 内联 JS `node --check`；
- `start.sh --check` 通过，生成 `_run/14.1_serial/sentry.run.yaml`（含 usb_* 满速键）与 17 面板 `layout.json`；
- 端到端（`--no-camera --no-serial --no-pj --ws-port 18866`）：WS 订阅 `/tuning/state` 收到
  `{"control":{"tx_rate_hz":60}, yaml 57 键, config path/source/generated}`；publish
  `/tuning {"tx_rate_hz":100,"yaml":{"threshold":170}}` 落盘 `control.json`，C++ 日志
  `[ctl] … 下行=100Hz … yaml覆盖=1项`；publish `/startup {"mode":1}` 写 `startup_overrides.yaml`；
  C++ 日志 `[nav] 帧模式=仅云台：只发 29 B 'S','P' 云台帧`、`frame=SP29+SN13`（无导航链路）。
- 真机相机/电控/雷达（无雷达：14.1 本就不含）与 GUI 实机交互未在本机验证。
