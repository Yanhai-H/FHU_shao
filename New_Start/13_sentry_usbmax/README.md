# 功能13：哨兵 + 雷达 + 海康 MV-CS060-10UC-PRO USB 满速传输

**功能7 的完整复制 + 相机 USB 传输最大化 + UI 调参面板**（07 目录原封不动）。

本机实测（2026-12-16，真实相机 `MV-CS060-10UC-PRO`，SN `DA0952993`）：

| 项目 | 实测值 |
|---|---|
| USB 协商链路 | **5000 Mbps**（USB 3.2 Gen1 / 3.0，bcdUSB 3.20）；根口 usb4 为 10000 Mbps |
| 像素格式 | `BayerRG8`（1 字节/像素） |
| 分辨率 / 每帧 | 3072×2048 / 6.00 MB（6291456 B） |
| 相机生效帧率 | **59.6 fps**（`AcquisitionFrameRateEnable=false` 自动最大） |
| 实测采集帧率 / 带宽 | **59.6 fps / 375 MB/s**（5 Gbps 链路实用上限约 400 MB/s） |
| 吞吐限制节点 | 该型号**没有** `DeviceLinkThroughputLimit`（返回 `0x80000106`）→ 自动跑满 USB 带宽，无需也不支持限速 |

> 结论：相机端已经跑满 —— 3072×2048 Bayer8 满分辨率 60 fps ≈ 375 MB/s。
> 只要 `start.sh` 第 1 节显示 **5000 / 10000 / 20000 Mbps**（不是 480），就是最大速率；
> 如果显示 480 Mbps，说明线 / 口 / USB-C 转接板是 USB2.0，换 3.0/3.2 的即可。

---

## 1. 一键启动

```bash
cd /home/feihu/sp_vision_25
bash New_Start/13_sentry_usbmax/start.sh            # 视觉 + 雷达 + Foxglove + 相机满速
bash New_Start/13_sentry_usbmax/start.sh --check    # 只自检（打印 USB 协商速率）
bash New_Start/13_sentry_usbmax/start.sh --no-lidar # 只跑视觉（等价功能6/7 无雷达）
```

启动时第 1 节会直接打印：

```
[OK] 海康相机在总线上: 4-1
[--] 型号: MV-CS060-10UC-PRO
[OK] USB 协商速率: 5000 Mbps（USB 3.2 Gen1 / 3.0 5Gbps，bcdUSB 3.20）
[--] USB 链路: 4-1(5000Mbps) <- usb4(10000Mbps)
```

并在哨兵日志里打印相机实际链路/吞吐/帧率：

```
[相机] USB=USB 3.2 Gen1 / USB 3.0 (5 Gbps) · bcdUSB 3.20 | 协商=5000Mbps | ...
[相机] 相机理论上限 59.6 fps × 6.00 MB/帧 = 375 MB/s
```

### 功能13 新增参数

| 参数 | 说明 |
|---|---|
| `--usb-throughput MBPS` | 吞吐上限 MB/s；**0 = 关闭限制跑满带宽（默认）**；>0 指定上限 |
| `--usb-fps FPS` | 帧率上限 fps；**0 = 相机自动最大帧率（默认）**；>0 指定（如 30 降带宽） |
| `--usb-pixel-format FMT` | 像素格式，默认 `BayerRG8`（1 字节/像素最省带宽；BGR8 是 3 倍带宽） |
| `--usb-roi WxH` | ROI 居中裁切分辨率（默认 `0x0` = 全幅 3072×2048）。**缩小视场换帧率**：1920×1080≈113fps、1280×720≈165fps、全幅≈59.6fps（曝光 800us）。写进 yaml 的 `usb_roi_width / usb_roi_height`；该型号无 binning/decimation，只能 ROI 裁切 |
| `--no-usb-max` | 不写 `usb_*` 参数（相机沿用当前设置，等价功能7 行为） |

其余参数与功能7 完全一致：`-c`、`--no-lidar`、`--lidar-ip`、`--lidar-host`、`--clearance`、
`--goal-port`、`--no-nav-send`、`--nav-max-vx`、`--no-camera`、`--no-serial`、`--no-foxglove`、
`--ws-port`、`--check`。

运行文件放在 `_run/13_usbmax/`（与功能7 的 `_run/` 隔离，不互相覆盖）：
`sentry.run.yaml`、`control.json`、`ws_port`、`viz.log`、`layout.log`。

---

## 2. 实时调参 UI（都是热生效）

### 2.0 全参数调参页面 `tune.html`（推荐）

启动 `start.sh` 后终端会打印：

```
file:///home/feihu/sp_vision_25/New_Start/13_sentry_usbmax/tune.html?ws=ws://127.0.0.1:8765
```

（端口以终端实际打印为准，8765 被占用会自动顺延。）

- 覆盖 `control.json` 全部 **33 项**：算法（`yolo_conf / ekf_accel_var / ekf_angular_var /
  ekf_meas_scale / min_detect_count / max_temp_lost / delay_time / yaw_offset_deg /
  pitch_offset_deg / shoot_gate_deg`）、运行（`mode_override / fire_enable /
  bullet_speed_sim / sim_yaw_deg / sim_pitch_deg / sim_sweep / img_fps / jpeg_quality /
  img_max_side / publish_images`）、导航与帧（`nav_enable / nav_max_vx / nav_max_wz /
  nav_timeout_ms / nav_rate_hz / frame_mode / ros2_enable`）、相机（`camera.exposure_ms /
  gain / throughput_mbs / max_fps / roi_w / roi_h`）。
- 每项都标出**原键名**（`ekf_accel_var`、`camera.exposure_ms` 等），hint 里给**推荐值**；
  页面顶部卡片显示**当前使用的配置**：运行 yaml（`_run/13_usbmax/sentry.run.yaml`）、
  源 yaml（`configs/sentry.yaml`，含生成时间）、`control.json` 路径（来自 `/tuning/state` 的
  `config` 字段）。
- **不显示 -1 哨兵**：界面/输入框/下方 JSON 显示的都是**当前生效值**，并在字段下注明来源：
  `调参覆盖`（control.json 已写）/ `yaml 默认`（取 yaml 键，如 `min_confidence`、`exposure_ms`、
  `gain`）/ `相机当前`（`/sentry/raw` 的 `cam_exposure_ms`、`cam_gain`、`cam_fps_set` 等实时回显）/
  `代码默认` / `跟随电控`（mode_override）。
  偏角字段会直接算总偏角（yaml `yaw_offset` + 本值）；`delay_time` 会提示 yaml 高速/低速两个默认值；
  `frame_mode` 会显示当前实际下发帧格式。
- **数值不夹紧**：输入框可填任意有限数值（int 项取整），滑块只做可视化参考；
  服务端 `tune_schema.sanitize(clamp=False)` 只校验类型（bool 必须 true/false、enum 必须合法、
  数值必须有限），防止 C++ `j.value()` 类型不符抛 `type_error` 崩进程。
- **可以改曝光**：`camera.exposure_ms` / `camera.gain` 显示相机当前实测值，改动即下发 SDK
  （海康 `ExposureTime` / `Gain`；改后 `/sentry/raw` 的 `cam_exposure_ms` / `cam_gain` 会回显新值）。
- **导出 YAML**：工具栏「导出 YAML」下载 `tune13_YYYYMMDD_HHMMSS.yaml`，内容：
  - `control:` 33 项当前生效值（行尾注释写原键名与来源；`mode_override` 跟随电控时省略不写 -1）；
  - `yaml:` 当前运行配置里的相关原始键（`min_confidence`、`yaw_offset`、`exposure_ms` 等只读参考）；
  - 文件头写运行 yaml / 源 yaml / 生成时间 / `control.json` 路径。
- 顶部实时状态来自 `/sentry/raw`（模式/锁定/瞄准/云台/串口/相机/导航/ROS2），
  13 额外显示 USB 链路（协商速率/代数/链路 Mbps/吞吐上限）、相机帧率与**曝光/增益/像素格式**。
- 预设：EKF 更稳/更灵敏、偏角归零、开关火、**相机满速 / 限 30fps / ROI 1920×1080 / ROI 全幅 / 曝光 0.8ms**。
- 注意：`shoot_gate_deg` 当前 C++ 无消费点（hint 会显示 yaml 实际 `first/second_tolerance`）；
  `frame_mode` 仅启动时决定帧格式；`camera.exposure_ms / gain` 设过 `>0` 后无法通过 JSON 回到「不改」。

页面发的是 Foxglove WS 协议的 publish：

```json
{"op":"publish","topic":"/tuning","data":{"ekf_accel_var":200,"camera":{"max_fps":30}}}
```

`tune13_bridge.py`（`start.sh` 用 `VIZ=` 启动它）在 13 原 `foxglove_sentry.py` 上补了
4 处：写前重读磁盘（防覆盖外部修改）、`tune_schema` 校验（不夹紧）、`/tuning/state` 4Hz 广播
（含 `control` + `config` + `yaml` 键值）、运行 yaml 变更自动重读；
13 原有的 `/camera/tune`、`/nav/goal`、`/tuning` 都保留。

### 2.1 相机传输 `viewer.html` 面板（拖滑块即调）

```bash
# 启动 start.sh 后（终端会打印实际端口），浏览器打开：
file:///home/feihu/sp_vision_25/New_Start/13_sentry_usbmax/viewer.html?ws=ws://127.0.0.1:8765
# 或起个静态服务：
cd /home/feihu/sp_vision_25/New_Start/13_sentry_usbmax && /usr/bin/python3 -m http.server 8000
# http://127.0.0.1:8000/viewer.html?ws=ws://127.0.0.1:8765
```

页面左侧「**相机传输 / USB 链路**」卡片：

- 实时显示：USB 代际与协商速率、DeviceLinkSpeed、吞吐上限（当前/最大）、
  帧率（生效上限 / 设定 / 实测）、每帧大小与分辨率、实测采集带宽 MB/s、像素格式；
- 滑块 1「**吞吐上限 MB/s**」：0 = 最大（关闭 `DeviceLinkThroughputLimit`）。
  该相机无此节点时会自动禁用并显示"该相机不支持（自动跑满 USB 带宽）"；
- 滑块 2「**帧率上限 fps**」：0 = 相机自动最大帧率；拖到 30 即把帧率/带宽限到 30 fps；
- 按钮「**最大性能（不限速）**」→ 发 `throughput_mbs=0, max_fps=0`；
  「**应用滑块**」→ 发当前滑块值；「**刷新状态**」→ 按最新 `/cam/stats` 重绘。
- 分辨率 ROI 一行：预设「**全幅 3072×2048**」「**1080p 1920×1080**」「**720p 1280×720**」，
  以及「自定义 ROI」W×H 输入 + 「应用 ROI」→ 发 `{"camera":{"roi_w":1920,"roi_h":1080}}`
  （`0/0` = 全幅）。ROI 是**居中裁切**（不是像素合并）：视场会按比例缩小，帧率随行数/每帧字节数
  减少而提高；`sentry_noros` 收到后采集线程停流 → 改 Width/Height/Offset → 重开流（约 0.3s 黑帧）。
  实测（曝光 800us，USB 3.2 Gen1）：3072×2048 59.6fps / 1920×1080 113fps / 1280×720 165fps；
  曝光 15ms 时帧率上限 ≈ 1/曝光 ≈ 66fps（要跑满需把曝光降到 ≤8ms）。

原理：页面用 Foxglove WS 协议客户端 publish

```json
{"op":"publish","topic":"/camera/tune","data":{"camera":{"throughput_mbs":0,"max_fps":0}}}
```

→ `foxglove_sentry.py` 写入 `_run/13_usbmax/control.json` →
`sentry_noros` 200ms 内热加载 → 采集线程 `MV_CC_Set*` 下发到相机 → 下一帧 `/cam/stats` 回显。

### 2.2 Foxglove 面板

- `Youhua.json` 在功能7 的 21 个面板基础上新增 2 个（共 23 个）：
  - **`Plot!cam`**：实测采集 fps / 相机生效上限 fps / 设定 fps / 实测带宽 MB/s
  - **`RawMessages!cam`**：`/cam/stats` 全量 JSON
- 也可在 Foxglove 的 **Publish** 面板直接发 `/camera/tune`，
  payload 同上 `{"camera":{"throughput_mbs":0,"max_fps":0}}`。
- 布局由 `make_layout.py` 生成并校验（`make_layout.py -o Youhua.json --check`，23 面板全过）。

### 2.3 命令行 / control.json

```bash
# 限制到 30 fps（带宽降到 ~188 MB/s）
echo '{"camera":{"max_fps":30}}' > _run/13_usbmax/control.json
# 恢复最大
echo '{"camera":{"max_fps":0,"throughput_mbs":0}}' > _run/13_usbmax/control.json
```

---

## 3. 满速原理 / 已做的优化

1. **像素格式 BayerRG8**（1 字节/像素）：3072×2048 每帧 6 MB；
   若用 BGR8（3 字节/像素）同链路只能 ~20 fps。开流前 `MV_CC_SetEnumValueByString("PixelFormat","BayerRG8")`。
2. **帧率自动最大**：`AcquisitionFrameRateEnable=false`（不设上限，由曝光/带宽决定）；
   需要限速时 `true` + `AcquisitionFrameRate=N`。
3. **吞吐上限解除**：`DeviceLinkThroughputLimitMode=Off`（或把 `DeviceLinkThroughputLimit` 设到 `nMax`）；
   节点单位自动识别（`nMax>=1e5` 视为 B/s，否则 Mbps），统一换算成 MB/s 给 UI。
   本机 MV-CS060-10UC-PRO 没有该节点（`0x80000106`），自动跳过并说明"自动跑满带宽"。
4. **USB 链路检测**：读 `/sys/bus/usb/devices/<dev>/speed`、`version`、`product` 与父 hub 链，
   协商到 480 Mbps（USB2.0）直接告警并提示换口/线/USB-C 转接板（2.0 转接板会锁 480）。
5. **实测帧率/带宽**：采集线程每秒统计真实出帧率，`带宽 = fps × PayloadSize`，
   写进每帧 JSON：`cam_usb_mbps / cam_usb_gen / cam_link_mbps / cam_tp_limit / cam_tp_max /
   cam_fps_result / cam_capture_fps / cam_bandwidth_mbs / cam_payload_mb / cam_pixfmt ...`
6. **不破坏功能7**：新参数全为可选键（`usb_throughput_limit_mbs / usb_max_fps / usb_pixel_format /
   usb_roi_width / usb_roi_height`），
   不写时 `io::HikRobot` 行为与改动前一致；`sentry_noros` 共用同一二进制。
7. **ROI 热调**：`control.json` 的 `camera.roi_w / camera.roi_h`（`-1`=不改、`0`=全幅、`>0`=指定宽高，
   居中裁切）→ `HikRobot::set_roi()` → 采集线程停流→改节点→重开流；全幅取 `SensorWidth/SensorHeight`
   当前值（`Width.nMax` 会随 Offset 动态变小，踩过坑），设置前先把尺寸缩到节点最小让 Offset 归零，
   否则大 Offset 下改大 Width 会被相机静默 clamp（3072→2176）。

### 硬件注意（USB-C 转接板）

- 相机是 USB3.0（5 Gbps）设备，接 **USB3.0/3.2 口或 USB3.2 转接板**；
  用 USB2.0 转接板/线会协商到 480 Mbps（≈40 MB/s），3072×2048 会严重丢帧。
- `start.sh` 第 1 节打印的 `USB 链路: 4-1(5000Mbps) <- usb4(10000Mbps)` 能看出瓶颈：
  相机 5000、根口 10000 说明链路已到相机上限；若相机显示 480 就是转接板/线的问题。
- 尽量直连主板 USB3 口，避免经过 USB2.0 Hub；线材用带 USB3 标识的短线。

---

## 4. 文件说明

| 文件 | 作用 |
|---|---|
| `start.sh` | 一键启动（13 目录 / `_run/13_usbmax`，USB 链路检测 + 生成配置/布局 + 启桥接 + 跑哨兵）；给 `sentry_noros` 传 `--control=_run/13_usbmax/control.json`（与桥接写的是同一份） |
| `tune.html` | **全参数实时调参页面**（33 项，增量 publish `/tuning`，实时状态 + `/tuning/state` 回显 + 预设） |
| `tune13_bridge.py` | 调参服务薄封装：复用 `foxglove_sentry.py`，补「写前重读磁盘 + `tune_schema` 校验/clamp + `/tuning/state` 4Hz 广播」 |
| `gen_config.py` | 生成运行配置，默认写入 `usb_throughput_limit_mbs=0 / usb_max_fps=0 / usb_pixel_format=BayerRG8 / usb_roi_width=0 / usb_roi_height=0` |
| `foxglove_sentry.py` | 功能7 桥接副本 + `/cam/stats`、`/cam/*` 标量通道、`/camera/tune` 调参 publish |
| `viewer.html` | 功能7 查看器副本 + 「相机传输 / USB 链路」调参面板 |
| `make_layout.py` | 生成 `Youhua.json`（23 面板，新增 `Plot!cam`、`RawMessages!cam`） |
| `Youhua.json` / `layout.json` | Foxglove 布局（Layouts → Import from file） |
| `scene3d.py` `lidar_bridge.py` `livox_mid360.py` `slam2d.py` `nav_scene.py` `elec_protocol.py` `go.py` `ws_probe.py` `ws_grab.py` `debug_console.html` `lidar_selftest.py` `通信协议.md` | 功能7 原样复制（雷达/建图/导航/PnP/电控协议） |
| `_bak_src/` | 本次改动的 C++ 源文件备份（`io/camera.*`、`io/hikrobot/*`、`src/sentry_noros.cpp`） |

共享 C++ 改动（同时惠及功能7，向后兼容）：
`io/camera.hpp/.cpp`（`CameraStats` + 可选 yaml 键 + 转发方法）、
`io/hikrobot/hikrobot.hpp/.cpp`（USB sysfs 检测、吞吐/帧率热调、实测 fps/带宽、日志）、
`src/sentry_noros.cpp`（`camera.throughput_mbs/max_fps` 热加载、`cam_*` JSON 字段，含 `cam_exposure_ms` / `cam_gain` 曝光增益回显）。
