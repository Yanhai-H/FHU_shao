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

## 2. 相机传输调参 UI（两种方式，都是热生效）

### 2.1 `viewer.html` 面板（推荐，拖滑块即调）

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
| `start.sh` | 一键启动（13 目录 / `_run/13_usbmax`，USB 链路检测 + 生成配置/布局 + 启桥接 + 跑哨兵） |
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
`src/sentry_noros.cpp`（`camera.throughput_mbs/max_fps` 热加载、`cam_*` JSON 字段）。
