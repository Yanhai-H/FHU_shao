# 功能6：哨兵一键启动 + Foxglove 可视化

不用 ROS，直接用 `build/sentry_noros`（C++ 主程序）+ `foxglove_sentry.py`（WebSocket 桥）。
**自检只报告、不中断**：缺相机出黑图，缺串口走虚拟云台，端口被占自动顺延，任何一项失败都能继续跑。

```
New_Start/06_sentry_foxglove/
├── start.sh              一键启动（自检 → 生成配置 → 起可视化 → 跑哨兵）
├── start_hik.sh          海康相机专用启动（库路径/曝光/抓帧预检）
├── foxglove_sentry.py    Foxglove WebSocket 服务（自带协议层，零外部依赖）
├── scene3d.py            3D 场景构建（功能6 重写版，见下节）
├── ws_probe.py           通道探针：不打开界面也能确认"到底有没有数据"
├── ws_grab.py            WS 抓帧落盘 / `--check` 校验通道描述
├── gen_config.py         生成运行配置（补缺键、GPU→CPU）
├── cfg_diff.py           对比各配置的内参/外参，判断能不能直接切
├── make_layout.py        生成 layout.json（14 面板：2 图像 + 3D + 5 曲线 + 5 灯 + RawMessages）
└── layout.json           导入 Foxglove 用的布局
```

---

## 零、功能6 的 3D 重写了什么

功能6 = 功能5 的全套能力 + 一个推倒重来的 3D。核心变化：

| | 功能5 | 功能6 |
|---|---|---|
| 场景代码 | `foxglove_sentry.py` 里的 `SceneBuilder` | 独立 `scene3d.py`，可直接离线单测 |
| 机器人本体 | 无 | 底座 / 摇头 / 枪管线框 + 云台三轴 |
| 实心几何 | 地面用 10×10 深色 cube | 全改线框，地面改 1m 网格线（带红绿主轴） |
| 弹道 | 相机到瞄准点的直线 | 按重力算的低伸抛物线 + 直线参照，两条分开就是补偿量 |
| 目标 | 中心十字 | 十字 + 地面投影 + 阴影 + 轨迹拖尾（越旧越淡） |
| 实体残留 | 目标消失后残影留在场景里 | `deletions` 按上一帧 id 差集自动清理 |
| 3D 机位 | distance 11m | 6.5m / phi 55°，装得下 4m 视锥 |

`SceneUpdate` 是**增量**语义：不发某个实体不等于删掉它。功能5 每帧发全量实体、
`deletions` 恒空，所以目标一丢，装甲板和瞄准点就永远钉在原地；功能6 由 `Bridge`
比对上一帧的 id 集合来产出 `deletions`。

---

## 一、三条命令

```bash
cd /home/feihu/sp_vision_25

./New_Start/06_sentry_foxglove/start.sh              # 默认：开可视化 + 开 Foxglove 界面
./New_Start/06_sentry_foxglove/start.sh --no-foxglove  # 只跑哨兵，不开可视化和界面
./New_Start/06_sentry_foxglove/start.sh --check      # 只自检，不启动
```

其他开关：

| 开关 | 作用 |
|---|---|
| `--no-camera` | 强制黑图占位（没有相机时验证链路用） |
| `--no-serial` | 强制虚拟云台（不打开串口） |
| `-c, --config <名字>` | **换配置**，见下节 |
| `--device <CPU\|GPU>` | 覆盖 OpenVINO 设备（默认统一改成 CPU） |
| `--com-port <路径>` | 覆盖串口设备（默认沿用配置里的 `com_port`） |
| `--keep-device` | 保留配置里原本的 device，不做 GPU→CPU 降级 |
| `--force` 类行为 | 本脚本没有 `--force`：自检从不阻断，无需绕过 |

启动后屏幕上会依次打印：相机状态 → 串口状态 → 模型依赖 → 端口占用 → 配置摘要 → 可视化就绪 → 哨兵运行日志。**Ctrl+C 一次干净收尾**（可视化服务与 Foxglove 一起关掉，不留残进程）。








### 换配置（`-c`）

```bash
./New_Start/06_sentry_foxglove/start.sh -c demo        # = configs/demo.yaml
./New_Start/06_sentry_foxglove/start.sh -c standard3   # 扩展名可省
./New_Start/06_sentry_foxglove/start.sh -c /path/to/my.yaml
./New_Start/06_sentry_foxglove/start.sh -c standard3 --com-port /dev/ttyACM0 --device GPU


生成的运行配置按配置名区分（`_run/demo.run.yaml`、`_run/standard3.run.yaml`），不会互相覆盖，
`--check` 和正式启动用的是同一套解析规则，所以"自检通过"就等于"这条命令能跑"。

**能直接切的（5 套完整配置，实测都能启动）**：

| 配置 | 相机 | 内参 fx | 说明 |
|---|---|---|---|
| `sentry.yaml` | hikrobot | 2415 | 默认。原哨兵，CBoard 时代配置，缺 `com_port` 由 gen_config 补 |
| `standard3.yaml` | hikrobot | 1785 | 步兵 3 号 |
| `standard4.yaml` | hikrobot | 1852 | 步兵 4 号 |
| `demo.yaml` | hikrobot | 1818 | 演示车，本来就是 CPU |
| `sim_standard.yaml` | hikrobot | 2415 | 与 sentry 标定相同，仿真用 |
| `ascento.yaml` / `mvs.yaml` | hikrobot | 1775 / 1777 | 其它车型 |
| `uav.yaml` | **mindvision** | 2925 | 换驱动了，走 `gamma` 而不是 `gain` |

**不能切的**：`calibration.yaml`、`camera.yaml` 是标定片段（各缺 22/23 个键），
`rm_aim_sim.yaml` 是仿真配置（没有相机段），`example.yaml` 缺决策参数——
`--check` 会直接指出缺哪几个键。

> ⚠️ **切换配置最需要注意的是标定，而它不会报错。**
> `camera_matrix`（内参）和 `R_camera2gimbal / t_camera2gimbal`（安装外参）是跟着**物理安装位**走的。
> 拿 sentry 的标定跑 standard3 的相机，程序照常输出目标、照常瞄准，但世界坐标会系统性偏移，
> 表现为"怎么调 `yaw_offset`/`pitch_offset` 都调不平"。上表里 fx 差 26%、t 的 y 分量从 0.004 到 0.105，
> 这不是舍入误差，是两台不同的车。
>
> 另一项容易忽略的是 `enemy_color`：`sentry / demo / ascento / mvs / sim_standard` 是 **blue**，
> 而 `standard3 / standard4 / uav` 是 **red**。颜色配反了不会报错，只是检测结果一直是 0 个目标。

切之前先对一下差异，切之后自检也会把"标定指纹"打出来：

```bash
./New_Start/06_sentry_foxglove/cfg_diff.py                  # 全部配置 vs sentry.yaml
./New_Start/06_sentry_foxglove/cfg_diff.py -b standard3     # 换基准
./New_Start/06_sentry_foxglove/cfg_diff.py --check standard3 # 只看一套，缺键会列出来
```

输出里的警告只在"双方都是完整配置"时给出，例如：

```
! standard3:
    - 内参 fx 差 -26%（2415→1785），必须用该车自己的标定
    - 安装外参 t 不同 (0.131, 0.004, 0.094)→(0.132, 0.104, 0.025)
```

启动时的标定指纹长这样，一眼能看出当前跑的是哪套：

```
[--]   配置项: yolo=yolov5  camera=hikrobot  device=GPU
[--]   标定: fx=1785  t=(0.132, 0.104, 0.025)  enemy=red
```

**改了配置文件不用重启**——只有三类东西能热调（见第四节），其余（内参、外参、模型路径、
相机名）必须重启。如果只是想临时改几个旋钮值，优先用 `control.json`，不要动 yaml。

### 在 Foxglove 里接上（3 步，只需做一次）

1. 打开 Foxglove，点 **Open connection** → **Foxglove WebSocket** → 填 `ws://127.0.0.1:8765` → Open
2. 顶部 **Layouts** → **Import from file** → 选 `New_Start/06_sentry_foxglove/layout.json`
3. 在布局下拉里切到生成的那个布局

> **端口不一定是 8765**：8765 常被桌面上的 GUI 进程（VS Code、本工具自身等）占着。
> `start.sh` 检测到被占时会**自动顺延到 8766/8767…**，并在启动横幅里打印
> `连接：ws://127.0.0.1:8766`。**以那一行为准**，别死记 8765。
> 想固定端口：`./start.sh --ws-port 8770`。

> 若你的 Foxglove 之前连过别的项目，它会自动套用**旧布局**（话题对不上，面板全是"没数据"）。这时不用怀疑服务，按第 2 步导入本项目的 `layout.json` 即可。
> 本机实测：`ws://127.0.0.1:8765` 连上后服务端显示 `客户端=1`、`订阅 26 路`。

#### Image 面板空白？先看服务端日志，别在界面上瞎点

`layout.json` **不会自动加载**——Foxglove 每次启动都会恢复你上次的布局。没导入新布局时，
Image 面板的 `imageMode.imageTopic` 是空的，面板一片空白且**不报任何错**（2.42 就是这么静默）。
为此服务端把"面板到底订没订图"直接打出来了：

```
[v5]   127.0.0.1 订阅 26 路（新增 2）：/camera/raw, /camera/annotated
[v5]   → Image 面板已订阅 /camera/raw（服务端从现在起会推流）
[v5] 统计: plot=1699 img=400/400 客户端=1 通道=26 图像订阅=2
```

- `图像订阅=0` 且出现 `[!] 没有任何 Image 面板订阅图像通道` → **界面侧问题**，
  按上面第 2 步导入 `layout.json`；或直接点 Image 面板左上角的下拉框选 `/camera/raw`。
- `图像订阅≥1` 但界面还是空 → 才是客户端解码问题，把这段日志贴出来再查。
- `img=` 两路计数同步上涨（约 15 Hz）说明服务端推流正常，与界面无关。

> 导入后建议按一次 **Ctrl+S** 存成本地布局，之后每次启动自动恢复，就不用再导入了。

##### 还是不信？绕开界面，直接从数据流里抓图

```bash
# 连上 WS、订阅 /camera/raw 与 /camera/annotated，把收到的帧解成 jpg 存到 _run/frames/
/usr/bin/python3 New_Start/06_sentry_foxglove/ws_grab.py
# 打开 _run/frames/camera_raw_ws1.jpg 就是界面里该显示的那张图
```

抓到了 → 服务端与协议全对，问题只可能在"面板没选 topic"。
抓不到 → 才是 C++ 侧没取到帧。

##### 只想先看到图（排除布局干扰）

`layout_min_image.json` 里**只有两个 Image 面板**，没有任何 3D/曲线。导入它：
出图 → 说明链路通，再切回完整 `layout.json`；仍不出 → 才是客户端解码问题。

---

## 一·B、海康相机专用启动（`start_hik.sh`）

和 `start.sh` 的流程完全一样，只有"相机那一段"是专门为海康写的：

```bash
./New_Start/06_sentry_foxglove/start_hik.sh                    # 默认 configs/sentry.yaml
./New_Start/06_sentry_foxglove/start_hik.sh -c standard3
./New_Start/06_sentry_foxglove/start_hik.sh --exposure 2.5 --gain 16.9
./New_Start/06_sentry_foxglove/start_hik.sh --check            # 只自检
```

它比 `start.sh` 多做三件事：

1. **库路径只认海康**：`LD_LIBRARY_PATH` 剔掉大华 MVviewer 路径，前插
   `/opt/MVS/lib/64`（传输层 `libMvUsb3vTL.so` 必须和 `libMvCameraControl.so` 同目录）。
   同时检查这两个 `.so` 是否存在，并用 `ldd build/sentry_noros` 确认二进制真的链到
   `/opt/MVS/lib/64`，而不是仓库内那份缺传输层的副本。
2. **启动前真抓一帧**：跑 `build/camera_probe -g`，把实际分辨率、像素格式、采集模式打出来。
   相机没连、被占用、USB 带宽不足，在这一步就暴露，不用等哨兵跑起来从"等待首帧"里猜。
   不想取帧就加 `--skip-probe`。
3. **曝光/增益可命令行覆盖**：写进 `_run/control.json` 的 `camera` 段，
   C++ 每 200 ms 热加载，**不改源配置**。

实测输出（接的是 MV-CS060-10UC-PRO，本机无 usbfs 所以取帧会失败，属预期）：

```
[OK]   libMvCameraControl.so / libMvUsb3vTL.so
[OK]   二进制链接到 /opt/MVS/lib/64
[OK]   海康相机已在总线: 4-3（MV-CS060-10UC-PRO）
[缺]   /dev/bus/usb 不存在 → SDK 必报 0x80000006，自动降级为黑图
[--]   配置里的相机参数: exposure_ms=0.8 gain=16.9 camera=hikrobot
```

自检只报告不阻断：相机不通出黑图占位、串口不通走虚拟云台、端口被占自动顺延。

---

## 二、14 个面板分别看什么

画面分三层：**上层**左图像（原图/标注各半）右 3D；**中层** 2×2 曲线；**最底部**一条 8% 高的横排状态灯。

| 面板 | 位置 | 内容 |
|---|---|---|
| **Image: /camera/raw** | 左上 | 相机原始画面，不含任何绘制，用来对照原始观感 |
| **Image: /camera/annotated** | 左下 | 标注图：装甲板四点闭合轮廓、YOLO bbox、中心十字、`#编号 名称 尺寸 置信度`、EKF 预测的全部装甲板重投影（橙色）、`TRACK id=..` 距离、顶部状态条；无目标时中央显示 `NO ARMOR` |
| **3D: /scene** | 右上 40% | 装甲板长方体（带真实姿态角）、目标中心、瞄准点、弹道线、云台三轴、地面网格、相机视锥 |
| **Plot: 误差** | 中左上 | `err_yaw / err_pitch`（指令 − 当前姿态）、`cmd_yaw / gimbal_yaw`，20 秒窗口 |
| **Plot: 距离** | 中左下 | `dist`（相机到最近装甲板中心的三维距离，米）、`bullet_speed`，20 秒窗口 |
| **Plot: 性能** | 中右上 | `fps / yolo_ms / loop_ms / tx_age_ms`，12 秒窗口，卡顿一眼看出来 |
| **Plot: 时间/下发** | 中右下 | `frame_id`、`tx_seq`、`rx_hz`，12 秒窗口（见下节） |
| **Plot: raw 字段** | 中右下 | 直接画 `/sentry/raw.*` 的四个字段：`frame_id / armor_count / aim_valid / target_lock` |
| **Indicator ×5** | 最底一行 | 模式（IDLE/AUTO_AIM）、相机、串口、锁定、开火 |
| **RawMessages** | 最底右端 | `/sentry/raw` 全量 52 字段原始 JSON |

### 曲线"看着不动"怎么办

先分清是**数据没变**还是**配置没让它变**，两个原因很像。

**数据本身不变（最常见）。** 没有相机时 `fps` 恒 15、`target_*` 恒 0、`serial=SIM` 时 `tx_seq` 恒 0，几条线自然是平的。唯一有小抖动的是 `yolo_ms`（6.3~7.2ms），0.9ms 的波动在 30 秒窗口里被压成直线，看着就像死了。

为此加了三样东西：

1. **`Plot: 时间/下发` 里的 `frame_id`** —— 它只在出图时自增（`img_fps≈15Hz`），是一条阶梯上升线。**这条线在爬，就说明整条链路在动**；它平了，说明相机或出图停了，此时别去看 `tx_seq`（那会误判成"下发有问题"）。
2. **滑动窗口从 30 秒压到 12 秒**。Foxglove 的 Plot 默认 `followingViewWidth=30`（源码里 `os = 30`），窗口越宽，同样的抖动画得越平。
3. **`Plot: raw 字段`** 走的是 `/sentry/raw.<字段>` 这种 message path，证明整包 JSON 也在流动，而不是只有单字段通道活着。

**配置问题。** `make_layout.py` 早期版本写了三个**废键**：`showXAxis`、`showYAxis`、`isSynced` 里的前两个 —— Foxglove 只认 `showXAxisLabels` / `showYAxisLabels`，写错的键被静默忽略（不报错、只是不生效）。现在四个 Plot 面板的键名是照着 `app.asar` 里的 Plot 面板源码逐字核对的：

```python
{"showXAxisLabels": True, "showYAxisLabels": True, "showLegend": True,
 "xAxisVal": "timestamp", "isSynced": True,
 "followingViewWidth": 12, "playbackBarPosition": "right",
 "paths": [...], "legend": {"position": "floating"}}
```

曲线数组叫 **`paths`**（不是 `series`），每项 `{value, enabled, color, label, timestampMethod}`，`timestampMethod` 取 `receiveTime` / `publishTime` / `headerStamp`。

### 3D 里"相机随云台移动有变化"是怎么做到的

`/camera/pose` 由云台四元数 + `R_camera2gimbal / t_camera2gimbal` 算出，3D 面板 `followTf: "world"` 时相机会一直挂在场景里，云台一转视锥跟着摆。

实测（`control.json` 里 `sim_sweep: true` 让虚拟云台 ±30° 摆动 5 秒，采样 73 帧 `/camera/pose`）：

```
qx 幅度=1.1497   qy 幅度=1.2630   qz 幅度=1.2320   qw 幅度=1.1612
x  幅度=0.0476   y  幅度=0.1300   z  幅度=0.0454
```

姿态大幅变化、位置小幅变化（位置变化来自 `t_camera2gimbal` 被云台旋转补偿，属于正常）。

---

## 三、全部通道（31 路，实测）

| 话题 | 类型 | 说明 |
|---|---|---|
| `/sentry/raw` | json | 全量字段（**52 个**），排查问题的唯一真相源；Plot 可以按 `/sentry/raw.<字段>` 直接画其中任意数值字段 |
| `/sentry/mode` | json | 0=IDLE，1=AUTO_AIM（`mode_override` 可强制） |
| `/sentry/serial_ok` | json | 串口是否活着（3 秒内收到过帧） |
| `/sentry/camera_ok` | json | 本帧是否来自真相机 |
| `/sentry/frame_id` | json | **出图计数**，只在发图时自增（`img_fps≈15Hz`），阶梯线 = 时间在走 |
| `/sentry/rx_hz` | json | 下位机来帧频率 |
| `/sentry/fps` `/sentry/yolo_ms` `/sentry/loop_ms` | json | 性能 |
| `/sentry/cmd_yaw_deg` `/sentry/cmd_pitch_deg` | json | 下发的绝对角（度） |
| `/sentry/gimbal_yaw_deg` `/sentry/gimbal_pitch_deg` | json | 当前云台角（度） |
| `/sentry/err_yaw_deg` `/sentry/err_pitch_deg` | json | 指令误差（度） |
| `/sentry/dist` | json | 到装甲板中心距离（米） |
| `/sentry/target_num` `/sentry/target_lock` | json | 目标数 / 是否锁定 |
| `/sentry/tg_w` | json | 目标旋转角速度 |
| `/sentry/bullet_speed` `/sentry/bullet_count` | json | 弹速 / 弹数 |
| `/sentry/cmd_fire` | json | 开火指令 |
| `/camera/raw` `/camera/annotated` | foxglove.CompressedImage | 两路 JPEG |
| `/camera/pose` | foxglove.PoseInFrame | 相机在世界系位姿（3D 跟随用） |
| `/camera/calib` | foxglove.CameraCalibration | 内参，2 秒重发一次（晚连也能拿到） |
| `/scene` | foxglove.SceneUpdate | 3D 实体（12 个：4 装甲板 + 目标中心 + 瞄准点 + 弹道 + 三轴 + 地面） |

想确认服务端到底发了什么，不必开界面：

```bash
/usr/bin/python3 New_Start/06_sentry_foxglove/ws_probe.py -d 5
/usr/bin/python3 New_Start/06_sentry_foxglove/ws_probe.py -d 3 --save-image /tmp/frames
```

它会打印每个通道的条数/频率/大小，`--save-image` 顺便把一帧原图和标注图存成 jpg 供肉眼确认。

---

## 四、主动调参（不用重启）

调参走 `_run/control.json`，程序每 200 ms 读一次，**改完 0.2 秒生效**，`revision` 自增会打到日志里。

两种改法：

**A. 直接改文件**（手工/脚本）

```bash
cat > /home/feihu/sp_vision_25/_run/control.json <<'EOF'
{ "yolo_conf": 0.6, "camera": { "exposure_ms": 1.2, "gain": 20 } }
EOF
```

**B. 在 Foxglove 里发**（Publish 面板）
添加一个 **Publish** 面板 → Topic 填 `/tuning` → Message 选 `json` → 填同样的 JSON → Publish。
`foxglove_sentry.py` 收到后写进 `control.json`，效果与 A 完全一致。

### 能调的字段

| 字段 | 范围 | 作用 |
|---|---|---|
| `yolo_conf` | -1~1 | YOLO 置信度阈值，**最常调**；调高去掉误检，调低找回漏检 |
| `camera.exposure_ms` | >0 | 曝光（毫秒），运行中直接改相机 |
| `camera.gain` | >0 | 增益，暗环境提亮（噪声也会变大） |
| `ekf_accel_var` | 1~1e4 | 过程噪声（加速度），大=更信任观测、响应快但抖 |
| `ekf_angular_var` | 1~1e4 | 角加速度噪声，影响转速估计的跟随性 |
| `ekf_meas_scale` | 0.05~20 | 观测噪声缩放，大=更信任预测、平滑但滞后 |
| `min_detect_count` | -1~50 | 连续检出多少帧才建目标，抗误检 |
| `max_temp_lost` | -1~500 | 连续丢多少帧才删目标 |
| `delay_time` | -1~1 | 额外延迟补偿（秒），弹道提前量 |
| `yaw_offset_deg` | ±10 | yaw 静态偏置，校枪用 |
| `pitch_offset_deg` | ±10 | pitch 静态偏置 |
| `shoot_gate_deg` | 0.05~30 | 开火门限：预测误差小于它才允许开火 |
| `mode_override` | -1/0/1 | -1 跟下位机；0 强制 IDLE；1 强制自瞄 |
| `fire_enable` | bool | **发射总开关**，默认可在上位机侧一票否决 |
| `img_fps` | 1~60 | 图像发布频率（默认 15，降带宽先降它） |
| `jpeg_quality` | 20~95 | JPEG 质量 |
| `img_max_side` | 320~1920 | 图像长边上限 |
| `publish_images` | bool | 关掉可省带宽 |
| `bullet_speed_sim` | 10~30 | 虚拟云台时的弹速 |
| `sim_yaw_deg` / `sim_pitch_deg` | 任意 | 无串口时手动摆虚拟云台（3D 立刻跟着动） |
| `sim_sweep` | bool | 虚拟云台自动 ±30°/±10° 摆动，**没有硬件也能验证 3D 跟随** |

> 弹速注意：真实弹速不在 [10,25] 会被 planner 静默改成 22（`planner.cpp:31`），不报警。

---

## 五、start.sh 的自检项与降级行为

| 检查 | 失败时 |
|---|---|
| `build/sentry_noros` 存在 | 自动 `make` 一次，仍失败才退出（这是唯一会中断的项） |
| 配置文件存在（`-c` 指定的那套） | 列出 `configs/` 下全部可选文件后退出 |
| 海康相机枚举（VID `2bdf`） | 降级黑图，`camera_ok=false` |
| `/dev/bus/usb` 可访问 | 降级黑图（容器/沙箱常见，SDK 报 `0x80000006`） |
| `com_port` 存在、可读写、未被占用 | 降级虚拟云台；被占用会先尝试结束占用进程 |
| `yolo11_model_path`（回退 `model`） | 仅告警 |
| PyYAML / numpy | PyYAML 缺失会导致配置生成失败，退回原配置 |
| 端口 8765 | 被占先清残留的 `foxglove_sentry.py`；仍被占（别的程序）则自动顺延到 8766+，不会中断 |
| `DISPLAY` / `foxglove-studio` | 只起服务，不开窗口（可远程连） |

> 配置读取踩过的一个坑：`configs/*.yaml` **全部是 CRLF 行尾**，早期版本的 `grep | awk` 取
> `com_port` 时会带上 `\r`，导致 `[ -e "$PORT" ]` 永远为假、明明插着串口也报"不存在"。
> 现在统一走 `CFG_GET`（去引号 + 去 `\r` + 去尾空白）。你自己写脚本读这些 yaml 时同理，
> 或者干脆用 `yaml.safe_load` 读。

本机当前实测状态（无相机、无串口）：

```
1. 相机    [OK] 相机在总线(3-4)  [缺] /dev/bus/usb 不存在 → 黑图
2. 串口    [缺] /dev/gimbal 不存在 → 虚拟云台
4. 端口    [OK] 8765 空闲   [OK] DISPLAY=:0   [OK] foxglove-studio 已安装
```

---

## 六、排错

| 现象 | 原因 / 处理 |
|---|---|
| Foxglove 面板全"没数据" | 它套用了旧布局。导入 `layout.json`（见第一节第 2 步） |
| Foxglove 报 `Failed to parse channel schema` | 已修：`/camera/calib` 不再发 schema_obj（Foxglove 对 CameraCalibration 走内置解析） |
| 3D 全黑、只有一个网格 | 没收到 `/scene`。用 `ws_probe.py` 确认该通道有数据 |
| **图像面板一直空白**（其他面板有数据） | `imageMode` 写成了字符串。必须嵌套：`{"imageMode": {"imageTopic": "/camera/raw"}}`，已修，见下方专条 |
| 图像不动 | 没有新帧时程序复用占位图。看 `camera_ok` 与 `/sentry/fps` |
| fps 只有 1~2 | 旧版无帧降级会阻塞主循环，已修为按 `img_fps` 出占位图（实测 15 fps） |
| 相机打不开（`0x80000000/0x80000006`） | USB 层问题：换 USB3 口、确认 usbfs 已挂载、`dmesg` 看枚举 |
| `camera=NO-FRAME`，日志反复"等待首帧" | 开流成功但没拿到可用帧。**先看同一时刻的 `[相机] 格式=… 采集模式=… 曝光=… 每帧=…` 这行**，再跑 `./build/camera_probe -g`（见下） |
| Ctrl+C 后进程不退、要按好几次 | 已修：相机/串口线程原来 `detach` 且死等，退出时无人回收；现改为可中断 + join |
| 串口被占用 | `lsof /dev/gimbal`；start.sh 会尝试结束占用进程 |
| 想确认下位机在发数据 | 用 `启动/link_check.py`（功能3 的链路体检，纯只读） |
| `symbol lookup error: undefined symbol: CameraSetAeState` | 曾是大华同名库冲突，已改为「海康专用构建」根除，见下方专条 |

### 专条：Image 面板空白（`imageMode` 必须是对象）

`make_layout.py` 早期把 Image 面板写成：

```json
{"imageMode": "image", "imageTopic": "/camera/raw"}
```

**这是错的**，而且错得很隐蔽——Foxglove 不报任何错，面板就是一直白着。

依据是 Foxglove 2.42 自己的打包代码（`resources/app.asar` → `renderer/544.*.js`）：

```js
config.imageMode.imageTopic          // 运行时只从这里读话题
["imageMode", "calibrationTopic"]    // 设置树路径
```

官方"自动生成布局"的逻辑（`renderer/8789.*.js`）也印证了结构：

```js
const id = makeId("Image");
o[id] = { imageMode: { imageTopic: topic.name } };
```

所以 `imageMode` 是个**对象**，`imageTopic` 嵌在里面。原来那个写法让
`config.imageMode = "image"`，于是 `config.imageMode.imageTopic === undefined`，
面板找不到话题 → 空白。

**正确写法**（已修）：

```json
{
  "imageMode": {"imageTopic": "/camera/raw"},
  "scene": {}, "imageAnnotations": {}, "transforms": {}, "topics": {}, "layers": {}
}
```

### 专条二：Image 缺失的 5 个默认键（导入是整份替换）

Image 面板内部也走 ThreeDeeRender，它的默认 config 就是 asar 里 `ru("image")` 的返回值：

```js
function ru(n){const e=[];e.push(n==="image"?"imageMode":"general","scene");
  n==="image"&&e.push("imageAnnotations");
  e.push("transforms","topics","layers"); ...}
```

`Import from file` 是**整份替换**，不合并默认值。只写 `imageMode` 时
`config.topics[topic]` 之类的访问会抛 TypeError，订阅列表构造失败 →
**一个通道都不订**，同样零报错。`make_layout.py` 现在 6 个键全给，
`tools/check_foxglove_layout.py` 也会强制检查（缺键直接报错）。

### 专条三：图像通道必须带 `schemaName` **和** jsonschema（黑底红叉的真凶）

这条在**服务端**，改布局完全没用。两个条件缺一不可：

| 缺什么 | 后果 |
|---|---|
| 缺 `schemaName` | 面板不认这是一路图像，下拉里没有该 topic，`图像订阅=0` |
| 缺 `schema`（只给名字） | 面板认得 topic、也会订阅，但 `data` 到面板里还是 base64 **字符串**，当 jpeg 解码必然失败 → **黑底红叉** |

第二行就是 2026-12-07 20:51 那次的现象：日志里 `图像订阅=2`、`img=809/809`
一直在推，界面上两个面板全是红叉 —— 曲线全正常，因为曲线通道没有 `bytes` 字段。

Foxglove 的解码器选择逻辑（asar 里 `getDeserializer` 原样）：

```js
if (channel.schema == null)                 → JSON.parse，不做 base64 转换
else if (schema.encoding === "jsonschema")  → 按 schema 逐字段解码
```

而 jsonschema 解码器里只有这一条路能拿到字节：

```js
case "string":
  switch (field.contentEncoding) {
    case undefined: return { type: "string" };
    case "base64":  return { type: "uint8", isArray: true };  // ← data 必须走这里
  }
```

所以 `IMAGE_SCHEMA` 里的 `"data": {"type": "string", "contentEncoding": "base64"}`
是整条链路的命门。

> ⚠ **`schema` 字段必须传明文 JSON，不能 base64**。Foxglove 收到后走
> `JSON.parse(TextDecoder.decode(schema))`，传 base64 立刻报
> `Failed to parse channel schema on /camera/raw` /
> `Unexpected token 'e', "eyJ0eBlIj"... is not valid JSON`
> （`eyJ0eBlIj` 就是 `{"type"` 的 base64）。base64 只用于**二进制** schema，
> 例如 protobuf 的 FileDescriptorSet。本服务 `Channel` 里字段叫 `schema_text`，
> 就是原样的 `json.dumps(...)`，不要再去 b64encode。
本服务现在的通道描述：

```
[v5] 通道描述：/sentry/raw=(空)，/camera/pose=foxglove.PoseInFrame，
     /camera/raw=foxglove.CompressedImage(+schema 316B)，
     /camera/annotated=foxglove.CompressedImage(+schema 316B)，/scene=foxglove.SceneUpdate
```

`(+schema 316B)` 就是命门守住了；没有这一段就是红叉。

> ⚠ 反过来的坑：schema 写错会让**整批订阅失败**。Studio 一个 `subscribe` 消息里
> 带全部订阅，处理到 schema 解析失败的通道就抛异常，后面的通道一个都不订。
> 所以 `pose` / `scene` 故意**不给 schema**（它们的字段里没有 bytes，`JSON.parse`
> 直接就对），只给两路图像加。

另外 `Hub.ensure()` 只在**首次创建**通道时记 schemaName / schema，之后直接 return：

```python
def ensure(self, topic, schema_name="", schema_obj=None):
    ch = self.channels.get(topic)
    if ch is not None:
        return ch          # ← 后面 publish 传的 schemaName / schema 全被丢掉
```

通道是启动时预注册的，所以**预注册时就必须把两个都带上**（`PREREG` 里就是这么写的），
改 `push_image` 而不改预注册等于没改。

**一条命令判定"面板该不该有图"**（不看界面）：

```bash
./New_Start/06_sentry_foxglove/ws_grab.py --check      # 通道描述 + 各抓一帧
./New_Start/06_sentry_foxglove/ws_grab.py --schema-only  # 只查描述，秒出
```

`--check` 输出 `OK / BAD` 表格；`BAD` 就是面板必然空白，退出码 3。

其余字段（`calibrationTopic` / `synchronize` / `rotation` / `flipHorizontal` /
`flipVertical` / `minValue` / `maxValue` / `rectifyImage`）都有默认值，不用写。

`tools/check_foxglove_layout.py` 现在会强制校验这一条，写错直接报出来：

```bash
/usr/bin/python3 tools/check_foxglove_layout.py New_Start/06_sentry_foxglove/layout.json
```

自己确认"到底有没有图"（不依赖界面）：

```bash
# 看通道里有没有 JPEG（会顺手存成 jpg 供肉眼确认）
/usr/bin/python3 New_Start/06_sentry_foxglove/ws_probe.py -d 3 --save-image /tmp/frames
```

### 专条四：3D 里的相机视野（视锥）与"大色块挡视野"

3D 面板只认 `frame_id` 的世界坐标，**相机视野不会自动出现**，要自己画。

两条硬约束（都踩过）：

1. **`PoseInFrame` 不等于 tf**。`/camera/pose` 只让 3D 面板画一个姿态标记，
   不建立 `camera → world` 的父子关系；图像、内参都挂在 `frame_id="camera"` 上，
   没有这条变换，3D 就无法把它们摆到场景里。现在 `push_tf()` 每帧发
   `foxglove.FrameTransform`（`/tf`，parent=world, child=camera）。
2. **`spheres` / `arrows` 是实心几何**。球体在 3D 里是不透明的球，箭头是实心锥，
   几个叠在原点就把视野糊死了（用户截图里那三个红/绿/蓝大圆就是姿态/轴的实心标记）。
   现在场景里**只用细线**：目标点、瞄准点画十字，云台三轴画线，视锥画线框。
   同时 3D 面板配置里把 `/camera/pose`、`/camera/calib` 设为 `visible: false`
   （它们只是数据源，不需要画出来）。

视锥由 `SceneBuilder._frustum()` 生成，用的是 `/camera/calib` 同一套内参：

```python
# 每个角像素 (u,v) → 相机系射线 ((u-cx)/fx, (v-cy)/fy, 1)，归一化后用相机四元数转到世界系
# 长度 L = 目标距离，夹在 1.5~6 m（太短看不出张角，太长糊满屏）
```

输出 `camera_fov` 实体，9 条线段：光心→4 角、远端矩形 4 边、光轴。
用 `lines.type = 0`（LINE_LIST，逐对取点），**不能**用 1（LINE_STRIP，会连成一团）。

自检：

```bash
/usr/bin/python3 New_Start/06_sentry_foxglove/foxglove_sentry.py --selftest --ws-port 8880
# 实体列表里应出现 camera_fov      lines
```

数值校验（1280×720、fx=2414.9 时水平半角 14.8°、垂直 8.5°，3 m 处半宽 0.76 m）：

```bash
/usr/bin/python3 -c "
import sys; sys.path.insert(0,'New_Start/06_sentry_foxglove')
import foxglove_sentry as fs
sb=fs.SceneBuilder(); sb.set_intrinsics([2414.9,0,717.3, 0,2414.9,360, 0,0,1],1280,720)
e=[x for x in sb.build({'cqw':1,'cqx':0,'cqy':0,'cqz':0,'tg_dist':3})['entities'] if x['id']=='camera_fov'][0]
print(len(e['lines'][0]['points']))"
```

> `/camera/calib` 报 "Waiting for calibration messages…" 时，先确认服务端在发
> （`ws_grab.py --check` 或直接订阅该通道，应 2 s 一条，`K` 9 个、`P` 12 个）。
> 数据在流而面板还等，就是该面板的 `calibrationTopic` 指向了别处——本方案画视锥
> **不依赖它**，把那一栏清空即可。

### 专条：`0x80000007`（MV_E_NODATA，开流了但取不到图）

`MV_CC_GetImageBuffer` 在 100ms 内没等到帧就返回这个码。以前代码把它当**致命错误**
直接 `break`，于是抓图线程退出 → daemon 线程复位 USB → 重开流 → 又超时……
日志上表现为 `Reset usb successfully :)` 反复出现，相机看起来"永远连不上"。

现在 `io/hikrobot/hikrobot.cpp` 改成：

- 开流前**强制 `TriggerMode = Off`**。相机若上一次被 MVS 客户端设成软触发并保存，
  开流后一帧都不会来，是最常见的 NODATA 根因。
- 单次超时只当"首帧还没到"，最多重试 3 秒；连续 3 秒无帧才放弃并打印排查方向。
- 像素格式改成查表兜底：Bayer8 / BGR8 / RGB8 / Mono8 都认，认不出的格式**跳过该帧**
  而不是抛 `std::out_of_range`（原来那样会直接 `std::terminate` 崩掉整进程）。

一条命令定位根因：

```bash
./build/camera_probe -g
```

它会打印 `TriggerMode / PixelFormat / ExposureTime / Gain / FrameRate`，然后真取 3 帧。
若"强制关掉触发模式后就能取到帧"，根因就是触发模式；若仍取不到，按它给出的顺序
查曝光、线材、占用。

### 专条：`undefined symbol: CameraSetAeState`

这台机器上装过大华 MVviewer，它的相机 SDK 与本项目迈德威视的库**完全同名**，
但**没有 `CameraSetAeState`**：

```
/opt/DahuaTech/MVviewer/lib/libMVSDK.so      ← 大华相机 SDK（不含 CameraSetAeState）
io/mindvision/lib/amd64/libMVSDK.so          ← 迈德威视 SDK（原来本工程要用的）
```

大华安装时做了三件事，把同名库塞进了所有程序的搜索路径：

| 位置 | 内容 |
|---|---|
| `/etc/ld.so.conf.d/MV_SDK.conf` | 把 `/opt/DahuaTech/MVviewer/lib` 注册进 ld.so.cache |
| `/usr/lib/libMVSDK.so` | 一个指回大华目录的软链（`/usr/lib` 是默认搜索路径） |
| `~/.bashrc:128` | `export LD_LIBRARY_PATH=/opt/DahuaTech/MVviewer/lib:...` |

因为是**惰性绑定**，`--help` 或只跑海康相机时都不报，症状看起来随机；一旦走到
`io/mindvision/mindvision.cpp` 那一行才崩。

**现在的做法：干脆不用大华，整机只走海康。**

1. **代码层（治本）**：`io/CMakeLists.txt` 新增 `option(SP_ENABLE_MINDVISION ... OFF)`，
   默认**不编**迈德威视后端。于是二进制 `DT_NEEDED` 里根本没有 `libMVSDK.so`，
   大华怎么装都影响不到它 —— 这是"消灭冲突"而不是"抢加载顺序"。
   要用迈德威视时显式打开：`cmake -DSP_ENABLE_MINDVISION=ON ..`
2. **构建层**：海康改为链接**系统安装**的 `/opt/MVS/lib/64/libMvCameraControl.so`。
   仓库内 `io/hikrobot/lib/amd64` 只有那一个 `.so`（md5 与系统版一致），缺
   `libMvUsb3vTL.so` 传输层，SDK 会因此报 `0x80000006`，相机永远打不开。
   现在 RPATH 里带的是 `/opt/MVS/lib/64`，传输层齐全。
3. **系统层**：`启动/kill_dahua.sh` 把上面三处污染全部清掉并备份
   （`/var/backups/dahua-pollution/<时间戳>/`），可 `--restore` 还原。
   ```bash
   sudo bash 启动/kill_dahua.sh --check    # 只体检
   sudo bash 启动/kill_dahua.sh            # 真清（自动备份）
   ```
   顺带解决一个隐藏问题：大华目录里塞了一份 ffmpeg（`libavcodec.so.58` 等），
   会把 OpenCV 自己的 ffmpeg 顶掉，解码路径变得不可预期。

自己验证：

```bash
# 1) 二进制不该依赖 libMVSDK.so（无输出 = 正确）
readelf -d build/sentry_noros | grep 'libMVSDK\.so'

# 2) 海康库应来自 /opt/MVS/lib/64
ldd build/sentry_noros | grep -E 'MvCameraControl|MvUsb3vTL'

# 3) 不应出现任何大华路径
ldd build/sentry_noros | grep -i dahua

# 4) 强制解析全部符号，能立刻暴露惰性绑定问题（无输出 = 干净）
ldd -r build/sentry_noros 2>&1 | grep -i undefined
```

> 改了 `io/CMakeLists.txt` 之后必须重新 configure 一次（`cmake -S . -B build`），
> 只 `make` 会沿用旧的 `SP_ENABLE_MINDVISION` 缓存值。
> 另外 `configs/uav.yaml`、`configs/example.yaml` 里写的是 `camera_name: mindvision`，
> 海康专用构建下会直接抛错并提示改 `hikrobot` 或打开该选项。

---

## 七、与其它功能的关系

- **功能3** `03_cpp_real/`：C++ 真实链路 + 三布局。功能6 复用了它的 Foxglove 协议层实现思路，数据源换成哨兵的 44 字段 JSON。
- **`04_serial_io`**：串口通信已确认可用，功能6 的 `io::Gimbal` 直接沿用，没有改动协议。
- **`启动/run.sh`**：通用的启动器（`list/check/build/app/task`）。功能6 是专用一键脚本，两者不冲突；想跑别的程序仍用 `启动/run.sh`。

---

## 八、源码改动清单（相对原始仓库）

| 文件 | 改动 | 必要性 |
|---|---|---|
| `src/sentry_noros.cpp` | **新增** 哨兵无 ROS 主程序 | 功能6 主体 |
| `CMakeLists.txt` | 新增 `sentry_noros` 可执行目标 | 无它编不出来 |
| `io/camera.hpp` `.cpp` | 新增 `set_exposure_ms()/set_gain()` | 运行中调相机参数 |
| `io/hikrobot/hikrobot.hpp` `.cpp` | 曝光/增益改为可运行时写入 | 同上 |
| `tasks/auto_aim/aimer.hpp` | `AimPoint` 加默认初始化 | **修 bug**：原来无目标时读到未初始化内存，3D 里出现 `6.3e-310` 的幽灵瞄准点 |
| `src/sentry_noros.cpp` | 无帧时按 `img_fps` 出占位图而非阻塞 | **修 bug**：原降级逻辑把整条链路拖到 1.7 Hz |

其中 `aimer.hpp` 那条是库级缺陷，`mt_auto_aim_debug` 等旧程序同样受益。
