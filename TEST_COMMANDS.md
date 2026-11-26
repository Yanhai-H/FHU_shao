# sp_vision_25 测试程序启动命令手册

> 适用路径：`/home/feihu/sp_vision_25`
> 生成日期：2026-11-17

# 1. 清掉 ^Z 留下的僵尸任务（在当前这个 shell 里）
kill -9 %1 2>/dev/null; pkill -9 -f build/camera_

# 2. 看现在到底卡在哪
./run_test.sh camera-check

# 3. 如果还报占用或资源异常，一键修
./run_test.sh camera-fix

# 4. 正常了再启动
./run_test.sh camera detect


---

## 0. 通用约定

### 0.1 工作目录

所有测试的默认路径（`configs/*.yaml`、`assets/*`）都是**相对路径**，必须先进入项目根目录：

```bash
cd /home/feihu/sp_vision_25
```

在 `build/` 目录里运行会找不到配置和素材。

### 0.2 参数写法（重要）

本项目的 `tests/*.cpp` 使用 OpenCV `CommandLineParser`，且把位置参数（`@input-path`、`@config-path`）声明在了 keys 中间而非末尾，导致**短选项加空格的形式会被解析器吞掉**。

```bash
# 错误：静默跑 0 帧，不报错退出
./build/auto_aim_test -e 20

# 正确
./build/auto_aim_test --end-index=20
```

规则：

| 类型 | 写法 | 示例 |
|---|---|---|
| 选项 | `--长名=值` | `--end-index=50` |
| 开关 | `--长名` 或 `-短名` | `-d`、`-t`、`-f` |
| 位置参数 | 裸传，不带前缀 | `assets/demo/demo` |

### 0.3 编译

```bash
cmake -B build                          # 仅改了 CMakeLists 后需要
make -C build -j$(nproc)                # 全量
make -C build auto_aim_test -j$(nproc)  # 只编译单个
```

产出的可执行文件在 `build/` 下，文件名与源文件同名。

---

## 1. 本机环境现状

| 项目 | 状态 | 影响 |
|---|---|---|
| Intel GPU | 无（`/dev/dri` 不存在） | 所有 `device: GPU` 配置抛 OpenVINO GPU 异常 |
| 海康工业相机 | 已连接 `MV-CS060-10UC-PRO`（`2bdf:0001`, bus4 dev4），`/dev/bus/usb` 可用，实测 59 fps | 可用（见 3.0） |
| USB 摄像头 | 无 `/dev/video*` | UVC 类测试无法打开 |
| 串口 / CAN | 无 `/dev/ttyACM*`、`/dev/gimbal` | 下位机、云台、IMU、C 板类不可用 |
| ROS2 | humble 已安装，`foxglove_bridge` 可用 | `publish_test` 等 3 个需 `sp_msgs` 才能编译 |

### CPU 配置自动降级

GPU 配置会被脚本降级到 `build/cpu_cfg/`：

```bash
mkdir -p build/cpu_cfg
for f in sentry standard3 standard4 ascento mvs; do
  sed 's/^device: GPU/device: CPU/' configs/$f.yaml > build/cpu_cfg/$f.yaml
done
```

下方的 `build/cpu_cfg/*.yaml` 均由此产生。

---

## 2. 离线视频类（当前可直接运行）

无需任何硬件，仅依赖 `assets/demo/` 与 `configs/`。

### 2.1 auto_aim_test — 自瞄

```bash
# 跑完整 demo（约数百帧，带窗口）
./build/auto_aim_test assets/demo/demo

# 只跑前 50 帧
./build/auto_aim_test --end-index=50 assets/demo/demo

# 从第 100 帧跑到第 200 帧
./build/auto_aim_test --start-index=100 --end-index=200 assets/demo/demo

# 换配置
./build/auto_aim_test --config-path=configs/demo.yaml assets/demo/demo
```

| 参数 | 默认 | 说明 |
|---|---|---|
| `--config-path` | `configs/demo.yaml` | YAML 配置 |
| `--start-index` | `0` | 起始帧 |
| `--end-index` | `0` | 结束帧，0 表示跑完 |
| `assets/demo/demo` | 位置参数 | **不带扩展名**，自动拼 `.avi` / `.txt` |

退出：窗口内按 `q`，或 `Ctrl-C`。

### 2.2 detector_video_test — 识别器（纯检测）

```bash
./build/detector_video_test --config-path=configs/demo.yaml assets/demo/demo.avi
./build/detector_video_test --config-path=configs/demo.yaml --end-index=50 assets/demo/demo.avi
./build/detector_video_test --config-path=configs/demo.yaml -t assets/demo/demo.avi   # 传统方法
```

注意：此处的视频路径要**带 `.avi`**，与 `auto_aim_test` 不同。

### 2.3 auto_buff_test — 打符

`sentry.yaml` 缺少 `buff_detector` 段，必须用 `standard3`：

```bash
./build/auto_buff_test --config-path=build/cpu_cfg/standard3.yaml --end-index=50 assets/demo/demo
```

### 2.4 planner_test_offline — 规划器离线仿真

```bash
./build/planner_test_offline configs/standard3.yaml
./build/planner_test_offline configs/standard3.yaml --d=4.0 --w=8.0
```

| 参数 | 默认 | 说明 |
|---|---|---|
| `--d` | `3.0` | 目标距离 (m) |
| `--w` | `5.0` | 目标角速度 (rad/s) |

该程序是**无限循环**，不会自行退出，用 `Ctrl-C` 结束。

---

## 3. 工业相机类（海康 MV-CS060-10UC-PRO）

### 3.0 调用当前连接的相机

本机已插入 `MV-CS060-10UC-PRO`（`2bdf:0001`，Bus 004 Device 004）。

**先自检：**

```bash
./run_test.sh camera-check
```

输出示例（全部通过时）：

```
物理连接 : 已发现
           - MV-CS060-10UC-PRO [2bdf:0001 bus4 dev2]
设备节点 : /dev/bus/usb/004/002 存在（crw-rw-rw-）
占用情况 : 空闲
MVS SDK  : 已安装 (/opt/MVS)
动态库   : 已注册到 ldconfig
MVSDK    : 自带库完整（含 CameraSetAeState）
实际加载 : /home/feihu/sp_vision_25/io/mindvision/lib/amd64/libMVSDK.so （正确）
--------------------------------------------------
结论: 可以调用相机
```

任何一项失败都会显示对应的缺失原因，并以非零码退出。各行的判断依据：

| 行 | 判据 | 失败含义 |
|---|---|---|
| 物理连接 | sysfs 是否存在 `idVendor=2bdf` | 相机没插好或没供电 |
| 设备节点 | `/dev/bus/usb/BBB/DDD` 是否为字符设备（按当前 bus/dev 精确拼） | usbfs 没映射这条总线 |
| 占用情况 | 扫 `/proc/*/fd` 找谁持有该节点 | 有残留进程（多为 `^Z` 造成） |
| 库搜索路径 | `LD_LIBRARY_PATH` 是否含 `io/hikrobot/lib/amd64` | 会导致 SDK 丢传输层 |
| MVS SDK / 动态库 | `/opt/MVS/lib/64` 与 ldconfig | SDK 未装或未注册 |
| MVSDK / 实际加载 | 自带库符号表、`ldd` 实际解析路径 | 被大华同名旧库抢占 |

**直接调用（在相机可访问的环境下）：**

```bash
./run_test.sh camera              # 采图并显示，等价 camera_test
./run_test.sh camera detect       # 相机 + 识别器
./run_test.sh camera thread       # 相机线程
./run_test.sh camera handeye      # 手眼标定
```

脚本会先做诊断，各项全部通过才真正启动；否则给出缺失项并返回非零，不会让你对着 `Not found camera!` 猜原因。

**裸命令等价写法：**

```bash
./build/camera_test --config-path=configs/camera.yaml -d
./build/camera_detect_test build/cpu_cfg/sentry.yaml
./build/camera_thread_test build/cpu_cfg/ascento.yaml
```

**常见坑：`undefined symbol: CameraSetAeState`**

现象：

```
./build/camera_detect_test: symbol lookup error: undefined symbol: CameraSetAeState
```

原因：系统里装过大华 MVviewer，它的 `/lib/libMVSDK.so`（版本 2.1）和项目自带的
`io/mindvision/lib/amd64/libMVSDK.so` **同名但不同版本**，前者不含 `CameraSetAeState`。
如果 `LD_LIBRARY_PATH` 指向 `/lib` 或 `/opt/DahuaTech/MVviewer/lib`，它会抢在
RUNPATH 之前被加载，于是符号解析失败。

验证方法：

```bash
# 复现
LD_LIBRARY_PATH=/lib ./build/camera_detect_test --help
# 修正（只前置迈德威视目录，海康库不要加进来）
LD_LIBRARY_PATH=$PWD/io/mindvision/lib/amd64:$LD_LIBRARY_PATH \
  ./build/camera_detect_test build/cpu_cfg/sentry.yaml
```

`run_test.sh` 已在启动时把**迈德威视**库目录插到 `LD_LIBRARY_PATH` 最前面，
所以用脚本启动不会踩这个坑。`camera-check` 也会打印"实际加载"的库路径供核对。

> ⚠ **不要**把 `io/hikrobot/lib/amd64` 也加进 `LD_LIBRARY_PATH`。
> 该目录只有 `libMvCameraControl.so`，缺少配套传输层 `libMvUsb3vTL.so`；
> 海康 SDK 按自身所在目录找插件，加载不到传输层就直接
> `MV_CC_EnumDevices failed: 0x80000006 (MV_E_RESOURCE)`，相机永远打不开。
> 海康库走 `/opt/MVS/lib/64` 即可（已注册到 ldconfig）。
> 实测对比（同一台相机、同一时刻）：
>
> ```
> LD_LIBRARY_PATH=.../io/hikrobot/lib/amd64  → 0x80000006  nDeviceNum=0
> 不设置 LD_LIBRARY_PATH                       → MV_OK        nDeviceNum=1
> ```

**容器内如何真正打开相机**

SDK 通过 usbfs 访问设备，必须让容器看到 `/dev/bus/usb`。三种方式任选其一：

```bash
# 方式一：直接给容器设备（docker run 时加）
--device=/dev/bus/usb

# 方式二：特权模式（不推荐长期使用）
--privileged

# 方式三：直接在宿主机的机器人小电脑上跑，不使用容器
cd /home/feihu/sp_vision_25 && ./run_test.sh camera
```

挂载后重新执行 `./run_test.sh camera-check`，全部通过即可出图。

**错误码先查表（`/opt/MVS/include/MvErrorDefine.h`）**

`0x80000006` 是 **MV_E_RESOURCE（申请资源失败）**，不是权限拒绝。它表示 SDK 拿不到
USB 接口资源，按下面的顺序排查，越靠前越常见：

| 成因 | 判断方法 | 处理 |
|---|---|---|
| `LD_LIBRARY_PATH` 含海康库目录（缺传输层） | `camera-check` 的"库搜索路径"一行 | `unset LD_LIBRARY_PATH`，用 `./run_test.sh` 启动 |
| 节点被别的进程占用 | `camera-check` 的"占用情况"一行 | `./run_test.sh camera-fix` |
| 设备节点没映射进来 | `camera-check` 的"设备节点"一行 | 容器透传 `/dev/bus/usb` 后 **重启容器** |
| 端口/驱动状态异常 | 前三项都正常仍失败 | `camera-fix` 会发 USB 端口复位 |

一键判因 + 修复：

```bash
./run_test.sh camera-check    # 只看原因
./run_test.sh camera-fix      # 杀占用 → 查节点 → 枚举 → 复位 → 再枚举
./build/camera_probe -o       # 最小探针，只调 MVS SDK，不加载 OpenCV/YOLO
```

`camera_probe` 会把错误码翻译成中文，比在一堆 `Reset usb successfully` 里找线索快得多。

**坑一：Ctrl-Z 会留下独占设备的幽灵进程**

```
^Z
[1]+  已停止               ./run_test.sh camera detect
```

`Ctrl-Z` 发的是 `SIGSTOP`，进程进入 `T` 状态但**不会释放设备句柄**。之后任何一次启动
都会 `MV_CC_EnumDevices failed: 0x80000006`，因为相机被那个"已停止"的进程独占着。

此时 `SIGTERM` 无效（已停止的进程不处理信号），必须：

```bash
pkill -9 -f build/camera_     # 注意 -9
sleep 2
./run_test.sh camera-check
```

用 `ps -o stat -p <pid>` 看到 `Tl` 就是这个情况。

**坑二：驱动守护线程会"复位自己到死循环"**

这个项目 `io/hikrobot/hikrobot.cpp` 的守护线程逻辑是：采集没跑起来就 `reset_usb()`
然后立刻重试。日志时间戳能看出节奏：

```
21:51:47.694  EnumDevices failed
21:51:47.923  Reset usb successfully   ← 229ms 后
21:51:48.152  EnumDevices failed
21:51:48.380  Reset usb successfully
```

`libusb_reset_device` 会让设备重新枚举，正常需要 1~2 秒才会重新出现在总线上；而它在
229ms 后就重试，永远赶不上枚举完成，于是把自己钉死在这个循环里——**一旦进入就再也
不会自己恢复**，日志刷成一片 `Reset usb successfully :)`。

已在此基础上给复位后加了 1.5s 等待（`hikrobot.cpp` 守护线程内），让它有机会等到设备
回来。若你把这行改动回退，那么每次出现该循环都必须手动 `kill -9` 并复位端口。

**坑三：udev 权限（较少见）**

只有"节点存在 + 占用空闲 + 复位后仍失败"，且节点权限不是 `crw-rw-rw-` 时才是权限问题：

```bash
echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="2bdf", MODE="0666"' | \
  sudo tee /etc/udev/rules.d/99-hikrobot.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### 3.1 全部相机测试命令

需要相机可访问（`/dev/bus/usb` 存在或直接在机器人小电脑上运行）。

```bash
./build/camera_test --config-path=configs/camera.yaml -d
./build/camera_detect_test build/cpu_cfg/sentry.yaml
./build/camera_detect_test build/cpu_cfg/sentry.yaml -t          # 传统识别
./build/camera_thread_test build/cpu_cfg/ascento.yaml
./build/handeye_test --config-path=configs/handeye.yaml -d
./build/minimum_vision_system build/cpu_cfg/standard3.yaml       # 还需串口

# 最小探针：只调 MVS SDK，用来判断"是相机的问题还是程序的问题"
./build/camera_probe            # 枚举并打印型号/序列号
./build/camera_probe -o         # 枚举后尝试 OpenDevice 再 Close
./build/camera_probe -r /dev/bus/usb/004/004   # 对端口做一次 USB 复位
```

| 程序 | 关键参数 |
|---|---|
| `camera_test` | `-c/--config-path`（默认 `configs/camera.yaml`）、`-d/--display` |
| `camera_detect_test` | 位置参数 config；`-t/--tradition` |
| `camera_thread_test` | 位置参数 config（默认 `configs/ascento.yaml`） |
| `handeye_test` | `-c/--config-path`、`-d/--display` |
| `minimum_vision_system` | 位置参数 config，串口为必需 |

注意：

- `configs/handeye.yaml` **不存在**，需先从 `configs/example.yaml` 复制并按现场相机参数修改。
- `camera_test` / `camera_detect_test` / `camera_thread_test` 的配置是**位置参数**，裸传，不能写 `--config-path=`。

---

## 4. USB 摄像头类

需要 `/dev/video*` 设备节点。

```bash
./build/usbcamera_test build/cpu_cfg/sentry.yaml -d
./build/usbcamera_test build/cpu_cfg/sentry.yaml -n video2 -d
./build/usbcamera_detect_test build/cpu_cfg/sentry.yaml -d
./build/multi_usbcamera_test build/cpu_cfg/sentry.yaml -d
```

| 参数 | 说明 |
|---|---|
| `-d/--display` | 显示视频流 |
| `-n/--name` | 端口名，默认 `video0` |

---

## 5. 串口 / 下位机类

需要 C 板、云台电机或达妙 IMU 已连接，串口权限已配置（`dialout` 组或 `/dev/gimbal` udev 规则）。

```bash
./build/cboard_test build/cpu_cfg/standard3.yaml
./build/dm_test
./build/fire_test build/cpu_cfg/standard3.yaml
./build/gimbal_test build/cpu_cfg/standard3.yaml
./build/gimbal_test build/cpu_cfg/standard3.yaml -f
./build/gimbal_response_test build/cpu_cfg/sentry.yaml
./build/gimbal_response_test build/cpu_cfg/sentry.yaml --axis=yaw --delta-angle=8 --circle=0.2 --signal-mode=triangle_wave
./build/planner_test build/cpu_cfg/standard3.yaml --d=3.0 --w=5.0
```

| 程序 | 参数 |
|---|---|
| `cboard_test` | 位置参数 config（默认 `configs/standard.yaml`，**该文件不存在**，用 standard3） |
| `dm_test` | 无参数，启动即打开 IMU 串口 |
| `fire_test` | 位置参数 config，必填 |
| `gimbal_test` | 位置参数 config 必填；`-f` 同时开火 |
| `gimbal_response_test` | 位置参数 config；`--axis`（yaw/pitch）、`--delta-angle`、`--circle`、`--signal-mode`（triangle_wave 等） |
| `planner_test` | 位置参数 config；`--d`、`--w` |

串口设备创建（readme 3.2 第 7 节）：

```bash
sudo usermod -a -G dialout $USER
sudo touch /etc/udev/rules.d/99-usb-serial.rules
# 写入: SUBSYSTEM=="tty", ATTRS{idVendor}=="xxxx", ATTRS{idProduct}=="xxxx", ATTRS{serial}=="xxxx", SYMLINK+="gimbal"
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/gimbal
```

---

## 6. ROS2 类（当前未编译）

```bash
./build/publish_test
./build/subscribe_test
./build/topic_loop_test
```

这三个被 CMake 的 `if(ament_cmake_FOUND AND rclcpp_FOUND AND ...)` 包裹，只有找到 ROS2 环境才会生成。启用步骤：

```bash
source /opt/ros/humble/setup.bash     # 按实际发行版替换
cmake -B build
make -C build -j$(nproc)
```

---

## 7. 一键启动器

```bash
./run_test.sh list                              # 列出全部测试与当前可运行状态
./run_test.sh camera-check                      # 自检当前连接的相机
./run_test.sh camera                            # 用当前相机采图
./run_test.sh camera detect                     # 相机 + 识别
./run_test.sh auto_aim_test --end-index=50
./run_test.sh detector_video_test --end-index=50
./run_test.sh planner_test_offline
./run_test.sh gimbal_response_test --axis=pitch
```

脚本职责：

1. 自动 `cd` 到项目根目录；
2. 自动生成 `build/cpu_cfg/*.yaml`；
3. 为每个测试填入正确的配置路径与参数形式；
4. 运行前检查相机 / 串口是否在位并给出告警。

---

## 8. 常见报错速查

| 报错 | 原因 | 处理 |
|---|---|---|
| 静默退出、日志 0 行 | 用了 `-e 20` 这类空格写法 | 改 `--end-index=20` |
| `[GPU] Can't get PERFORMANCE_HINT property` | 配置 `device: GPU` 但无核显 | 用 `build/cpu_cfg/*.yaml` |
| `YAML::TypedBadConversion` | 配置缺字段（如 sentry 无 buff 段） | 打符改用 standard3 |
| `YAML::BadFile` | 配置文件路径错 | 检查路径，注意相对根目录 |
| `MV_CC_EnumDevices failed: 0x80000006` | 上一个测试进程还占着相机（多为 stopped 状态） | `pkill -9 -f build/camera_` 后等 2 秒 |
| `Not found camera!` | 相机未透传 USB，或 udev 权限不足 | 挂载 `/dev/bus/usb`，见 3.0 |
| `symbol lookup error: undefined symbol: CameraSetAeState` | 大华 MVviewer 的同名旧版 `libMVSDK.so` 经 `LD_LIBRARY_PATH` 抢先加载 | 用 `./run_test.sh` 启动，或手动 export 自带库路径 |
| `[DM_IMU] failed to open serial port` | 串口不存在或无权限 | 接设备 + `dialout` 组 |
| `CAP_IMAGES: can't find starting number` | 视频路径传错（把配置当成了视频） | 检查位置参数顺序 |
| `dbind-WARNING ... accessibility bus` | GTK 无障碍总线告警 | 无害，忽略 |

---

## 9. 测试程序与源码对照

| 可执行文件 | 源码 | 说明 |
|---|---|---|
| `auto_aim_test` | `tests/auto_aim_test.cpp` | 自瞄（录制视频） |
| `auto_buff_test` | `tests/auto_buff_test.cpp` | 打符（录制视频） |
| `detector_video_test` | `tests/detector_video_test.cpp` | 识别器（视频） |
| `planner_test_offline` | `tests/planner_test_offline.cpp` | 规划器（离线） |
| `planner_test` | `tests/planner_test.cpp` | 规划器（实车） |
| `camera_test` | `tests/camera_test.cpp` | 工业相机 |
| `camera_detect_test` | `tests/camera_detect_test.cpp` | 识别器（工业相机） |
| `camera_thread_test` | `tests/camera_thread_test.cpp` | 相机线程 |
| `handeye_test` | `tests/handeye_test.cpp` | 手眼标定 |
| `minimum_vision_system` | `tests/minimum_vision_system.cpp` | 最小视觉系统 |
| `multi_usbcamera_test` | `tests/multi_usbcamera_test.cpp` | 多 USB 相机 |
| `usbcamera_test` | `tests/usbcamera_test.cpp` | USB 相机 |
| `usbcamera_detect_test` | `tests/usbcamera_detect_test.cpp` | 识别器（USB 相机） |
| `cboard_test` | `tests/cboard_test.cpp` | C 板通信 |
| `dm_test` | `tests/dm_test.cpp` | 达妙 IMU |
| `fire_test` | `tests/fire_test.cpp` | 开火 |
| `gimbal_test` | `tests/gimbal_test.cpp` | 云台通信 |
| `gimbal_response_test` | `tests/gimbal_response_test.cpp` | 云台响应 |
| `publish_test` | `tests/publish_test.cpp` | ROS 发送（未编译） |
| `subscribe_test` | `tests/subscribe_test.cpp` | ROS 接收（未编译） |
| `topic_loop_test` | `tests/topic_loop_test.cpp` | ROS 话题循环（未编译） |

---

## 10. 接入 Foxglove Studio

本机已装好 `foxglove_bridge 0.8.3`、`Foxglove Studio 2.42.0`、ROS2 humble。

### 10.1 为什么需要桥接

项目的数据出口是 `tools::Plotter`，往 `127.0.0.1:9870` 发 **UDP JSON**，那是给 PlotJuggler 用的，Foxglove 读不了。项目自带的 ROS2 接口只有一个 `auto_aim_target_pos`（`std_msgs/String`，且依赖缺失的 `sp_msgs`），所以需要一层桥：

```
auto_aim_test ──Plotter──> UDP 127.0.0.1:9870 (JSON)
                                  │
                    tools/plotter_bridge.py
                                  │
                     /plotter/<字段>  (Float64/Bool/String)
                                  │
                      foxglove_bridge :8765
                                  │
                     Foxglove Studio（本机或远程）
```

### 10.2 三步启动

**最省事：一条命令起两个桥**

```bash
cd ~/sp_vision_25
./foxglove.sh            # 后台起 plotter_bridge + foxglove_bridge，Ctrl-C 一起退
./foxglove.sh --studio   # 顺带打开 Foxglove Studio
```

然后另开一个终端跑数据源即可（见下面终端 3）。

**手动分终端启动（便于看各自日志）**

```bash
cd ~/sp_vision_25
source /opt/ros/humble/setup.bash
```

**终端 1：启动 Foxglove 桥**

```bash
ros2 run foxglove_bridge foxglove_bridge
# 或 ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

**终端 2：启动 JSON → ROS2 桥**

```bash
/usr/bin/python3 tools/plotter_bridge.py
# 可选参数：--port 9870  --prefix /plotter  --raw
```

**终端 3：跑任意会产生数据的功能**

```bash
./run_test.sh auto_aim_test --end-index=200
```

**终端 4：打开 Foxglove Studio**

```bash
foxglove-studio
```

### 10.3 Foxglove Studio 连接设置

1. 左侧 `Open connection` → 选 **Foxglove WebSocket**
2. 地址填 `ws://localhost:8765`（远程填 `ws://<机器人IP>:8765`）
3. 连接后在 **Topics** 面板能看到 `/plotter/*`
4. 加一个 **Plot** 面板，在 Series 里填 `/plotter/cmd_yaw.data`、`/plotter/gimbal_yaw.data` 等

字段命名规则：JSON 的 key 原样变成话题名，比如 `data["cmd_yaw"]` → `/plotter/cmd_yaw`。
布尔量（如 `shoot`）用 `std_msgs/Bool`，可用于状态指示灯或 Plot 的 0/1 曲线。

### 10.4 远程调试

机器人端（`foxglove_bridge` 默认监听 `0.0.0.0:8765`）：

```bash
ros2 run foxglove_bridge foxglove_bridge --ros-args -p port:=8765
```

本机连 `ws://<机器人IP>:8765`。若连不上，检查：

```bash
sudo ufw allow 8765/tcp
ss -lntp | grep 8765
```

### 10.5 录包回放

在线看的同时录一份，赛后可以反复回放：

```bash
# 先 source，然后
ros2 bag record -a -o aim_run
# 回放
ros2 bag play aim_run
```

录出来的 `.db3` 可以直接在 Foxglove Studio 的 `Open local file` 里打开；若装了 MCAP 存储插件，加 `-s mcap` 得到 `.mcap` 更通用。

### 10.6 常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| Foxglove 连不上 `ws://localhost:8765` | foxglove_bridge 没启动 | `ros2 node list` 确认，检查 8765 端口 |
| 顶部没有 `/plotter/*` | bridge 脚本没跑，或程序没发数据 | 先跑测试程序，再看 `ros2 topic list` |
| Plot 面板曲线为空 | 填的字段路径不对 | 用 `ros2 topic echo /plotter/cmd_yaw --once` 确认 |
| `import rclpy` 失败 | 用了默认 python3.13 | 必须用 `/usr/bin/python3`（3.10） |
| 话题太多刷屏 | 每个字段一个话题 | 加 `--prefix` 区分，或在 Foxglove 里只订需要的 |
| 远程能 ping 通但连不上 | 防火墙 / bridge 只监听 127.0.0.1 | 见 10.4 |

### 10.7 字段与话题对照（auto_aim_test 为例）

| JSON 字段 | ROS2 话题 | 类型 |
|---|---|---|
| `cmd_yaw` | `/plotter/cmd_yaw` | Float64 |
| `shoot` | `/plotter/shoot` | Bool |
| `gimbal_yaw` | `/plotter/gimbal_yaw` | Float64 |
| `armor_x` / `armor_y` | `/plotter/armor_x`、`/plotter/armor_y` | Float64 |
| `w`（yaw 角速度） | `/plotter/w` | Float64 |
| `nis` / `nees` | `/plotter/nis`、`/plotter/nees` | Float64 |

完整字段见 `tests/auto_aim_test.cpp` 里 `data["..."] = ...` 的赋值列表。

