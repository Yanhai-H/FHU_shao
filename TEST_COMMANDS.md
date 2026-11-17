# sp_vision_25 测试程序启动命令手册

> 适用路径：`/home/feihu/sp_vision_25`
> 生成日期：2026-11-17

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
| 海康工业相机 | 已连接 `MV-CS060-10UC-PRO`（`2bdf:0001`, bus4 dev4），但 `/dev/bus/usb` 不存在 | SDK 报 `Not found camera!` |
| USB 摄像头 | 无 `/dev/video*` | UVC 类测试无法打开 |
| 串口 / CAN | 无 `/dev/ttyACM*`、`/dev/gimbal` | 下位机、云台、IMU、C 板类不可用 |
| ROS2 | 未找到 | `publish_test` 等 3 个未编译 |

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

输出示例：

```
物理连接 : 已发现
           - MV-CS060-10UC-PRO [2bdf:0001 bus4 dev4]
设备节点 : 不可用（容器未挂载 usbfs，或 /dev 只读）
MVS SDK  : 已安装 (/opt/MVS)
动态库   : 已注册到 ldconfig
结论: 当前无法调用相机
```

**直接调用（在相机可访问的环境下）：**

```bash
./run_test.sh camera              # 采图并显示，等价 camera_test
./run_test.sh camera detect       # 相机 + 识别器
./run_test.sh camera thread       # 相机线程
./run_test.sh camera handeye      # 手眼标定
```

脚本会先做诊断，四项全通过才真正启动；否则给出缺失项并返回非零，不会让你对着 `Not found camera!` 猜原因。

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
# 修正
LD_LIBRARY_PATH=$PWD/io/mindvision/lib/amd64:$PWD/io/hikrobot/lib/amd64:$LD_LIBRARY_PATH \
  ./build/camera_detect_test build/cpu_cfg/sentry.yaml
```

`run_test.sh` 已在启动时强制把这两个目录插到 `LD_LIBRARY_PATH` 最前面，
所以用脚本启动不会踩这个坑。`camera-check` 也会打印"实际加载"的库路径供核对。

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

挂载后重新执行 `./run_test.sh camera-check`，四项全部通过即可出图。

**权限问题（宿主机上）**

如果 `camera-check` 显示设备节点可用但 SDK 仍报 `MV_CC_EnumDevices failed: 0x80000006`（权限拒绝），添加 udev 规则：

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
| `Not found camera!` / `MV_CC_EnumDevices failed: 0x80000006` | 相机无权限或未透传 USB | 挂载 `/dev/bus/usb` |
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
