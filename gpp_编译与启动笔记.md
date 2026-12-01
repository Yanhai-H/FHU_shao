# g++ 直编与启动笔记（sp_vision_25）

> 环境实测时间：2026-12-01　机器：无 GPU / 无 /dev/bus/usb / 无 /dev/video* / 无 can0
> 结论先行：**离线测试可以完全绕开 CMake 用 g++ 编**（已实测通过）；**哨兵不可以**，卡在缺 `sp_msgs` 消息包。

---

## 0. 三条编译路径，先选对

| 方式 | 命令来源 | 适用场景 | 本机可用 |
|---|---|---|---|
| A. CMake（官方） | `cmake -S . -B build && make -C build <target>` | 正常开发、加新文件、改 CMake | ✅ |
| B. g++ 复用 build 产物 | 抄 `build/CMakeFiles/<t>.dir/link.txt` | 只改了一个 `tests/*.cpp`，想秒出结果 | ✅ 已验证 |
| C. g++ 单文件全量 | 手写全部 `-I`/`-l` | 不依赖项目库的小工具（如 `tools/camera_probe.cpp`） | ✅ 已验证 |
| D. g++ 编哨兵 | —— | —— | ❌ 缺 sp_msgs |

**方式 B 的价值**：不走 `cmake` 重新 configure。本机 `CMakeLists.txt` 把 `OpenVINO_DIR` 写死在 `/opt/intel/openvino_2024.6.0/...`（该目录不存在），虽然目前 CMake 能回落到 `/usr/lib/cmake/openvino2024.1.0`，但这条写死路径是隐患；方式 B 完全不受它影响。

---

## 1. 方式 B：g++ 复用已编译产物（推荐用于改测试文件）

### 1.1 原理

- `tools` / `auto_aim` / `auto_buff` 在 CMake 里是 **OBJECT 库**，没有 `.a`，产物散在
  `build/<模块>/CMakeFiles/<库名>.dir/**/*.o`
- `io` / `io/serial` 是真静态库：`build/io/libio.a`、`build/io/serial/libserial.a`
- `tinympc` 静态库：`build/tasks/auto_aim/planner/tinympc/libtinympcstatic.a`

所以只要「编译你那一个 .cpp + 链上现成的一堆 .o/.a」，就等于 CMake 做的事。

### 1.2 完整可复制命令（auto_aim_test，已实测出帧）

```bash
cd /home/feihu/sp_vision_25     # 必须在项目根目录

g++ -std=c++17 -O3 -DNDEBUG -DFMT_LOCALE -DFMT_SHARED \
  -I/usr/include/eigen3 -I. \
  -Iio/hikrobot/include -Iio/mindvision/include -Iio/serial/include \
  -isystem /usr/local/include/opencv4 \
  tests/auto_aim_test.cpp \
  $(find build/tools -name "*.o") \
  $(find build/tasks/auto_aim -name "*.o" -not -path "*tinympc*") \
  build/io/libio.a build/io/serial/libserial.a \
  build/tasks/auto_aim/planner/tinympc/libtinympcstatic.a \
  -L/usr/local/lib -lopencv_dnn -lopencv_highgui -lopencv_ml -lopencv_objdetect \
  -lopencv_photo -lopencv_stitching -lopencv_video -lopencv_videoio \
  -lopencv_imgcodecs -lopencv_calib3d -lopencv_features2d -lopencv_flann \
  -lopencv_imgproc -lopencv_core \
  -lfmt -lyaml-cpp -lopenvino -lpthread -lrt \
  -L/opt/MVS/lib/64 -lMvCameraControl \
  -Lio/mindvision/lib/amd64 -lMVSDK -lusb-1.0 \
  -Wl,-rpath,/opt/MVS/lib/64:/home/feihu/sp_vision_25/io/mindvision/lib/amd64:/usr/local/lib \
  -o build/aat_direct_gpp
```

产物：`build/aat_direct_gpp`（1,907,400 字节，CMake 版为 1,911,376 字节，行为一致）

```bash
./build/aat_direct_gpp --end-index=3
# [0] yolo: 70.1ms  [1] 11.6ms  [2] 10.1ms  [3] 8.5ms
```

### 1.3 三个必须知道的坑（都踩过）

**坑 1：一定要有 `-L/usr/local/lib`，且排在前面。**
否则链接器会找到系统 `/usr/lib/x86_64-linux-gnu` 下的 opencv 4.5.1，而项目编译用的是 `/usr/local` 的 opencv 4.5.0，ABI 内联命名空间不同，报一屏：

```
undefined reference to cv::dnn::dnn4_v20200908::NMSBoxes(...)
```

**坑 2：一定要加 `-Wl,-rpath`。**
`libMVSDK.so` 只在 `io/mindvision/lib/amd64` 里，不加 rpath 运行时直接
`error while loading shared libraries`。

**坑 3：产物别放 `/tmp`。**
本机 `/tmp` 是 **10MB 的 tmpfs**（`size=10240k`），1.9MB 的二进制写进去后会莫名消失，
再运行时 `timeout` 报「没有那个文件或目录」。**产物统一放 `build/` 下。**

### 1.4 换别的目标怎么改

不要自己猜链接库，直接抄官方配方：

```bash
cat build/CMakeFiles/auto_buff_test.dir/link.txt   # 看它链了哪些 .o/.a/库
cat build/CMakeFiles/auto_buff_test.dir/flags.make # 看 -D 宏和 -I 路径
```

对应关系：

| 目标 | 需要额外加的 .o 目录 | 备注 |
|---|---|---|
| `auto_aim_test` | `build/tasks/auto_aim/CMakeFiles/auto_aim.dir` | 已给全 |
| `auto_buff_test` | `build/tasks/auto_buff/CMakeFiles/auto_buff.dir` | 还需 `${CERES_LIBRARIES}` → `-lceres` |
| `detector_video_test` | 同 auto_aim | 只要识别器 |
| `planner_test_offline` | 同 auto_aim | —— |
| `camera_test` | 不需要 tasks | 只要 `libio.a` |

把 `tests/<名字>.cpp` 换掉、`-o` 换掉，其余照抄即可。

---

## 2. 方式 C：完全单文件（不依赖项目库）

适合 `tools/camera_probe.cpp` 这类只调 SDK 的探针：

```bash
cd /home/feihu/sp_vision_25
g++ -O2 -o build/camera_probe_gpp tools/camera_probe.cpp \
  -I/opt/MVS/include -L/opt/MVS/lib/64 -lMvCameraControl \
  -Wl,-rpath,/opt/MVS/lib/64

./build/camera_probe_gpp -o     # 枚举设备；-r <节点> 复位 USB
```

---

## 3. 哨兵为什么 g++ 也编不了（实测记录）

把 ROS2 humble 全部 285 个 include 目录都塞进 `-I`，再编 `src/sentry.cpp`：

```bash
g++ -fsyntax-only -std=c++17 -I. -I/usr/include/eigen3 \
    -I/usr/local/include/opencv4 $(for d in /opt/ros/humble/include/*; do [ -d "$d" ] && echo -n " -I$d"; done) \
    src/sentry.cpp
```

结果固定死在第 6 行：

```
./io/ros2/subscribe2nav.hpp:6:10: fatal error:
sp_msgs/msg/detail/autoaim_target_msg__struct.hpp: 没有那个文件或目录
```

**性质判断**：缺的不是头文件搜索路径，是**消息类型定义**。

- `rclcpp` 是库，路径对了就能用；
- `sp_msgs` 是 `.msg` 生成出来的 C++ 类型，`io::ROS2` 是 `src/sentry.cpp:45` 直接实例化的成员，
  编译器必须看到完整结构体才能算布局。包不存在 → 任何编译方式都过不去，只能改代码删掉它。

**为什么 CMake 里也编不出来**：`CMakeLists.txt:114` 的门控要求五个包全找到，
`sp_msgs_DIR: sp_msgs_DIR-NOTFOUND`，缺一个就整段 `add_executable(sentry*)` 跳过。
实测 `source /opt/ros/humble/setup.bash` 后再 configure，仍输出
`ROS2 not found, skipping ROS2-related code.`

**sp_msgs 的最小字段集**（从 `io/ros2/subscribe2nav.cpp` 用法反推）：

```
EnemyStatusMsg   { builtin_interfaces/Time timestamp; int8[] invincible_enemy_ids; }
AutoaimTargetMsg { builtin_interfaces/Time timestamp; int8[] target_ids; }
```

补齐这个外部消息包（不属于本仓库）后，sentry 才可能编出来；但运行仍需硬件，见第 6 节。

---

## 4. 启动：能跑什么、怎么跑

### 4.1 统一入口

```bash
cd /home/feihu/sp_vision_25
./run_test.sh list                 # 先看状态表
./run_test.sh auto_aim_test --end-index=50
```

`run_test.sh` 负责四件事：`cd` 到根目录、前置 `io/mindvision/lib/amd64` 到
`LD_LIBRARY_PATH`、生成 `build/cpu_cfg/*.yaml`（GPU→CPU 降级）、检查相机/串口在位。

### 4.2 本机可运行清单（实测）

| 程序 | 命令 |
|---|---|
| 自瞄（离线视频） | `./run_test.sh auto_aim_test` |
| 打符（离线视频） | `./run_test.sh auto_buff_test` |
| 识别器 | `./run_test.sh detector_video_test --end-index=50` |
| 规划器离线 | `./run_test.sh planner_test_offline` |

缺硬件不可用：所有 `camera_*`（缺 `/dev/bus/usb`）、所有 `usbcamera_*`（缺 `/dev/video*`）、
`cboard_test` / `fire_test` / `gimbal_*` / `dm_test` / `planner_test`（缺串口与 can0）。

### 4.3 直接跑二进制的两条铁律

**铁律 1：工作目录必须是项目根。** 所有 `configs/*.yaml`、`assets/*` 都是相对路径。

**铁律 2：参数写法因程序而异，写错不报错、静默跑 0 帧。**

| 程序 | config 传法 | 示例 |
|---|---|---|
| `standard` / `sentry*` / `minimum_vision_system` | **位置参数** | `./build/standard configs/standard3.yaml` |
| `camera_test` / `auto_aim_test` | 具名键 | `./build/camera_test --config-path=configs/camera.yaml` |
| 数值参数（任何程序） | 必须 `=` 连接 | `--end-index=50`（写成 `-e 50` 会被吞掉） |

### 4.4 日志

所有程序的日志落在 `logs/YYYY-MM-DD_HH-MM-SS.log`。

---

## 5. 实测记录（2026-12-01）

| 动作 | 结果 |
|---|---|
| `g++` 直编 `auto_aim_test`（方式 B） | ✅ `build/aat_direct_gpp`，跑 3 帧正常，yolo 8.5ms |
| `g++` 单文件编 `camera_probe`（方式 C） | ✅ 16544 字节，与 CMake 版同大小 |
| `g++` 直编 `sentry`（方式 D） | ❌ `sp_msgs/msg/detail/autoaim_target_msg__struct.hpp` 缺失 |
| `cmake -S . -B tmp` 全新 configure | ✅ 通过（OpenVINO 回落到 2024.1.0） |
| `source /opt/ros/humble` 后再 configure | ⚠️ 仍跳过 ROS2 分支（缺 sp_msgs） |
| `./build/standard build/cpu_cfg/standard3.yaml` | ⚠️ 卡在 `[Cboard] Waiting for q...` + 刷 `SocketCAN::open() failed` |
| `./run_test.sh list` | ✅ 4 个可运行，其余缺硬件 |

---

## 6. 哨兵要真正跑起来，缺什么

启动顺序是 **`io::ROS2` → `io::CBoard`（阻塞等第一帧 IMU）→ `io::Camera` → 主循环**，
所以没有下位机数据，程序永远进不了主循环（`standard` 的实测现象就证明了这点）。

| 缺项 | 具体 |
|---|---|
| 消息包 | `sp_msgs`（ROS2 包，含 `EnemyStatusMsg` / `AutoaimTargetMsg`） |
| ROS2 | `/opt/ros/humble` 已装但需 `source` |
| 前相机 | `configs/sentry.yaml`（hikrobot，`2bdf:0001`） |
| 后相机 | **硬编码** `configs/camera.yaml` |
| 全向相机 | `/dev/video0`、`/dev/video2`（`sentry_multithread` 要 4 路：0/2/4/6） |
| 下位机 | SocketCAN `can0`（不是串口！`io/socketcan.hpp`） |
| 推理 | `sentry.yaml` 是 `device: GPU` → 用 `build/cpu_cfg/sentry.yaml` |

真机上的启动姿势：

```bash
source /opt/ros/humble/setup.bash
source <sp_msgs 工作空间>/install/setup.bash
cd ~/sp_vision_25
cmake -S . -B build && make -C build sentry -j$(nproc)
sudo ip link set can0 up type can bitrate 1000000
./build/sentry configs/sentry.yaml
```

四个版本差异：

- `sentry` — 标准，全向感知 + decider
- `sentry_debug` — 同 sentry，额外启用 `get_auto_aim_target()` 接导航指定目标
- `sentry_bp` — 精简，无 UVC、无全向感知
- `sentry_multithread` — 多线程，4 路 UVC

---

## 7. 报错速查

| 报错 | 原因 | 处理 |
|---|---|---|
| `undefined reference to cv::dnn::dnn4_v20200908::...` | 链到了系统 opencv 4.5.1 | 加 `-L/usr/local/lib` 并前置 |
| `无法运行命令 ... 没有那个文件或目录`（文件明明在） | 产物写在 `/tmp`（10MB tmpfs）被丢弃 | 产物放 `build/` |
| `error while loading shared libraries: libMVSDK.so` | 没加 rpath | `-Wl,-rpath,<库目录>` 或 `export LD_LIBRARY_PATH` |
| `sp_msgs/... no such file` | 缺外部消息包 | 见第 3 节 |
| `SocketCAN::open() failed: Error getting interface index!` | 没有 can0 | 真机 `ip link set can0 up` |
| `[Cboard] Waiting for q...` 卡住 | 等下位机第一帧 IMU | 接 C 板 / 起 CAN |
| `ROS2 not found, skipping` | 缺 sp_msgs 等五包之一 | 同上 |
| 静默退出、日志 0 行 | 参数写成 `-e 50` | 改 `--end-index=50` |
| `YAML::BadFile` | 工作目录不对 | 回项目根目录 |
| `[GPU] Can't get PERFORMANCE_HINT` | 无核显 | 用 `build/cpu_cfg/*.yaml` |
