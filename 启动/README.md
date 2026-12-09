# sp_vision_25 启动笔记：功能层（tasks）与应用层（src）

> 项目根：`/home/feihu/sp_vision_25`
> 笔记与脚本位于 `启动/`，所有路径都以项目根为基准
> 结论先行：**功能层是库，没有 main，不能"运行"；应用层才是进程。想验证功能层，只能用应用层或 tests 里的程序去驱动它。**
> 要和电控对接，看 [`联调.md`](联调.md)（接口字节表、单位/符号约定、三段式联调流程）与 `link_check.py`。

---

## 0. 三条命令上手

```bash
cd /home/feihu/sp_vision_25
./启动/run.sh check                              # 这台机器能跑到哪一步
./启动/run.sh list                               # 有哪些程序、缺什么
./启动/run.sh task auto_aim_test --end-index=50   # 无需硬件，离线跑功能层全链路
```

真机（相机 + 下位机都在）时：

```bash
./启动/run.sh app standard                        # CAN 步兵自瞄
./启动/run.sh app auto_aim_debug_mpc              # 串口版，带重投影窗口和曲线
```

---

## 1. 四层结构与依赖方向

readme 3.4 讲的"视觉框架"，落到 CMake 上就是四个 target：

| 层 | 目录 | CMake 产物 | 有 main？ | 依赖方向 |
|---|---|---|---|---|
| 工具层 | `tools/` | `libtools` | 否 | 最底层，被所有层引用 |
| IO 层 | `io/` | `libio.a`（静态库） | 否 | 依赖 tools |
| 功能层 | `tasks/auto_aim`、`tasks/auto_buff`、`tasks/omniperception` | `auto_aim` / `auto_buff` / `omniperception`，都是 **OBJECT 库** | **否** | 依赖 io、tools、OpenVINO |
| 应用层 | `src/` | 9 个可执行文件 | **是** | 链接上面前三层 |

关键在 `tasks/auto_aim/CMakeLists.txt`：

```cmake
add_library(auto_aim OBJECT armor.cpp classifier.cpp detector.cpp solver.cpp ...)
target_link_libraries(auto_aim io openvino::runtime tinympcstatic)
```

`OBJECT` 库不产出 `.a`/`.so`，只是把 `.o` 攒着，等 `src/*.cpp` 链接时直接塞进去。
所以**"运行功能层"在工程上不存在**——它只能被某个 main 调用，main 决定调用顺序、线程模型和退出条件。

---

## 2. 功能层：三个功能组，各自干什么

### 2.1 `tasks/auto_aim`（自瞄，14 个模块）

| 文件 | 类 | 职责 | 输入 → 输出 |
|---|---|---|---|
| `yolo.cpp`+`yolos/` | `YOLO` | 神经网络四点检测，`yolov5/yolov8/yolo11` 三选一 | 图像 → `list<Armor>` |
| `detector.cpp` | `Detector` | 传统灯条+装甲板检测（`use_traditional`） | 图像 → `list<Armor>` |
| `classifier.cpp` | `Classifier` | 装甲板数字分类（tiny_resnet.onnx） | 装甲板图 → 编号 |
| `solver.cpp` | `Solver` | PnP 解算 + 手眼变换 + 重投影 | `Armor` + 四元数 → 世界坐标 `xyz+yaw` |
| `tracker.cpp` `target.cpp` | `Tracker` / `Target` | 整车 EKF（中心、速度、w、各板半径与高度差） | `list<Armor>` → `Target` |
| `aimer.cpp` `shooter.cpp` | `Aimer` / `Shooter` | **传统决策**：分段（平移/低速/高速），分别算瞄准角与开火 | `Target` → `io::Command` |
| `planner/planner.cpp` | `Planner` | **轨迹规划决策**（TinyMPC 求解，含提前减速、提前开火） | `Target`+弹速 → `Plan`（角/角速度/角加速度/fire） |
| `multithread/` | `MultiThreadDetector` `CommandGener` | 检测流水线 + 500Hz 独立发指令线程 | 图像 → 异步指令 |
| `voter.cpp` `tuning.cpp` | `Voter` / `Tuning` | 多模型投票、在线调参 | — |

**两套决策器不能混用**：`Aimer+Shooter` 吃 old-school 配置段（`first_tolerance` 等），
`Planner` 吃 `fire_thresh / max_yaw_acc / Q_yaw ...`，缺键直接在构造函数抛 `[YAML] xxx not found!`。

### 2.2 `tasks/auto_buff`（打符）

`buff_detector`（内含 `YOLO11_BUFF`，读 `model`）→ `buff_solver`（Ceres 拟合）→ `buff_target`/`buff_predict` → `buff_aimer`（读 `fire_gap_time`、`predict_time`）。

### 2.3 `tasks/omniperception`（全向感知）

`perceptron` → `decider`，只有 `src/sentry*.cpp` 用，而哨兵需要 ROS2 + `sp_msgs`，
**本机没编出来**（`build/` 里没有 `sentry` 系列）。

---

## 3. 应用层：9 个 main 的差别只有三件事

1. 用哪套下位机通信（`io::CBoard` 走 CAN / `io::Gimbal` 走 MicroUSB 虚拟串口）
2. 用哪套决策器（`Aimer+Shooter` / `Planner`）
3. 是否开调试输出（`plotter.plot()` 只有 `*_debug` 版调用）

| 程序 | 通信 | 决策 | 默认配置 | 用途 |
|---|---|---|---|---|
| `standard` | CBoard/CAN | Aimer+Shooter | `standard3.yaml` | 步兵自瞄主力 |
| `mt_standard` | CBoard/CAN | Aimer+Shooter（多线程） | `standard3.yaml` | 检测与发指令分线程 |
| `mt_auto_aim_debug` | CBoard/CAN | Aimer+Shooter（多线程） | `sentry.yaml` | **plot 字段最全**，调试首选 |
| `auto_buff_debug` | CBoard/CAN | Buff_Aimer | `standard3.yaml` | 打符调试 |
| `standard_mpc` | Gimbal/串口 | Planner | `standard3.yaml` | 串口版步兵，含打符分支 |
| `auto_aim_debug_mpc` | Gimbal/串口 | Planner | `standard3.yaml` | 串口版调试，带重投影窗口 |
| `auto_buff_debug_mpc` | Gimbal/串口 | Buff_Aimer | `standard3.yaml` | 串口版打符 |
| `uav` / `uav_debug` | CBoard/CAN | Aimer+Shooter | `uav.yaml` | 无人机（额外用 `ft_angle`） |
| `sentry*`（4 个） | CBoard/CAN + ROS | Aimer/Decider | `sentry.yaml` | **未编译**，需 ROS2 + `sp_msgs` |

模式切换由下位机决定，不在代码里：CAN 系的 `cboard.mode`（`idle/auto_aim/small_buff/big_buff/outpost`），
串口系的 `gimbal.mode()`（`IDLE/AUTO_AIM/SMALL_BUFF/BIG_BUFF`）。上位机只是被动跟着切。

---

## 4. 怎么运行

### 4.1 编译

```bash
./启动/run.sh build                    # 全量（首次会先 cmake -B build）
./启动/run.sh build auto_aim_debug_mpc # 只编一个，改代码后最常用
```

裸命令等价于 `cmake -B build && make -C build <target> -j$(nproc)`。
产物在 `build/` 下，名字与源文件同名。

#### 相机后端：默认只编海康

| 选项 | 默认 | 作用 |
|---|---|---|
| `SP_ENABLE_MINDVISION` | `OFF` | 是否编迈德威视(MindVision)后端。关掉后二进制 `DT_NEEDED` 里没有 `libMVSDK.so` |
| `SP_ENABLE_ROS2` | `OFF` | 是否编 `sentry*` 等 ROS 版程序。本机 `ament_cmake` 缺 python 模块，开了会 configure 失败 |

```bash
cmake -S . -B build -DSP_ENABLE_MINDVISION=ON    # 需要迈德威视相机时
```

**为什么要默认关掉迈德威视**：本机装过大华 MVviewer，它的 SDK 与本项目的迈德威视库
**完全同名**（都叫 `libMVSDK.so`），却没有 `CameraSetAeState`。大华还把自己注册进了
`/etc/ld.so.conf.d`、往 `/usr/lib` 放软链、往 `~/.bashrc` 写 `LD_LIBRARY_PATH`，
于是任何依赖 `libMVSDK.so` 的程序都会加载到错的那份，运行时崩：

```
symbol lookup error: ... undefined symbol: CameraSetAeState
```

关掉迈德威视 = 二进制根本不需要这个库 = 冲突从根上消失，比"抢加载顺序"稳。

海康这边改为链接**系统安装**的 `/opt/MVS/lib/64/libMvCameraControl.so`：
仓库内 `io/hikrobot/lib/amd64` 只有那一个 `.so`（md5 与系统版一致），缺传输层
`libMvUsb3vTL.so`，单独用会让 `MV_CC_EnumDevices` 永远返回 `0x80000006`。

想把系统里的大华痕迹也清干净（可选，但要 root）：

```bash
sudo bash 启动/kill_dahua.sh --check   # 只体检
sudo bash 启动/kill_dahua.sh           # 清理并备份到 /var/backups/dahua-pollution/
sudo bash 启动/kill_dahua.sh --restore # 反悔
```

不清理也能正常跑（工程已不依赖它），但大华目录里那份 ffmpeg 会顶掉 OpenCV 自己的，
解码路径变得不可预期。

### 4.2 应用层：配置必须**裸传**（实测踩坑）

`src/*.cpp` 的参数表是这样写的：

```cpp
const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{@config-path   | configs/sentry.yaml | 位置参数，yaml配置文件路径 }";
auto config_path = cli.get<std::string>(0);   // 取第 0 个位置参数
```

`@` 表示位置参数，取值靠 `get(0)`。**用 `--config-path=` 传进去是无效的**——它被当成具名参数，
位置参数仍然取默认值，程序不会报错，而是拿默认配置跑：

```bash
# 实测：以为在用 standard3，其实在用默认的 sentry.yaml
$ ./build/auto_aim_debug_mpc --config-path=build/cpu_cfg/standard3.yaml
[error] [YAML] com_port not found!          # sentry.yaml 没有 com_port

# 正确：裸传
$ ./build/auto_aim_debug_mpc build/cpu_cfg/standard3.yaml
[error] [Gimbal] Failed to open serial: IO Exception (2): No such file or directory
                                             # 这次才对：进到了串口初始化，本机没有 /dev/gimbal
```

而 `tests/` 里的程序刚好相反：`auto_aim_test`、`camera_test` 等的 `config-path` 是**具名**参数，
必须写 `--config-path=xxx`。两种风格并存，`run.sh` 已按程序分别拼好。

**参数写法总表**

| 场景 | 写法 | 例 |
|---|---|---|
| `src/*.cpp` 的配置 | 裸传位置参数 | `./build/standard build/cpu_cfg/standard3.yaml` |
| `tests/*` 的具名配置 | `--config-path=值` | `./build/auto_aim_test --config-path=configs/demo.yaml` |
| 其它选项 | `--长名=值` | `--end-index=50`、`--d=4.0` |
| 开关 | `--长名` 或 `-短名` | `-d`、`-f`、`-t` |

短选项加空格（`-e 20`）会被解析器吞掉，表现为"跑 0 帧、无报错退出"。

### 4.3 功能层：用哪个程序驱动

功能组没有 main，验证时找对应的"驱动器"：

| 想验证的功能组 | 驱动程序 | 命令 |
|---|---|---|
| 识别器（YOLO/传统） | `detector_video_test` | `task detector_video_test --end-index=50` |
| 识别 + 解算 + 跟踪 + 决策 全链路 | `auto_aim_test` | `task auto_aim_test --end-index=100` |
| 只要决策/规划（不碰图形） | `planner_test_offline` | `task planner_test_offline --d=4 --w=8` |
| 打符链路 | `auto_buff_test` | `task auto_buff_test --end-index=50` |
| 相机线程 | `camera_thread_test` | `task camera_thread_test` |
| 规划器实车闭环 | `planner_test` | `task planner_test`（需串口） |

`auto_aim_test` 就是"功能层串起来"的标准范例：读 `assets/demo/demo.avi` + 同名 `.txt`（时间戳/四元数），
构造 `YOLO → Solver → Tracker → Aimer`，逐帧打印 `yolo/tracker/aimer` 耗时。
不需要相机、不需要下位机，是学习功能层最好的入口。

### 4.4 本机现在能跑到哪一步（实测）

| 能力 | 状态 | 依据 |
|---|---|---|
| 编译全部应用层 | 可以 | `build/` 里 9 个可执行都在 |
| 离线跑功能层 | 可以 | `auto_aim_test` CPU 推理约 9~12 ms/帧 |
| 打开工业相机 | **不行** | `/dev/bus/usb` 未映射，`camera_probe` 返回 `0x80000006 MV_E_RESOURCE` |
| CAN 通信 | **不行** | 无 `can0`，程序每 100ms 刷 `SocketCAN::open() failed` |
| 串口云台 | **不行** | 无 `/dev/gimbal`，`[Gimbal] ... exit(1)` |
| ROS2 哨兵 | **不行** | 缺 `sp_msgs`，CMake 静默跳过 |

所以本机只能做：**编译 + 离线功能层 + 配置体检**。应用层要真跑，得在机器人小电脑上，
或至少把相机 `/dev/bus/usb` 和 USB2CAN 透传进来。

---

## 5. 配置：两套配置不能混用

| 功能组 | 必需键 |
|---|---|
| 相机 | `camera_name`、`exposure_ms`、`vid_pid`，`hikrobot` 还需 `gain`，`mindvision` 还需 `gamma` |
| CBoard（CAN） | `quaternion_canid`、`bullet_speed_canid`、`send_canid`、`can_interface` |
| Gimbal（串口） | `com_port` |
| 识别 | `yolo_name`、`device`、`threshold`、`min_confidence`、`use_roi`、`roi.*`、`<yolo>_model_path`，`yolov5` 还需 `use_traditional` |
| 解算 | `R_gimbal2imubody`、`R_camera2gimbal`、`t_camera2gimbal`、`camera_matrix`、`distort_coeffs` |
| 跟踪 | `enemy_color`、`min_detect_count`、`max_temp_lost_count`、`outpost_max_temp_lost_count` |
| 传统决策 | `yaw_offset`、`pitch_offset`、`comming_angle`、`leaving_angle`、`high/low_speed_delay_time`、`decision_speed`、`first/second_tolerance`、`judge_distance`、`auto_fire` |
| 规划决策 | 上面 6 个 + `fire_thresh`、`max_yaw_acc`、`Q_yaw`、`R_yaw`、`max_pitch_acc`、`Q_pitch`、`R_pitch` |
| 打符 | `model`、`fire_gap_time`、`predict_time`、`yaw_offset`、`pitch_offset` |

三个坑：

1. **`sentry.yaml` 是 CBoard 时代的老配置**，没有 `com_port`、没有 `planner` 段。
   跑任何 `*_mpc` 程序都要改用 `standard3.yaml`，否则死在 `[YAML] com_port not found!`。
   （`mt_auto_aim_debug` 是 CAN 版，用 `sentry.yaml` 没问题。）
2. **`device: GPU` 在本机必崩**（无 `/dev/dri`），启动器会自动把配置降级成 `device: CPU`
   并写到 `build/cpu_cfg/`，所以传配置时统一传 `build/cpu_cfg/x.yaml`。
3. **`build/cpu_cfg/` 会过期**：`configs/` 加了新键但 `cpu_cfg/` 还是旧副本，就会报莫名其妙的缺键。
   启动器每次运行前都重新生成，手工跑时要自己 `./启动/run.sh check` 看一眼。

配置体检可以单独跑：

```bash
./启动/check_config.py --program=auto_aim_debug_mpc --config=build/cpu_cfg/sentry.yaml
# [!!] 配置缺 8 个必需键（.../sentry.yaml）:
#      - com_port
#      - fire_thresh
#      ...
```

---

## 6. 真机启动顺序（照这个顺序排，能省一半时间）

```bash
# 1. CAN 接口（USB2CAN 插上后才有 can0；bitrate 必须和下位机一致）
sudo ip link set can0 down
sudo ip link set can0 up type can bitrate 1000000
ip -br link show type can

# 2. 虚拟串口云台（串口版才需要）
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/gimbal
stty -F /dev/gimbal -a | grep -o 'speed [0-9]*'   # 波特率必须与下位机一致，实测为准

# 3. 相机
./run_test.sh camera-check        # 或 ./启动/run.sh check

# 4. 起程序（模式由下位机切到"自瞄"档才真正动）
./启动/run.sh app standard

# 5. 看曲线（可选，另开终端）
./foxglove.sh                     # 9870 UDP -> plotter_bridge -> foxglove 8765
```

第 4 步之前如果 `check` 里相机/CAN 任一项是红的，程序一定跑不起来，
只是症状不同：相机红 = `Not found camera!` 刷屏；CAN 红 = 卡在 `[Cboard] Waiting for q...`。

---

## 7. 报错速查（都是本机实测文本）

| 现象 | 真实原因 | 处理 |
|---|---|---|
| 启动后立刻正常退出、无任何输出 | 配置没传成位置参数，`config_path.empty()` 打印 usage 就 return | 裸传配置路径 |
| `[YAML] com_port not found!` | 用了 CAN 老配置（sentry.yaml）跑串口程序；或 `--config-path=` 没生效退回默认 | 换 `standard3.yaml`，裸传 |
| `[Gimbal] Failed to open serial: IO Exception (2)` | `/dev/gimbal` 不存在 | 插下位机 / 修 udev / 改 `com_port` |
| 卡住不动，日志停在 `[Cboard] Waiting for q...` | 收不到四元数帧：CAN 没 up、bitrate 不符、`quaternion_canid` 对不上（sentry=0x01，standard3=0x100） | 对配置、对 bitrate |
| 每 100ms 一条 `SocketCAN::open() failed: Error getting interface index!` | 没有 can 接口，守护线程在重试 | `ip link set can0 up` |
| `Not found camera!` + `Unable to open usb!` | 相机节点没映射或被人占用 | `/dev/bus/usb` 透传；`pkill -9 -f build/camera_` |
| `MV_CC_EnumDevices failed: 0x80000006` | `MV_E_RESOURCE`，拿不到 USB 资源（不是权限） | 见上；`camera_probe` 可逐项定位 |
| `[GPU] Can't get PERFORMANCE_HINT property` | 配置 `device: GPU` 但无核显 | 用 `build/cpu_cfg/*.yaml` |
| `YAML::BadFile` | 配置路径相对错了（不在项目根运行） | `cd /home/feihu/sp_vision_25` |
| 有窗口程序报 `cannot open display` | 没有 `DISPLAY` | 本地跑或 `ssh -X` |

---

## 8. `启动/` 里有什么

| 文件 | 作用 |
|---|---|
| `README.md` | 本笔记 |
| `run.sh` | 统一启动器：`list / check / build / app / task` |
| `env_check.sh` | 环境自检：硬件、构建、配置同步、依赖，给出"能跑到哪一步" |
| `check_config.py` | 按程序检查 yaml 必需键，缺什么列什么并给替换建议 |

`run.sh` 的行为约定：

- 自动 `cd` 到项目根（配置与素材是相对路径）
- 每次启动前刷新 `build/cpu_cfg/`（无 GPU 时自动 `device: CPU`）
- 应用层裸传配置，功能层按程序分别用裸传或 `--config-path=`
- **缺硬件/缺配置键默认拒绝启动**（退出码 2），避免"看起来在跑其实永远收不到帧"
- `--force` 可绕过预检；`--` 之后的参数原样透传

退出码：`0` 正常 / `2` 预检未通过 / 其它为程序自身返回值。
