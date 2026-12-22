# check/ 硬件自检工具

用于在真机上快速验证串口链路与云台/发射机构响应的两个独立小程序，走的是 `io::Gimbal` 新的串口协议（上行 47B（含 MCU timestamp_us） `'S','P'`，下行 29B `'S','P'` 云台帧），与 `sentry_noros` / 自瞄主程序的云台下行链路一致，不依赖相机、YOLO 和 ROS2。

## 目录结构

```
check/
├── fire_test.cpp             // 开火测试程序
├── gimbal_response_test.cpp  // 云台响应测试程序
├── img_tools.hpp             // 图像处理工具（声明）
├── logger.hpp                // 日志记录器（声明）
├── math_tools.hpp            // 数学工具（声明）
├── plotter.hpp               // 曲线图绘制工具（声明）
├── CMakeLists.txt            // 构建定义
└── README.md
```

> 四个 `.hpp` 与 `tools/` 下同名头文件内容一致，实现仍由 `tools` 库提供（CMake 中链接 `tools`）。放在这里是为了让 `check/` 目录单独看时接口一目了然。

## 构建

> 注意：项目根 `build/` 曾以 `SP_ENABLE_ROS2=ON` 配置过，而本机 `/usr/bin/python3` 缺少 `ament_package`，重新 configure 会在 `find_package(ament_cmake)` 失败。编译 `check/` 建议用独立构建目录并关闭 ROS：

```bash
cd /home/feihu/sp_vision_25
cmake -S . -B build_check -DSP_ENABLE_ROS2=OFF -DSP_ENABLE_MINDVISION=OFF
cmake --build build_check --target check_fire_test check_gimbal_response_test -j4
```

产物：

```
build_check/check/check_fire_test
build_check/check/check_gimbal_response_test
```

如果 `build/` 的 ROS 环境正常，也可以直接 `make -C build check_fire_test check_gimbal_response_test -j4`（根 `CMakeLists.txt` 已经 `add_subdirectory(check)`）。目标名带 `check_` 前缀，避免与 `tests/` 下的旧版 `fire_test`、`gimbal_response_test`（使用 `io::CBoard`）重名。

## 运行前提

- **必须在 `sp_vision_25` 根目录执行**：程序会读写相对的 `logs/` 目录（`tools::logger`）。
- 传入的 yaml 必须包含 `com_port`（例如 `/dev/gimbal`）和正确的串口配置。
- `io::Gimbal` 构造函数会阻塞等待下位机发来第一帧 47B 上行数据（含 MCU timestamp_us）；下位机未上电或串口不对时会一直停在这里。
- 两个程序退出前都会连发几帧 `mode=0`（不控制），但运行前仍应确认发射方向安全。

## 1. 开火测试 `check_fire_test`

**目的**：验证「视觉 → 下位机 → 发射机构」开火链路是否通畅。

**做法**：以约 100Hz 下发 29B 云台帧保持当前位置；每个周期先在 `mode=1`（控云台不开火）停留，再在开火窗口切到 `mode=2`（控云台且开火）`--fire-ms` 毫秒；同时读取上行帧里的 `bullet_count`（子弹累计发送次数），按周期统计增量。

```bash
./build_check/check/check_fire_test configs/sentry.yaml \
    --period=1.0 --fire-ms=100 --bursts=10
```

| 参数 | 默认 | 说明 |
|---|---|---|
| `config-path`（位置参数） | 必填 | yaml 配置路径（需含 `com_port`） |
| `--period` | `1.0` | 两次开火之间的间隔（秒），最小 0.05 |
| `--fire-ms` | `100` | 每次开火持续时间（毫秒），钳制在 `1ms ~ period` |
| `--bursts` | `10` | 开火次数；`0` 表示无限循环到 Ctrl+C |

**输出**：

- 控制台：每个 burst 的开火 ON/OFF 日志与本窗口 `bullet_count` 增量；结束时打印总 burst 数、累计增量、平均每 burst 发弹数。若全程 `bullet_count` 为 0 会给出 warning，提示检查电控 `mode=2` 解析、发射机构供电、弹丸与摩擦轮。
- Plotter（UDP `127.0.0.1:9870`）：`t`、`shoot`(0/1)、`bullet_count`、`bullet_speed`。

**判读**：`bullet_count` 随开火窗口增长说明链路通了；不动则按 warning 提示逐项排查。

## 2. 云台响应测试 `check_gimbal_response_test`

**目的**：给云台下已知轨迹，对比上行实际姿态，评估跟随误差、滞后和幅值衰减。

**做法**：先记录当前姿态作为中心点（避免上电瞬间大角度甩动）；按固定频率下发 29B 云台帧（`mode=1`，不开火），指令位置 = 中心 + `amp × wave(t)`，速度/加速度填 0；同时把 `gimbal.state()` 的 yaw/pitch 与指令一起记录。结束后对稳定段（跳过 `--settle` 秒）统计指标。

```bash
# yaw 轴正弦跟踪
./build_check/check/check_gimbal_response_test configs/sentry.yaml \
    --axis=yaw --mode=sine --amp=5 --period=4 --duration=12

# pitch 轴阶跃响应
./build_check/check/check_gimbal_response_test configs/sentry.yaml \
    --axis=pitch --mode=step --amp=8 --duration=10
```

| 参数 | 默认 | 说明 |
|---|---|---|
| `config-path`（位置参数） | 必填 | yaml 配置路径（需含 `com_port`） |
| `--mode, -m` | `sine` | `sine`（正弦）或 `step`（半周期 ±amp 方波阶跃） |
| `--axis, -a` | `yaw` | `yaw` / `pitch` / `both`（both 时两轴叠加同一偏置） |
| `--amp` | `5.0` | 摆幅（度） |
| `--period` | `4.0` | 正弦周期或阶跃半周期（秒），最小 0.2 |
| `--duration` | `12.0` | 测试时长（秒）；`0` 表示一直跑到 Ctrl+C |
| `--rate` | `100.0` | 指令下发频率（Hz），钳制在 10~500 |
| `--settle` | `2.0` | 统计时忽略的起始时间（秒） |

**输出**：

- 控制台：每个测试轴的稳定段样本数、RMS 跟踪误差、平均绝对误差、最大绝对误差、最佳延迟（0~500ms 搜索使 RMSE 最小的对齐量，单位 ms）、对齐后 RMS、幅值比（实测幅度/指令幅度）。
- Plotter（UDP `127.0.0.1:9870`）：`t`、`cmd_yaw`、`gimbal_yaw`、`cmd_pitch`、`gimbal_pitch`、`err_yaw`、`err_pitch`，全部单位度。可用 PlotJuggler 的 UDP 输入或 `tools/plotter_bridge.py` 接。

**判读**：

- RMS / 最大误差反映跟随精度；
- 最佳延迟反映云台响应滞后（注意上行 47B（含 MCU timestamp_us） 帧约 10Hz 更新，`state()` 在 100Hz 采样里是阶梯重复值，延迟分辨率约 100ms 量级）；
- 幅值比接近 1 说明没有明显衰减，明显小于 1 说明 PID 增益偏低或限速/摩擦偏大。

## 常见问题

| 现象 | 可能原因 |
|---|---|
| 程序卡在「等待下位机上行帧...」 | 下位机未上电、`com_port` 不对、非 root 无 `/dev/gimbal` 权限 |
| `check_fire_test` 全程 `bullet_count` 不变 | 电控未解析 `mode=2`、发射机构供电/保险、弹丸不足、摩擦轮未就绪 |
| 云台完全不动 | 串口下行写失败（看 warning）、下位机 `mode=1` 未生效、云台电机未使能 |
| 延迟估计约 100ms 且跳动 | 上行帧本身 10Hz 更新，属正常量化误差；可用 `--rate` 提高采样但不改变 47B 帧率 |
| Plotter 没曲线 | 没有 UDP 监听端（9870 端口），或未在 Foxglove/PlotJuggler 里配置对应输入 |
