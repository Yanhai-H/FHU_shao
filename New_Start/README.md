# New_Start

按功能拆分的启动脚本集合。每个功能一个独立目录，互不干扰；公共逻辑只写一份，放在 `common/`。

```
New_Start/
├── common/
│   └── env.sh                    # 公共：路径锚定、日志、找串口、查占用、起停进程
│
├── 01_serial_foxglove/           # 功能1：串口 → ROS2 → Foxglove（需要 ROS）
│   ├── start.sh                  #   一键起全链路
│   ├── probe.sh                  #   只检测串口 + 扫波特率
│   ├── check.sh                  #   自检 8 项
│   ├── stop.sh                   #   清理残留
│   ├── layout.json               #   9 面板布局
│   └── logs/
│
├── 02_serial_noros/              # 功能2：串口 → Foxglove（不需要 ROS）
│   ├── start.sh                  #   一键起（只起一个 python 进程）
│   ├── foxglove_nows.py          #   自己实现 Foxglove WebSocket 协议
│   ├── check.sh                  #   自检 6 项
│   ├── stop.sh
│   └── layout.json               #   9 面板布局
│
├── 03_cpp_real/                  # 功能3：启动 C++ 真车 + 可视化（不需要 ROS）
│   ├── start.sh                  #   两种模式：体检通过才启动 / --force 强行启动
│   ├── check.sh                  #   9 段体检，逐项说明缺什么、后果是什么
│   ├── gen_config.py             #   生成运行配置（补 com_port、借缺失键、GPU→CPU）
│   ├── foxglove_cpp.py           #   plotter UDP 9870 + 串口旁路 + X11 抓图 → WebSocket
│   ├── gimbal_tap.py             #   可选：pty 串口旁路（看 mode/CRC/弹速）
│   ├── make_layouts.py           #   生成下面三个布局
│   ├── stop.sh
│   ├── layout_1_camera.json      #   布局1：相机接口与调试参数
│   ├── layout_2_gimbal.json      #   布局2：MicroUSB 双向通信
│   ├── layout_3_vision.json      #   布局3：图像 + 识别/预测/卡尔曼
│   └── README.md                 #   详细说明（含 8 个真实坑）
│
├── 04_serial_io/                 # 功能4：串口收发台（收 + 主动下发）
│   ├── start.sh                  #   一键起（可 --read-only / --selftest）
│   ├── serial_io.py              #   独占串口收发 + Foxglove WebSocket（49 通道）
│   ├── proto.py                  #   上行 43 字节解析 / 下行 29 字节封装 / 6 项自检
│   ├── tx.py                     #   命令行下发（UDP 或 --direct 直连）
│   ├── io_check.py               #   终端体检：只读 / --tx-test 双向 / --scan 扫速率
│   ├── make_layout.py            #   生成布局1/2
│   ├── make_layout_all.py        #   由布局1 生成全量版（49 通道全覆盖）
│   ├── check.sh                  #   8 段自检
│   ├── stop.sh
│   ├── layout_1_link.json        #   布局1：链路体检（收得到吗）
│   ├── layout_1_link_all.json    #   布局3：全量（49 通道 + 43 字节整帧报文）
│   ├── layout_2_loop.json        #   布局2：收发闭环（指令角 vs 实际角）
│   ├── 使用手册.md               #   手把手操作步骤（怎么用，先看这个）
│   └── README.md                 #   详细说明（设计取舍、协议细节）
│
└── README.md
```

---

## 两个功能的区别

```
功能1（需要 ROS2）
  /dev/gimbal ──> gimbal_live.py ──UDP:9871──> plotter_bridge.py
                                                      │ ROS2 话题 /gimbal/*
                                                      ▼
                                              foxglove_bridge :8765 ──> Foxglove
  依赖：ROS2 humble + rclpy + foxglove_bridge + 3 个进程

功能2（不需要 ROS）
  /dev/gimbal ──> foxglove_nows.py ──自己讲 Foxglove WebSocket 协议──> Foxglove
  依赖：只有 python3 标准库 + 1 个进程
```

| | 功能1 | 功能2 |
|---|---|---|
| 要装 ROS2 | 是 | **否** |
| 进程数 | 3（live + 桥 + bridge） | **1** |
| 中间端口 | UDP 9871 | 无 |
| 数据延迟 | 多两跳 | 少两跳 |
| 能否给别的 ROS 节点用 | 能（话题都在） | 不能 |
| 布局是否通用 | `layout.json`（含 RawMessages） | `layout.json`（纯 Plot/Indicator） |
| 适合 | 已经在 ROS 生态里、要继续接算法节点 | 只想看串口数据、机器上没装 ROS |

**两者的串口行为完全一致：只读，一个字节都不往下位机写。**

---

## 功能2：串口 → Foxglove（无 ROS）

### 为什么可以不用 ROS

`foxglove_bridge` 干的事就是「Foxglove WebSocket 协议 ⇄ ROS2 话题」的翻译。协议本身很薄：

```
握手    HTTP Upgrade + Sec-WebSocket-Accept + 子协议 foxglove.websocket.v1
服务端发 {"op":"serverInfo", "capabilities":["time"], "supportedEncodings":["json"]}
        {"op":"advertise","channels":[{"id":1,"topic":"/gimbal/g_yaw_deg","encoding":"json",...}]}
        binary 帧: 0x01 | subId(u32LE) | timestamp(u64LE 纳秒) | {"data": 12.3}
客户端发 {"op":"subscribe","subscriptions":[{"id":1,"channelId":5}]}
```

所以直接讲这门语言就行，不需要中间的任何一层。`foxglove_nows.py` 用标准库
（`socket` / `select` / `struct` / `hashlib` / `base64`）手写了握手、帧编解码和这套消息语义。

**关键设计**：payload 统一是 `{"data": 值}`，所以 Foxglove 里写路径 `/gimbal/g_yaw_deg.data`
就能取到数 —— 与 ROS 版的布局写法一模一样，两套布局可以互相参考。

### 快速开始

```bash
cd ~/sp_vision_25/New_Start/02_serial_noros

./check.sh              # 6 项自检
./start.sh              # 一键启动
```

输出：

```
[ ok ] 串口: /dev/gimbal
[ ok ] python: /usr/bin/python3  (Python 3.10.12)
[ ok ] 标准库齐全（无需 ROS / rclpy / pyserial）
[ ok ] WebSocket 端口: 8765

Foxglove 连接地址: ws://127.0.0.1:8765
布局文件:         .../02_serial_noros/layout.json

[nows] 监听 /dev/gimbal @ 115200 8N1（只读，不写串口）
[nows] 频道 22 个，前缀 /gimbal/，encoding=json
[nows] 等待客户端连接 ...

[nows] + 客户端 127.0.0.1:54231（共 1 个）
[nows]   127.0.0.1 已订阅 3 路
[  12.0s] rx= 99.87Hz total=  1200 crc=   0 head=   0 | AUTO_AIM yaw= +28.11° pitch= +8.69° v=15.00
```

Foxglove 里 **Open connection → `ws://127.0.0.1:8765`**，再 **Import layout** 选 `layout.json`。
看到 `+ 客户端` 这行就说明连上了。

### 参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `--port <dev>` | 自动查找 | `/dev/gimbal` → by-id → `ttyUSB*` |
| `--baud <n>` | 0 = 自动扫 | 8 档逐试，靠 CRC 判定 |
| `--ws-port <n>` | 8765 | 被占时自动顺延到 8766 |
| `--host <addr>` | 127.0.0.1 | **远程看要改 0.0.0.0** |
| `--duration <s>` | 0 | 跑够多少秒退出 |
| `--verbose` | 关 | 每秒一行统计 |
| `--probe` | — | 只扫波特率 |
| `--selftest` | — | 合成数据，验证协议与布局（不碰串口） |

```bash
# 已知速率
./start.sh --baud 115200

# Foxglove 在另一台机器上（Windows 桌面版连 Linux 主机）
./start.sh --host 0.0.0.0
# 然后 Foxglove 里填 ws://<这台机器的IP>:8765

# 没有硬件，先确认「协议 + 布局」这条链路通不通
./start.sh --selftest
```

### 单独跑 python（不经 shell）

```bash
/usr/bin/python3 foxglove_nows.py --port /dev/gimbal --baud 115200 --verbose
```

---

## 功能3：C++ 真车 + 可视化（无 ROS）

功能1/2 看的是「下位机发给了视觉什么」，功能3 看的是「视觉算出了什么」——
它把 `build/auto_aim_debug_mpc` 按原来的方式跑起来，再读它的 `tools::Plotter`
（硬编码 UDP 127.0.0.1:9870），顺带抓 `cv::imshow("reprojection")` 的画面。

```bash
cd ~/sp_vision_25/New_Start/03_cpp_real
./start.sh            # 方式1：体检通过才启动
./start.sh --force    # 方式2：缺什么也启动，先打印缺失清单与后果
./start.sh -c standard3.yaml --tap   # 换配置 + 开串口旁路
```

三个布局：相机参数、MicroUSB 双向通信、图像 + 识别/预测/卡尔曼。
端口 9870（C++ 写死）/ 9871（旁路）/ 8765（Foxglove）。
细节与坑见 [`03_cpp_real/README.md`](03_cpp_real/README.md)。

---

## 功能4：串口收发台（收 + 主动下发）

前三个功能都不写串口：功能1/2 只读，功能3 的串口被 C++ 占着。功能4 自己握住串口，
同时验证两个方向 —— **收得到吗**、**发得通吗**。

```bash
cd ~/sp_vision_25/New_Start/04_serial_io

./start.sh                 # 收发台 + Foxglove（可下发）
./start.sh --read-only     # 只验证收得到，一个字节都不写
./start.sh --selftest      # 没硬件也能跑：模拟下位机，验证协议和布局

./io_check.py              # 另开终端：只读 2 秒给结论
./io_check.py --tx-test    # 收发双向（原地保持，不开火）
./tx.py --status           # 另开终端：问服务要收/发统计
./tx.py --mode 1 --yaw 0 --pitch 0 -t 3    # 主动下发 3 秒
```

> `io_check.py` 自己会开串口，**不能和 `start.sh` 同时跑**（会互抢字节流）。
> 服务起着的时候看统计用 `./tx.py --status`，体检阶段就单独跑 `./io_check.py`。

两个布局：`layout_1_link.json`（链路体检）、`layout_2_loop.json`（收发闭环）。
端口 8765（Foxglove）+ **9872/udp（指令口）**。
安全约定：`mode=2` 必须显式 `--fire`；停发/退出会补发一帧 `mode=0` 放行云台。

手把手步骤见 [`04_serial_io/使用手册.md`](04_serial_io/使用手册.md)，
设计取舍与协议细节见 [`04_serial_io/README.md`](04_serial_io/README.md)。

---

## 故障排查

先跑各自的 `./check.sh`，它会指出具体哪一项没过。

| 现象 | 原因 | 处理 |
|---|---|---|
| `未找到串口` | 充电线 / 没插好 / 无 udev 规则 | `lsusb \| grep 1a86`，`dmesg \| tail` |
| `无读权限` | 不在 dialout 组 | `sudo usermod -aG dialout $USER && newgrp dialout` |
| `rx` 恒 0 | 串口被 C++ 程序占着 | `./stop.sh`，再停 `standard_mpc` 之类 |
| 连接后没反应 | 端口不对 / host 是 127.0.0.1 但远端连 | 看终端打印的实际地址；远程用 `--host 0.0.0.0` |
| 面板全 `NO DATA` | 布局字段与脚本不一致 | `./check.sh` 会逐字段比对 |
| `import rclpy` 失败 | 功能1 的 `python3` 指向 3.13 | 脚本已硬编码 `/usr/bin/python3` |
| 有字节但无合法帧 | 波特率不对 | 功能4：`./io_check.py --scan` 试 8 档 |
| `tx_total` 涨但云台不动 | 字节发了，下位机没接受 | 单位/符号不对；看 `rx_yaw_raw` 判断它期望什么 |

**串口独占**：两套功能、以及 C++ 主程序（`standard_mpc` / `auto_aim_debug_mpc` / `gimbal_test`），
任意两个同时打开同一个串口都会把字节流瓜分，双方都收不全。

---

## 新增功能5 及以后的约定

1. 新建目录 `0N_<功能名>/`，编号递增。
2. 脚本开头固定：

   ```bash
   set -uo pipefail
   HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
   source "$HERE/../common/env.sh"
   ```

   `env.sh` 提供 `find_serial` / `serial_holders` / `port_in_use_udp|tcp` /
   `find_free_udp|tcp` / `spawn_bg` / `kill_pidf` / `nows_pids` / `ok` `warn` `err` `die`。

3. 每个功能自带 `start.sh` / `check.sh` / `stop.sh`，命名保持一致；
   只有单个布局时叫 `layout.json`，多布局按 `layout_N_<名字>.json`。
4. 端口占用表（避开冲突）：

   | 端口 | 用途 |
   |---|---|
   | 9870/udp | C++ `tools::Plotter` 自己发（写死，功能3 接收） |
   | 9871/udp | 功能1 的 `gimbal_live.py`、功能3 的 `gimbal_tap.py`（二者不共用） |
   | 9872/udp | 功能4 的指令口（`tx.py` 往这里发 JSON） |
   | 8765/tcp | Foxglove WebSocket（各功能共用，同时只能开一个） |
   | 9877/udp | 功能12 导航指令口：`foxglove_sentry.py` 的 NavPlanner → C++ `--nav-port` |

---

## 功能12：ROS2 接口 + 43B/38B 合并帧 + 导航选点

目录 `New_Start/12_sentry_ros2_foxglove/`，C++ 源码 `src/sentry_ros2.cpp`。

- **ROS2**：`io::ROS2` 订阅 `enemy_status`（无敌过滤）、`autoaim_target`（自瞄目标指定），
  发布 `auto_aim_target_pos`（`std_msgs/String` `"x,y,z,w"` 给导航）；`ros2_enable` 可热开关。
- **串口**：上行 43B `'S','P'`；下行 **38B `'S','X'` 合并帧**（云台 + 导航同一个包，20Hz）。
- **导航**：`nav_planner.py` 按 HTML 选点顶点逐段追踪，20Hz UDP → C++ `--nav-port=9877`。
- **布局**：21 面板（`make_layout.py --check` 已校验）。
- **查看器**：`viewer.html` 视觉 3D 地面点选/顶点表/手动点动 → WS publish `/nav/path`。

```bash
# 编译（需 ROS2 环境 + sp_msgs；本机缺 sp_msgs 时该目标会被 CMake 跳过）
source /opt/ros/humble/setup.bash && source <sp_msgs>/install/setup.bash
cmake -S . -B build -DSP_ENABLE_ROS2=ON && make -C build sentry_ros2 -j4
# 启动
New_Start/12_sentry_ros2_foxglove/start.sh
New_Start/12_sentry_ros2_foxglove/start.sh --check
```

详见 `New_Start/12_sentry_ros2_foxglove/README.md`。



# 6是成功的