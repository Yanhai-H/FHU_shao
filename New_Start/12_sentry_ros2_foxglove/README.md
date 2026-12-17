# 功能12：ROS2 接口 + 串口 43B/38B 合并帧 + 导航选点

在功能14（纯视觉串口版）基础上，接入仓库预留的 **`io::ROS2`** 接口，串口固定为
**43B 上行 + 38B 合并帧下行**，并新增 **HTML 选点（顶点列表）导航**。

```
14_sentry_serial_foxglove  ← 纯视觉 + 43B/29B
12_sentry_ros2_foxglove    ← 本功能：+ io::ROS2 + 43B/38B 合并帧 + 导航选点
```

## 与功能14 的区别

| | 功能14 | 功能12 |
|---|---|---|
| ROS2 接口 | 无 | **有**：`io::ROS2` + `omniperception::Decider` |
| 下行串口帧 | 29B `'S','P'` 云台帧 | **38B `'S','X'` 合并帧**（云台+导航同一个包，20Hz） |
| 上行串口帧 | 43B `'S','P'` `GimbalToVision` | 同左 |
| 导航 | 无 | **NavPlanner 20Hz UDP → C++ `--nav-port`**，HTML 选点 |
| C++ 启动参数 | `--nav-port=0` | `--nav-port=9877`（必须 >0 才走合并帧） |
| Foxglove 布局 | 14 面板 | **21 面板**（见下） |
| viewer.html | 视觉 3D + PnP + 图像 + JSON | **+ 导航选点（顶点表 / 3D 点选 / 手动点动）** |
| 运行目录 | `_run/14_serial/` | `_run/12_ros2/` |

---

## 1. 编译（功能12 特有）

`sentry_ros2` 目标在顶层 `CMakeLists.txt` 的 **ROS 门控块**里，只有
`SP_ENABLE_ROS2=ON` 且找到 `rclcpp / std_msgs / rosidl_typesupport_cpp / sp_msgs`
才会被添加：

```bash
cd /home/feihu/sp_vision_25
source /opt/ros/humble/setup.bash
source <sp_msgs 工作空间>/install/setup.bash    # 提供 sp_msgs/msg/{AutoaimTarget,EnemyStatus}Msg
cmake -S . -B build -DSP_ENABLE_ROS2=ON
make -C build sentry_ros2 -j4
```

本机若没有 `sp_msgs`（当前情况）：CMake 会打印
`跳过 ROS 版程序（sentry/sentry_debug 等）`，`build/sentry_ros2` 不会生成，
`start.sh` 会在第 0 步明确报错并给出上面的做法。

> `build/CMakeCache.txt` 默认 `SP_ENABLE_ROS2=OFF`（避免本机 ament_cmake 缺
> `ament_package` 打断 configure）。编完 ROS 目标后若要恢复其他非 ROS 目标，
> 可 `cmake -S . -B build -DSP_ENABLE_ROS2=OFF`。

---

## 2. 一键启动

```bash
cd /home/feihu/sp_vision_25
New_Start/12_sentry_ros2_foxglove/start.sh            # 自检 → 生成配置/布局 → 启可视化 → 跑哨兵
New_Start/12_sentry_ros2_foxglove/start.sh --check    # 只自检，不启动
New_Start/12_sentry_ros2_foxglove/start.sh --no-foxglove
New_Start/12_sentry_ros2_foxglove/start.sh --no-camera --no-serial   # 无硬件验证链路
```

参数：`-c <配置>`、`--device <CPU|GPU>`、`--com-port <路径>`、`--keep-device`、
`--ws-port <端口>`、`--no-foxglove` / `--foxglove`、`--no-camera`、`--no-serial`、`--check`。
其余参数原样透传给 `build/sentry_ros2`（脚本固定传 `--nav-port=9877 --control=...`）。

运行文件在 `_run/12_ros2/`：`sentry.run.yaml`、`control.json`、`ws_port`、`viz.log`、
`layout.log`、`foxglove.log`。

---

## 3. 通信协议

- **上行 43 B `'S','P'`** `GimbalToVision`（电控 → 视觉）
- **下行 38 B `'S','X'`** `VisionNavFrame` 合并帧（`gimbal->send_combined`）：
  云台 `VisionToGimbal` + 导航 `(nav_mode, vx, wz)` 同一个包，20Hz 一次 write。
- 不再发 29B `'S','P'` / 13B `'S','N'`（回退：`control.json` 里 `frame_mode="legacy"`）。

字段与编解码参考 `elec_protocol.py`。

---

## 4. ROS2 接口（`io::ROS2`）

| 方向 | 话题 | 类型 | 用途 |
|---|---|---|---|
| 订阅 | `enemy_status` | `sp_msgs/EnemyStatusMsg` | 无敌机器人 id → `decider.get_invincible_armor()` 过滤 |
| 订阅 | `autoaim_target` | `sp_msgs/AutoaimTargetMsg` | 导航指定的自瞄目标 id → `decider.get_auto_aim_target()` |
| 发布 | `auto_aim_target_pos` | `std_msgs/String` | `"x,y,z,w"`（云台系目标位置 + 装甲板编号+1）给导航 |

`control.json` 的 `ros2_enable` 可热开关；`ros2_ok=0`（ROS 构造失败）时自动降级纯视觉。
JSON 输出 `ros2_*` 字段，桥接出 `/sentry/ros2`。

---

## 5. 导航（HTML 选点 → 顶点追踪）

链路：

```
viewer.html 选点/顶点表
  → WS publish {"op":"publish","topic":"/nav/path","data":{"path":[[x,y],..]}}
  → foxglove_sentry.py Bridge.on_publish → NavPlanner.set_goal_text
  → NavPlanner 20Hz 算 (mode,vx,wz) → UDP 127.0.0.1:9877
  → C++ sentry_ros2 --nav-port 收 → 写进 38B 合并帧的导航字段
```

指令 JSON（`/nav/path`、`/nav/goal`、`/nav/cmd`、`/nav/clear` 都可发）：

| 指令 | 效果 |
|---|---|
| `{"path":[[x,y],...]}` | 设顶点列表，按顺序逐段追踪 |
| `{"append":[[x,y],...]}` | 追加顶点 |
| `{"x":1.5,"y":-0.4}` | 单目标（替换顶点表） |
| `{"vx":0.3,"wz":-0.2,"ttl_ms":300}` | 手动点动（最高优先级，ttl 后自动停车） |
| `{"stop":true}` | 停手动通道（顶点目标保留） |
| `{"clear":true}` | 清空顶点/目标 |
| `{"vx_max":0.8,"wz_max":1.5}` | 限幅（同步写 `control.json` 的 `nav_max_vx/wz`） |

> ⚠ `NavPlanner` 需要底盘位姿（`set_pose`）才能算航向；当前无定位源时顶点会停在
> 「无定位（N 顶点待走）」提示，此时手动点动仍可用（不需要位姿）。接定位后可把
> 位姿写进 `nav.set_pose(x, y, yaw)`。

状态：`/nav/status`、`/sentry/nav_plan`、`/sentry/nav`（合并帧 + 导航）、`/sentry/ros2`。

---

## 6. 实时查看器 `viewer.html`

```bash
# 启动 start.sh 后（端口看 _run/12_ros2/ws_port，默认 8765）：
file:///home/feihu/sp_vision_25/New_Start/12_sentry_ros2_foxglove/viewer.html?ws=ws://127.0.0.1:8765
```

新增「导航选点」卡片（视觉 3D 下方）：

- **3D 地面点一下** → 交点填入 X/Y → 点「＋添加顶点」加入本地顶点表（也支持手填 X/Y + 回车）；
- 顶点表：序号 / X / Y / ↑↓ 排序 / × 删除；当前服务端正在走的顶点会高亮；
- **发送路径** → `/nav/path`（整张表）；**发送单目标** → `/nav/goal`；
  **追加到服务端** → `/nav/path` `{"append":..}`；**清空** → `{"clear":true}`；
- **手动点动**：vx / wz / ms → `/nav/cmd`；**停止** → `{"stop":true}`；
- **＋存点位**：存 X/Y 到 localStorage（`viewer_nav_presets_v1`），点预设填入；
- 状态表：当前目标 / 距目标与顶点进度 / 下发 mode·vx·wz（含 C++ 收包年龄）/
  ROS2 发布计数与 pub 值；顶部新增 `NAV`、`ROS2` 两个状态灯。
- 3D 里本地待发送顶点画成黄色十字+虚线连线；服务端顶点/路径/目标球来自 `/scene` 的
  `nav_v* / nav_path / nav_goal` 实体。

---

## 7. 验证（不需要雷达/相机）

```bash
cd /home/feihu/sp_vision_25/New_Start/12_sentry_ros2_foxglove
/usr/bin/python3 foxglove_sentry.py --selftest      # 3D 打包 + 导航 + 合并帧 + 通道注册
/usr/bin/python3 make_layout.py --check             # 布局 21 面板校验
./start.sh --check                                  # 启动自检
./start.sh --no-camera --no-serial --no-foxglove    # 无硬件跑链路（需已编出 sentry_ros2）
```

**无 sp_msgs 时的验证**（当前本机）：`foxglove_sentry.py --selftest`、
`make_layout.py --check`、`viewer.html` 的 JS 逻辑（Node 模拟 DOM）均可独立通过；
`start.sh --check` 会在第 0 步提示缺 `sentry_ros2` 并给出编译做法。

---

## 8. 文件说明

| 文件 | 作用 |
|---|---|
| `start.sh` | 一键启动（`_run/12_ros2`；`--nav-port=9877`；缺 `sentry_ros2` 时自动尝试编 ROS 目标并给出指引） |
| `nav_planner.py` | 导航规划器：顶点列表追踪 / 手动点动 / 20Hz UDP → C++ `--nav-port` |
| `foxglove_sentry.py` | 桥接（功能14 版 + NavPlanner + `/sentry/nav` `/sentry/ros2` `/nav/status`） |
| `scene3d.py` | 3D 场景构建（含 PnP 黄十字） |
| `make_layout.py` / `layout.json` | 21 面板布局生成器 / 生成的布局 |
| `viewer.html` | 实时查看器（视觉 3D + PnP + 图像 + **导航选点** + JSON） |
| `gen_config.py` | 生成运行配置（默认 `_run/12_ros2/<name>.run.yaml`） |
| `ws_probe.py` / `ws_grab.py` | 通道探针 / WS 抓帧与 schema 检查 |
| `elec_protocol.py` | 43B/29B/13B/38B 协议参考实现 + 监听工具 |

C++ 源码：`src/sentry_ros2.cpp`；顶层 `CMakeLists.txt` 的 ROS 门控块里新增了 `sentry_ros2` 目标。
