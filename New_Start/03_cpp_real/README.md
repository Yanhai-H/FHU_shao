# 功能3 · 启动自瞄真车（C++）+ 无 ROS 的 Foxglove 可视化

这个目录做一件事：**把 `build/auto_aim_debug_mpc` 按原来的方式跑起来，同时把它的内部数据
和相机画面推到 Foxglove**，全程不装 ROS、不改项目里任何一行代码。

由三个布局 + 一个可视化服务组成：

| 文件 | 作用 |
|---|---|
| `start.sh` | 主入口。体检 → 生成配置 → 起可视化 → 起 C++（前台，Ctrl-C 一起收尾） |
| `check.sh` | 9 段体检，逐项说「差什么、差的后果是什么」 |
| `gen_config.py` | 生成 `_gen/*.run.yaml`：补 `com_port`、借缺失键、GPU→CPU |
| `foxglove_cpp.py` | 可视化服务：UDP 9870 + UDP 9871 + X11 抓图 → Foxglove WebSocket |
| `gimbal_tap.py` | 串口旁路（可选）：pty 代理，能看 mode / CRC / 弹速 / 弹数 |
| `make_layouts.py` | 生成三个布局（改面板改这里，别手改 JSON） |
| `stop.sh` | 收尾：停服务、停主程序、查端口 |

---

## 一、和功能1 / 功能2 的区别

```
功能1/2：只旁路串口，不跑视觉程序        —— 看的是「下位机发给了视觉什么」
功能3  ：跑真正的视觉程序，读它的 plotter  —— 看的是「视觉算出了什么、发给了下位机什么」
```

功能3 的数据源是 `tools::Plotter` 硬编码的 **UDP 127.0.0.1:9870**（`tools/plotter.hpp`
的默认参数），所以服务只要绑住 9870 就能收到 `auto_aim_debug_mpc` 的全部 plot 数据。

**重要前提**：只有 `*_debug*` 版本才调用 `plotter.plot()`。
`standard_mpc` 里一次都没调用，用它启动 Foxglove 会全空。

---

## 二、两种启动方式（这是需求里明确要的）

### 方式1：先体检，通过才启动（默认）

```bash
cd ~/sp_vision_25/New_Start/03_cpp_real
./start.sh
```

流程：体检 9 段 → 有任何「致命项」就打印清单并**停下**，不启动。
警告项（比如 `sentry.yaml` 缺 `com_port`、`device: GPU`）不阻塞，脚本会自动处理。

启动前会先扫一遍残留进程：如果 9870/9871/8765 是被**上次没退干净的**
`foxglove_cpp.py` / `gimbal_tap.py` 占着，先自动收掉再往下走（不需要你手工 kill）。
只有被**别的程序**占着时才算真冲突。

退出时按 **Ctrl-C**。清理函数挂在 EXIT/INT/TERM/HUP 上，会把可视化服务和旁路一起停掉；
即使遇到 `kill -9` 这种连清理都跑不了的情况，可视化服务也会在 2 秒内发现父进程消失并自行退出，
不会留着占住 9870。

### 方式2：不管缺什么都启动，并报告缺的部分

```bash
./start.sh --force
```

会先把体检报告原样打印（缺什么一目了然），再列出「每条缺失会导致什么后果」，
然后照常启动。缺相机就会看到 `Not found camera!`，缺串口会看到
`[Gimbal] Failed to open serial`，这些都在预期内。

### 换配置 / 换程序

```bash
./start.sh -c standard3.yaml            # 换配置（可只写文件名）
./start.sh -c configs/ascento.yaml -p standard_mpc
./start.sh --check                      # 只体检
./start.sh --dry-run                    # 只打印将要执行的命令
```

---

## 三、三个布局分别看什么

启动后终端会打印三行绝对路径，Foxglove 里 **Import layout** 选对应文件即可；
三个布局共用同一个 `ws://127.0.0.1:8765` 连接，可以分别导入（各开一个 Foxglove 标签页）。

### 布局1 `layout_1_camera.json` —— 相机接口与调试参数

| 面板 | 内容 | 数据来源 |
|---|---|---|
| 相机接口 Indicator | `camera_name` = hikrobot / mindvision | yaml |
| 图像在传 Indicator | `image_ok` 1/0（X11 抓图是否成功） | 抓图线程 |
| ROI Indicator | `use_roi` | yaml |
| 曝光与增益 | `exposure_ms`、`gain` | yaml（`io::Camera` 真的读这两个） |
| 配置分辨率 | `image_width` / `image_height` | yaml（**只有 USB 相机路径用**） |
| FOV | `fov_h` / `fov_v` / `new_fov_h` / `new_fov_v` | yaml（同上，`io::Camera` 不读） |
| 内参 | fx / fy / cx / cy ← `camera_matrix` | yaml |
| 畸变 | k1 k2 p1 p2 k3 ← `distort_coeffs` | yaml |
| 采集侧 | 抓图帧率、JPEG 体积 | 抓图线程实测 |
| 实际画面尺寸 | 抓到的图宽高 | 抓图线程实测 |
| USB 相机参数 | `usb_frame_rate` / `usb_exposure` / `usb_gain` / `usb_gamma` | yaml（`usbcamera_test` 类程序才用） |

> 这里有个容易踩的认知差：`sentry.yaml` 里那一堆 `image_width` / `usb_exposure` /
> `fov_h` 对 `auto_aim_debug_mpc` **完全无效** —— `io::Camera` 只读
> `camera_name` / `exposure_ms` / `gain`（或 `gamma`）/ `vid_pid`，
> USB 那套是给 `io::USBCamera` 用的，而主程序根本没实例化它。
> 面板照实显示，是为了让人一眼看出「改了没生效」。

### 布局2 `layout_2_gimbal.json` —— MicroUSB 双向通信

对应 `io/gimbal/gimbal.cpp`：43 字节 `GimbalToVision` 上行，29 字节 `VisionToGimbal` 下行。

| 面板 | 内容 |
|---|---|
| 上行（下位机→视觉） | 云台实际 yaw / pitch（度） |
| 下行（视觉→下位机） | 规划指令 yaw / pitch（度） |
| 跟随误差 | 指令 − 实际，就是串口往返 + 机械响应 |
| 角速度 | 上下行 yaw_vel / pitch_vel |
| 链路速率 | plotter 包率 / 串口上行帧率 / 下行帧率 |
| 链路间隔与陈旧 | 包间隔 ms、超 500ms 置 1 |
| 云台模式 Indicator | IDLE / AUTO_AIM / SMALL_BUFF / BIG_BUFF（**需 `--tap`**） |
| 开火 Indicator | `fire` 1/0 |
| 弹速与弹数（需 `--tap`） | `bullet_speed`、`bullet_count` |
| CRC 统计（需 `--tap`） | 上行/下行 CRC 错、帧头错 |
| 数据来源 Indicator | `up_source`：1=plotter 推导，2=串口原始帧 |

**为什么要分两种来源**：C++ 独占串口，第二个人再去读会把字节流瓜分掉。
所以默认不碰串口，只用 plotter 里已经解出来的角度（`gimbal_yaw` 等）反推上行量；
想看 `mode` / `CRC` / `弹速` / `弹数` 这些 plotter 里没有的字段，才加 `--tap`：

```bash
./start.sh --tap
```

`--tap` 的实现是 **pty 代理**：`gimbal_tap.py` 独占 `/dev/gimbal`，另开一个 pty 给 C++ 连
（`com_port` 被写进生成的配置里）。代价是字节多走一跳用户态转发，**多了几十微秒到一两毫秒延迟**。
自瞄开火链路上任何延迟都影响命中，所以默认关闭 —— 这是权衡，不是省事。

### 布局3 `layout_3_vision.json` —— 真车图像 + 识别/预测/卡尔曼

| 面板 | 内容 | 源码出处 |
|---|---|---|
| Image | `/debug/image` | C++ 的 `cv::imshow("reprojection")` 窗口，X11 抓帧转 JPEG |
| 目标角 | `target_yaw` / `target_pitch` | `planner.plan()` 的 `target_*` |
| yaw 三方对比 | 目标 / 规划 / 云台实际 | `target_yaw` / `plan_yaw` / `gimbal_yaw` |
| pitch 三方对比 | 同上 | 同上 |
| 卡尔曼 z / vz | `target_z`、`target_vz` | `target->ekf_x()[4]`、`[5]` |
| 旋转 w | `w` | `target->ekf_x()[7]`（小陀螺转速） |
| 规划角速度 | `plan_yaw_vel` / `plan_pitch_vel` | `planner.plan()` |
| 规划角加速度 | `plan_yaw_acc` / `plan_pitch_acc` | 同上 |
| 开火 / 已击发 | `fire`、`fired` | `fired` 由 `bullet_count` 增量判定 |
| 帧率 | 图像 fps、plot 包率 | 服务实测 |

**图像为什么是抓窗口而不是取相机**：相机被 C++ 独占，第三方再开一次必然抢流。
而 C++ 本来就会把检测框、重投影、瞄准点画在 `reprojection` 窗口上，
抓这个窗口 = 拿到「带注释的真实画面」，还不干扰它。

> 抓窗口用的是 `xwd`（X11）而不是 `ffmpeg x11grab`：本机 `ffmpeg` 因 libavutil
> 版本错配直接崩（`undefined symbol: av_opt_child_class_iterate`），而 `xwd` 干净可用。
> 另外 `xwd -root` 在这台 X 上会报 `BadColor`（root 无 colormap），
> 必须按窗口 id 抓 —— `xwininfo -name reprojection` 拿 id，再 `xwd -id`。

**坦白讲一个缺口**：源码里 `auto_aim_debug_mpc` 只 plot 了 17 个键
（`t / gimbal_* / target_* / plan_* / fire / fired / target_z / target_vz / w`），
**没有**逐装甲板列表、YOLO 原始置信度、3D 坐标点云这些东西 —— 它们只存在于
`mt_auto_aim_debug`（CAN 版，25+ 个键：`armor_x`、`residual_yaw`、`nis`、`nees`…）。
所以布局3 的「装甲板识别 / 3D」是靠**图像里 C++ 自己画的框和重投影**呈现的，
「数字预测 / 卡尔曼」是靠 `target_z / target_vz / w` 与三方角度对比呈现的。
想逐帧看装甲板编号和置信度，只有两条路：改用 `mt_auto_aim_debug`（走 CAN），
或者给源码加 `data["..."]`（本次约束是「不改代码」，所以没做）。

---

## 四、端口

| 端口 | 协议 | 用途 | 能否改 |
|---|---|---|---|
| **9870** | UDP | C++ `tools::Plotter` → 可视化服务 | **不能**，`tools/plotter.hpp` 写死；被占用时无法接管 |
| 9871 | UDP | `gimbal_tap.py` 统计 → 可视化服务 | 能，被占用自动顺延（9872…） |
| 8765 | TCP | Foxglove WebSocket | 能，被占用自动顺延（8766…） |

启动横幅会把**实际使用**的端口打印出来，以它为准。

---

## 五、常用组合

```bash
# 平时上机调试（安全，不动串口）
./start.sh -c sentry.yaml

# 要看云台模式/CRC/弹速（pty 旁路，有毫秒级额外延迟）
./start.sh --tap

# 机器没接显示器，只要数据（不抓图、不 imshow）
./start.sh --no-image          # 注意：无 DISPLAY 时 cv::imshow 本身也会抛异常

# 只想先看可视化通不通，不启动 C++
/usr/bin/python3 foxglove_cpp.py --selftest

# 只看某一路的数据，不要可视化
./start.sh --no-viz
```

单独跑各组件：

```bash
/usr/bin/python3 foxglove_cpp.py --config ../../configs/sentry.yaml --ws-port 8765
/usr/bin/python3 gimbal_tap.py --port /dev/gimbal --udp-port 9871 --slave-file logs/pty.slave
/usr/bin/python3 gen_config.py --src ../../configs/sentry.yaml --dst _gen/a.yaml --com-port /dev/gimbal
/usr/bin/python3 make_layouts.py          # 重新生成三个布局
```

---

## 六、体检报告怎么读

`./check.sh` 分 9 段，每项三种状态：

| 标记 | 含义 | 是否阻塞启动 |
|---|---|---|
| `✓` | 通过 | — |
| `!` | 警告：缺了会少功能，但脚本能绕过去 | 不阻塞 |
| `✗` | 致命：程序会在初始化阶段退出 | 阻塞（`--force` 可跳过） |

典型输出（本机实测，没有相机）：

```
[2/9] 配置 configs/sentry.yaml
  ✓ camera_name=hikrobot（io::Camera 支持）
  ! 没有 com_port —— start.sh 会自动补（默认 /dev/gimbal）
[3/9] 配置完整性（mpc 自瞄链路必读键）
  ✓ 构造函数要读的键齐全
  ! 从 standard3.yaml 借来 15 个缺失键: com_port, fire_thresh, max_yaw_acc, Q_yaw, ...
[5/9] 相机（hikrobot）
  ✗ 没发现 idVendor=2bdf 的海康相机
```

### `sentry.yaml` 的一个真实坑

`sentry.yaml` 是 CBoard 时代的配置，`*_mpc` 这条路要的键它缺 8 个：

```
com_port                io::Gimbal 构造函数第一件事就读它 → 缺了 exit(1)
fire_thresh             planner 构造 → [YAML] fire_thresh not found! → exit(1)
max_yaw_acc / Q_yaw / R_yaw
max_pitch_acc / Q_pitch / R_pitch
```

**实际验证过的现象**：直接 `./run_test.sh auto_aim_debug_mpc`（默认就是 sentry.yaml）会先
`Not found camera!`，然后死在 `[YAML] fire_thresh not found!`。

`gen_config.py` 的做法是**不动原文件**，另存 `_gen/sentry.run.yaml`，
缺的键从 `configs/standard3.yaml` 借（那是唯一带齐 mpc 键的配置），并逐条打印借了什么：

```
[gen_config] 从 standard3.yaml 借来 15 个缺失键: com_port, yaw_kp, yaw_kd, ..., fire_thresh, ...
[gen_config] device: GPU → CPU（与 run_test.sh 行为一致）
[gen_config] 必读键齐全
```

`_gen/` 已在 `.gitignore` 里，随时可删。

---

## 七、排错

| 现象 | 原因 | 处理 |
|---|---|---|
| `UDP 9870 被占用` 且占用者是 `python3 … foxglove_cpp.py` | 上次没退干净（关终端发 SIGHUP、`kill -9` 跳过了清理） | **直接重跑 `./start.sh` 即可**，它启动时会自动收掉自家残留；也可以 `./stop.sh` |
| `UDP 9870 被占用` 且占用者不是本方案进程 | 别的程序抢了 9870 | `ss -lunp \| grep ':9870 '` 看是谁；9870 写死不能换，只能停对方 |
| `check.sh` 报 9870 致命 | 旧版本会把「自家残留」也算致命 | 已修：现在区分自家/外来，自家的降级为警告并提示自动清理 |
| Foxglove 连上但全 `NO DATA` | 跑的是 `standard_mpc`（从不 plot） | 换 `auto_aim_debug_mpc` |
| 图像面板空白 | 没有 `reprojection` 窗口 | 程序启动并 `imshow` 后才会出现；`xwininfo -name reprojection` 验证 |
| `[YAML] xxx not found!` | 配置缺键 | 用 `./start.sh`（自动借键），别直接跑 `build/xxx` |
| `[Gimbal] Failed to open serial` | 串口不存在/权限/被占 | `ls -l /dev/gimbal`；`./check.sh` 第 4 段 |
| `PortNotOpenedException` 刷屏 | **不是写坏了**，是 read 收不到数据的副产品（见下面第九节） | 先跑 `./check.sh` 看串口预检结论 |
| 面板数值量级不对 | `gimbal_yaw` 等原始键是**弧度** | 用 `*_deg` 系列（服务已换算并另发一份） |
| `start.sh` 卡在体检 | `check.sh` 里 python 逐个读 yaml，约 3~5 秒 | 正常，`--dry-run` 可跳过等待 |

---

## 八、实测覆盖

| 项 | 结果 |
|---|---|
| WebSocket 协议（握手/子协议/帧编解码） | 自写客户端全过 |
| 数值通道 | 真实 `auto_aim_debug_mpc` 跑起来后 4 秒收 395 帧（约 100Hz） |
| 图像通道 | 造一个 `reprojection` 窗口 → 4 秒 40 帧 JPEG（10fps），XWD 解出的像素逐点正确 |
| 布局通道覆盖 | 三个布局共引用 68 个通道，服务实际发出 102 个，**缺失 0** |
| 串口旁路 | 双 pty 扮演下位机/C++：双向各 396/400 帧，98.7Hz，CRC 0 错 |
| 配置生成 | sentry.yaml 60 键 → 75 键，原键零丢失 |
| 收尾 | `stop.sh --program` 后 9870/9871/8765 全部释放，无残留进程 |

未验证的部分：Foxglove 2.42 里三个布局的实际渲染效果（本机没在 GUI 里逐面板点过），
以及真机上 `--tap` 对自瞄命中率的实际影响。

---

## 九、`Failed to write serial: PortNotOpenedException` 到底在说什么

这段日志极具误导性：满屏都是 **write** 失败，但真正的问题在 **read**。

### 代码里发生的事

`io/gimbal/gimbal.cpp` 的 `read_thread()`：

```cpp
while (!quit_) {
  if (error_count > 5000) { error_count = 0; reconnect(); continue; }   // ← 5000 次立刻打满
  if (!read(head, 2)) { error_count++; continue; }                      // ← 循环里没有 sleep
  ...
}
```

配合两个默认值：

| 项 | 值 | 出处 |
|---|---|---|
| `read_timeout` | 全 0（不阻塞，读不到立刻返回） | `serial.h` 的 `Timeout()` 默认构造 |
| 波特率 | 115200 | `serial.h:186` 的 `Serial(... uint32_t baudrate = 115200 ...)` |

于是「下位机没发数据」会这样演化：

1. `read()` 立刻返回不足 2 字节 → `error_count++`，**没有 sleep**
2. 5000 次在**毫秒级**打满 → 触发 `reconnect()`
3. `reconnect()` = `close()` → **`sleep(1s)`** → `open()`
4. 这 1 秒里，主线程/指令线程每 10ms 调一次 `send()`，全部抛 `PortNotOpenedException`
   → 约 100 行/秒的日志
5. `open()` 成功 → 打印 `Reconnected serial successfully`（**只代表 fd 打开了，不代表有数据**）
6. 回到第 1 步，循环

所以那串 `Failed to write` 是**重连的副产品**，1 秒窗口的定量证据就是它的条数。
看到 `Reconnected serial successfully` 后 3ms 又出现 `Too many errors`，说明是第 6 步，不是重连失败。

### 三种可能，用预检一次分清

```bash
./serial_probe.py -p /dev/gimbal -b 115200 -t 2      # 只读 2 秒
```

| 输出 | 退出码 | 含义 | 下一步 |
|---|---|---|---|
| `字节 0  合法帧 0` | 2 | 下位机一个字节都没发 | 上电？TX/RX 接反？线只充电？ |
| `字节 1480 合法帧 0` | 3 | 有字节但 CRC 全不过 → 波特率不对 | `./serial_probe.py --scan` 扫 8 档 |
| `字节 1480 合法帧 200  100.0 Hz` | 0 | 正常 | 直接启动 |

`--scan` 会把 8 档速率逐个试一遍并报告哪档能出帧。如果**全都出不了帧**，那就不是速率问题，
而是物理层（线/接线/下位机）的问题。

`check.sh` 的 `[4/9]` 段已经内置了这个预检（2 秒），不想等可以 `--no-probe` 跳过。
逻辑本身有不依赖 pty 的自检：`./serial_probe_selftest.py`（6 个用例，含噪声重同步和假帧头）。

### 一个可以做的改动（不改代码的话只能绕）

`read_thread` 里缺 sleep 是设计缺陷 —— 没数据时会把一个核跑满。如果允许改代码，
最小的修法是在 `error_count++` 后加 `std::this_thread::sleep_for(std::chrono::milliseconds(1))`，
这样 5000 次需要 5 秒，日志会从"刷屏"变成"每秒一条"。但本方案的前提是不改代码，
所以只能靠预检提前把话说清楚。

