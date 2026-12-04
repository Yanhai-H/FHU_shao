# 功能4 · 串口收发台

> **只想照着敲命令 → 看 [`使用手册.md`](使用手册.md)**（分场景的步骤、判据、排错）。
> 本文讲设计和协议细节。

只回答两个问题：

1. **收得到吗** —— 下位机发的 43 字节 `GimbalToVision` 到底有没有进来
2. **发得通吗** —— 我们能不能主动写 29 字节 `VisionToGimbal`，下位机有没有反应

这也是 `New_Start/` 里**唯一会向下位机写字节**的功能。功能1/2 只读，功能3 跑 C++
主程序（串口被它占着，我们碰不到）。想验证"视觉这一侧的串口通不通、方向对不对"，
就用这个。

```
                    ┌──────────────────────────────────────┐
   /dev/gimbal  ───►│ serial_io.py                         │
   (MicroUSB)   ◄───│   收：滑窗找 'SP' + CRC16 校验        │──► Foxglove ws://127.0.0.1:8765
                    │   发：按 rate 连续写 VisionToGimbal   │     49 个 /io/* 通道
                    └──────────────┬───────────────────────┘
                                   │ 9872/udp（JSON 指令）
                          tx.py / io_check.py / 任何语言
```

## 快速开始

```bash
cd /home/feihu/sp_vision_25/New_Start/04_serial_io

./start.sh                      # 收发台 + Foxglove（可下发）
./start.sh --read-only          # 只验证收得到，绝不写串口
./start.sh --selftest           # 没硬件也能跑：模拟下位机，验证协议和布局
```

另开一个终端（**服务开着的时候不要跑 `io_check.py`，它自己也会开串口，会互抢字节流**）：

```bash
./tx.py --status                # 问服务要状态（服务在跑时看统计用这个）
./tx.py --mode 1 --yaw 0 --pitch 0 -t 3        # 主动下发 3 秒（弧度）
```

体检单独跑（此时不要把 `start.sh` 开着）：

```bash
./io_check.py                   # 只读 2 秒，一句话给结论
./io_check.py --tx-test         # 收发双向验证（下面的"原地保持"）
```

Foxglove Studio：`Open connection → ws://localhost:8765` → `Import layout`：

| 文件 | 用途 |
|---|---|
| `layout_1_link.json` | 链路体检：收得到吗 / 发得出去吗 / 有没有 CRC 错 |
| `layout_1_link_all.json` | **全量视图**：上面那份 + 上行/下发的每个原始字段，49 个通道一个不漏 |
| `layout_2_loop.json` | 收发闭环：我发的指令角 vs 云台实际角，误差一条线 |

`layout_1_link_all.json` 不是手画的，由 `./make_layout_all.py` 从你保存的
`layout_1_link.json` 生成：原有面板（id、标题、指示灯颜色规则、曲线标签）
原样保留，只往上加面板、重排位置，并在写文件前校验"布局引用的 topic ⊆ 服务发的 topic"。

## 端口

| 端口 | 协议 | 谁在用 | 能不能改 |
|---|---|---|---|
| 8765 | TCP | Foxglove WebSocket | 能，`--ws-port`（被占自动顺延，终端会打印实际值） |
| 9872 | UDP | 指令口，`tx.py` 往里发 JSON | 能，`--ctrl-port` |
| — | — | 串口 `/dev/gimbal` | 能，`--port` |

> 功能3 用的 9870（C++ Plotter 写死）、9871（串口旁路）本功能**不碰**，
> 所以两者可以同时跑，只要不抢同一个串口。

## 刷新频率（`--fps`）

串口按 100 Hz 进帧，但**不是每帧都往 Foxglove 转发**：主循环按 `--fps`
（默认 50 Hz）把全量快照推一次，49 个通道各一条，合 2450 条/秒。

| 值 | 效果 | 实测 CPU |
|---|---|---|
| 50（默认） | 曲线连续，够看跟随细节 | 4% |
| 100 | 跟上串口帧率 | 6% 左右 |
| 20 | 省带宽，曲线略粗糙 | 2% 左右 |
| 0 | 全速，内部封顶 200 Hz | 9% |

两处统计口径不同，别混：

- `rx_hz` 是**最近 1 秒的滑动帧率**，50 Hz 广播下也是连续的，串口一停就掉到 0
- `tx_hz` 仍按**整秒**统计（和 `tx.py --status` 显示的一致），所以它是一秒一跳的阶梯

> 早期版本把"每秒统计"和"广播"绑在同一个 1 秒分支里，于是 100 Hz 的帧被降采样成
> 1 Hz，Plot 一秒一个点、窗口拉长就是直线。现在两者拆开了。

## 全量视图：49 个通道一个不漏

上行 43 字节里其实有 9 个字段（`mode` + `q[4]` + `yaw/pitch/yaw_vel/pitch_vel/bullet_speed/bullet_count`），
早期版本只把其中一部分发出去：四元数 4 个分量拿去做完欧拉角反解就丢了，帧原文也没留。
现在补成 49 个通道，**布局 `layout_1_link_all.json` 全部覆盖**：

| 新增通道 | 含义 |
|---|---|
| `/io/rx_q_w` `rx_q_x` `rx_q_y` `rx_q_z` | 四元数 4 个原始分量（帧内 3~18 字节，float32×4） |
| `/io/rx_seq` | 帧序号（合法帧累计数，丢帧能直接看出来） |
| `/io/rx_dt_ms` | 相邻两帧的平均间隔，100 Hz 正常是 10.0 ms |
| `/io/rx_frame` | **整帧汇总**：43 字节 hex + 上面所有字段 + 反解角度，给 Raw Messages 面板看 |

`rx_frame` 是唯一一个"对象型"通道（其它都是单值 `{"data": 数字}`），
所以只能配 Raw Messages 面板，不能画曲线。反过来，`rx_mode_name` / `tx_mode_name` /
`tx_src_name` / `rx_verdict` 这 4 个是字符串，只能配 Indicator，画不了曲线。

重新生成布局（改了面板就重跑，别手改 JSON）：

```bash
./make_layout_all.py              # 读桌面那份 layout_1_link.json 做底，输出全量版
./make_layout_all.py --dry-run    # 只打印"通道 vs 布局引用"的覆盖报告
```

生成时会打印 `覆盖 49/49`，并检查"布局引用的 topic ⊆ 服务发的 topic"，
任何一个对不上都不会悄悄写文件。

## 布局一看什么

| 面板 | 判读 |
|---|---|
| `rx_alive` 指示灯 | 绿 = 最近 0.5 秒有合法帧；红 = 掉帧或压根没数据 |
| `rx_verdict` | `OK` / `STALLED`（曾经有帧，现在停了）/ `DATA_NO_FRAME`（有字节但凑不出帧 → 波特率错）/ `NO_BYTES`（一个字节都没有） |
| 双向速率 | 只看 rx 那条有没有绿线，就知道"能不能收" |
| 累计计数 | `rx_bytes` 涨但 `rx_total` 不涨 = 字节在流动但协议对不上 |
| 错误计数 | CRC/帧头误判持续增长 = 速率或接线有问题 |
| 帧龄 | 平均帧率好看不代表连续；帧龄一跳一跳说明在丢帧 |
| 上行姿态 | 四元数反解，**一定是度**；和 `rx_yaw_raw` 对比能判断下位机 raw 字段的单位 |
| `tx_armed` 指示灯 | 蓝 = 允许下发；灰 = `--read-only` |

## 布局二看什么

| 面板 | 判读 |
|---|---|
| yaw/pitch 对比 | 指令（蓝）和实际（绿）重合 = 跟随正常；差一个固定偏移 = 零点没对齐 |
| 跟随误差 | = 实际 − 指令，含串口往返 + 机械响应 |
| 收发速率 | 两条同时有值 = 双向都通 |
| `tx_mode_name` | `RELEASE`(0) / `TRACK`(1) / `TRACK_FIRE`(2)，显示**最后一帧实际写出去**的 mode |
| 链路错误 | 写失败次数、上行 CRC 错 |

## 布局三（全量）看什么

`layout_1_link_all.json` 20 个面板、6 条横带，从上到下：

| 横带 | 内容 |
|---|---|
| 1 | 6 个指示灯：收帧 / 结论 / 我方下发模式 / 是否允许下发 / 指令来源 / 下位机模式 |
| 2 | `RawMessages!frame`（**43 字节整帧**，含 hex 与全部字段）+ 上行原始 yaw/pitch/角速度曲线 |
| 3 | 反解姿态（度）、四元数 w/x/y/z、弹速弹数 |
| 4 | 双向速率、帧龄与帧间隔、CRC/帧头错误计数 |
| 5 | 下发指令角（raw vs deg）、下发角速度/角加速度、闭环误差 |
| 6 | 累计计数、状态位 0/1 台阶（mode/control/fire/armed）、下发统计与帧序号 |

判读要点（这三条是全量视图才看得到的）：

- **四元数模长应恒为 1**（±0.001）。偏离 1 说明下位机没归一化，反解角度会漂
- **`rx_dt_ms` 应稳定在 10.0**。偶尔 20 ms = 丢了一帧；忽大忽小 = 波特率/接线临界
- **`rx_yaw_raw` 与 `rx_yaw_deg` 的比值**决定下位机 raw 字段是弧度还是度（≈57.3 就是弧度）

## 三种下发方式

### 1. 命令行

```bash
./tx.py --mode 1 --yaw 0.5 --pitch 0.1 --rate 100 -t 3   # 弧度，3 秒
./tx.py --deg --mode 1 --yaw 10 --pitch -3 -t 3          # 用度
./tx.py --mode 1 --rate 50                               # 一直发，Ctrl-C 停
./tx.py --once --mode 1 --yaw 0 --pitch 0                # 只发一帧
./tx.py --stop                                           # 停 + 补发 mode=0 放行
./tx.py --hex "53 50 00 00 00 00 00"                     # 原样下发，调协议用
./tx.py -i                                               # 交互式：打 "yaw pitch mode"
./tx.py --direct --port /dev/gimbal --mode 1 -t 2        # 不开服务，自己开串口写
```

### 2. UDP（任何语言都能发）

```bash
printf '{"cmd":"tx","mode":1,"yaw":0.5,"pitch":0.1,"rate":100,"duration":3}' \
  | nc -u -w1 127.0.0.1 9872
```

### 3. Foxglove 的 Publish 面板（可选）

服务端在 `serverInfo` 里声明了 `clientPublish` 能力，并实现了客户端 `advertise` +
`messageData` 的接收：只要 Studio 的 Publish 面板能列出 topic、发一条上面的 JSON，
就等于第三种入口。这条路径依赖 Studio 版本，**不保证每个版本都有发布入口**；
终端 `./tx.py` 是主路径。

### JSON 指令全集

| cmd | 字段 | 说明 |
|---|---|---|
| `tx` | `mode` `yaw` `pitch` `yaw_vel` `pitch_vel` `yaw_acc` `pitch_acc` `rate` `duration` `unit` | 按 `rate`(Hz) 连续发 `duration` 秒；`duration=0` 一直发 |
| `once` | 同上 | 只发一帧（等价 `rate=0`） |
| `stop` | — | 停止并补发一帧 `mode=0` |
| `raw` | `hex` | 原样下发字节 |
| `status` / `ping` | — | 回状态 |

`unit` 只影响 Foxglove 里 `tx_yaw_deg` 的换算，**字节里永远是原样的数值** ——
下位机按它自己的单位解释。所以发之前先看布局一里的 `rx_yaw_raw` vs `rx_yaw_deg`，
确认下位机用的是弧度还是度，别把 10 当成 10 弧度发出去。

## 安全须知

- `mode` 是**下行**语义，和上行的 `mode` 不是一回事：
  `0` 不控制（放行，云台归下位机自己管）/ `1` 控云台不开火 / `2` 控云台且开火。
- `mode=2` 必须显式 `--fire`（UDP 里带 `"fire_confirmed":true`），否则一律拒绝。
- 停发 / 退出 / `duration` 到期都会**补发一帧 `mode=0`**，否则云台会一直沿用
  最后一条指令锁在那儿。
- 只想确认收得到就 `--read-only`，此时所有 `tx` 指令都会被拒并回一条说明。
- 串口独占：本功能跑着的时候，C++ 主程序（`auto_aim_debug_mpc` / `standard_mpc`）
  不能同时开，`start.sh` 会检测到占用并直接停下。

`io_check.py --tx-test` 是刻意的"原地保持"：下发的 yaw/pitch 直接填下位机刚发上来的
raw 值，`mode` 填 1。目标是它现在的位置 —— **不会甩、不会打弹**，但足以让下位机的
mode 从 0 变 1。mode 变了，就是"我们的字节确实被它收到并接受了"最强的证据。

## 排错

| 现象 | 结论 | 下一步 |
|---|---|---|
| `rx_verdict = NO_BYTES` | 一个字节都没收到 | 下位机没在发 / TX-RX 接反 / 线只充电不通数据 |
| `rx_verdict = DATA_NO_FRAME` | 有字节但 CRC 全错 | 波特率不对：`./io_check.py --scan` 试 8 档 |
| `rx_verdict = STALLED` | 曾经有帧，现在停了 | 下位机挂了或被别的进程抢走字节 |
| 帧率只有一半、CRC 偶尔错 | 有第二个读者在分字节流 | `serial_holders` 那一步会列出来，先停掉对方 |
| `tx_total` 涨但云台不动 | 字节发出去了，下位机没接受 | 单位/符号不对；看 `rx_yaw_raw` 判断它期望什么 |
| `tx_err` 涨 | 写失败 | 串口被拔了，或 `--read-only` |
| 面板全 `NO DATA` | Foxglove 没连上或没订阅 | 看终端有没有 `+ 客户端`、`已订阅 N 路` |
| 下发时上行 CRC 错变多 | 串口可能是半双工 / 有回环 | 检查接线与下位机收发切换 |

## 文件

| 文件 | 作用 |
|---|---|
| `使用手册.md` | **操作手册**：分场景步骤、每种输出的判据、排错表、速查卡 |
| `serial_io.py` | 主程序：独占串口收发 + Foxglove WebSocket 服务（49 通道） |
| `proto.py` | 协议层：解上行 43 字节（复用 `tools/gimbal_live.py`）、造下行 29 字节、`selftest()` 6 项断言 |
| `tx.py` | 命令行下发（UDP 或 `--direct` 直连串口） |
| `io_check.py` | 终端体检：只读 / `--tx-test` 双向 / `--scan` 扫速率 |
| `make_layout.py` | 生成两个布局（改面板改这里再跑，别手改 JSON） |
| `make_layout_all.py` | 从你保存的布局生成全量版 `layout_1_link_all.json`（内建覆盖校验） |
| `layout_1_link.json` | 链路体检看板 |
| `layout_1_link_all.json` | **全量看板**：49 个通道全覆盖，含 43 字节整帧报文 |
| `layout_2_loop.json` | 收发闭环看板 |
| `verify_all.py` | 端到端验收：`./verify_all.py <ws端口>`，校验 49 通道全订阅 + 整帧报文 + 布局引用 |
| `start.sh` / `check.sh` / `stop.sh` | 启动 / 全量自检 / 清理残留 |
| `logs/` | 运行日志与临时文件（`--dump` / `--tx-dump` 默认也写这里） |

## 已验证 / 未验证

已验（`--selftest` 端到端，15 项断言全过）：

- WebSocket 握手、子协议回显、advertise 49 通道、订阅后收到二进制帧
- 模拟下位机 100 Hz，`rx_hz/rx_verdict/rx_total/rx_mode_name` 正确
- `tx.py` 下发 → `tx_total` 3 秒 100 Hz 涨到 217 帧、`tx_mode_name=TRACK`、
  `tx_yaw_deg` 换算正确（0.5 rad = 28.648°）
- 客户端 publish（Studio Publish 面板路径）能生效，`tx_src_name=ws`
- `mode=2` 不带 `fire_confirmed` 被拒
- `--stop` 后 `tx_active=0` 且最后一帧是 `RELEASE`（补发 mode=0）
- `--read-only` 下所有 `tx` 指令被拒，且退出时不补发多余帧（发 0 帧）

2026-12-04 修复后复测（自造 WS 客户端，49 通道全订阅）：

- **广播频率**：`--fps 20/50/200` 分别测到 840 / 2100 / 8400 条/秒，
  即 42×(20/50/200)，`--fps 0` 按 200 Hz 封顶（当时 42 个通道；
  现在 49 个，条数同比例上升，CPU 仍为 4% / 9%）
- **yaw 反解**：`rx_yaw_deg` 与 `rx_yaw_raw` 最大偏差 0.0005°，
  234 条里 232 种值（连续变化）；`rx_roll_deg` 恒 0，符合只有 yaw+pitch 的构造
- **CPU**：50 Hz 时 4%、200 Hz 时 9%（修复前 `--selftest` 主循环忙转，恒 98%）
- **回归**：`rx_hz` 回到 99~100 Hz、`tx` 4 秒发 401 帧（99.7 Hz）、
  `--stop` 后末帧 `RELEASE`、`mode=2` 不带 `--fire` 被拒、只读模式拒绝下发、
  `proto.py` 协议自检 6/6、`check.sh` 布局 29 字段全部有来源

未验（本机无 `/dev/gimbal`、无 USB 串口设备）：

- 真实下位机收发的端到端时延与 `--tx-test` 的 mode 回显（不同固件不一定回显 mode）
- Foxglove GUI 里逐面板的实际渲染效果（50 Hz 下的流畅度只能你本地看）
- 半双工/回环串口上的表现

> `serial_io.py.bak` 是本次修复前的备份。`New_Start/` 还没纳入 git，删了就没法回滚。
