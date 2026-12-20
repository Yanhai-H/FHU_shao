# 功能7：哨兵视觉 + Mid-360S 雷达建图/导航（Foxglove 统一可视化）

在**功能6 完全不动**的前提下新建的一份完整实现：
视觉链路原封不动，新增雷达 → 二维建图 → A\* 目的地导航 → Foxglove，
所有消息都带**真实时间戳**，界面上**只有真实测量值**（没设备就是空的，不画假线）。

```
01_serial_foxglove  02_serial_noros  03_cpp_real  04_serial_io  05/06_sentry_foxglove   ← 都不动
07_sentry_lidar_foxglove  ← 本功能
```

---

## 1. 一键启动

```bash
cd /home/feihu/sp_vision_25
New_Start/07_sentry_lidar_foxglove/start.sh            # 视觉 + 雷达 + Foxglove 界面（默认用预建地图 maps/my_map.yaml）
New_Start/07_sentry_lidar_foxglove/start.sh --check    # 只自检，不启动（会真的去探测雷达 3 s）
New_Start/07_sentry_lidar_foxglove/start.sh --no-lidar # 等价功能6，只跑视觉
New_Start/07_sentry_lidar_foxglove/start.sh --no-map   # 不用预建地图，回到在线建图
New_Start/07_sentry_lidar_foxglove/start.sh --map maps/my_map.yaml --map-pose 3.4,0.6,0
```

常用参数（其余沿用功能6：`-c <配置>`、`--no-camera`、`--no-serial`、`--ws-port`）：

| 参数 | 作用 |
|---|---|
| `--no-lidar` / `--lidar` | 关/开雷达（默认开） |
| `--lidar-ip 192.168.1.12` | 跳过广播发现，直连指定雷达 |
| （默认） | 使用 `maps/my_map.yaml` 预建地图（静态地图定位/导航，不再在线建图） |
| `--map FILE` | 换一张地图：`.yaml` 或 `.pgm`（.pgm 自动找同名 .yaml；ROS map_server 格式） |
| `--map-pose X,Y,YAW` | 地图系初始位姿（米/度，如 `3.4,0.6,0`），不填=首帧自动全局定位 |
| `--no-map` | 不用预建地图，恢复在线建图（原功能7 行为） |
| `--lidar-host 192.168.1.50` | 本机网卡 IP（多网卡时必须指定） |
| `--z-min -0.25` `--z-max 0.65` | 参与建图的高度带（雷达系，米）：排除地面与天花板 |
| `--lidar-flip yz` | 雷达倒装坐标取反轴（默认 `yz`：设备系 z 下/y 右 → x 前/y 左/z 上，地面被高度带滤掉；`none` 关闭） |
| `--self-margin 0.05` | 车体自身反射过滤边距（米）：按实测外廓 0.572×0.536 m + 边距剔除自回波（`0`=仅外廓，`<0` 关闭）；否则高度带会扫到车体/云台形成“周围一圈障碍” |
| `--clearance 0.392` | A\* 净空半径，以底盘中心为圆心（米；默认 `0`=按车体外接圆 `0.392 m`，显式更小仅告警） |
| `--goal-port 9876` | 目标点 UDP 端口（0 = 关闭） |
| `--nav-max-vx 0.8` | 底盘前进速度上限（m/s），视觉侧先限幅一次 |
| `--nav-max-wz 1.5` | 底盘转向角速度上限（rad/s） |
| `--no-nav-send` | 只算/显示速度，**不下发底盘**（安全演练用） |

导航跟踪（`slam2d.Navigator`）：0.55 m 前视纯追踪 + 角度 PD（偏航角速度阻尼），
仅 >86° 大误差原地快转、其余边走边转；路径 A* 贴墙加权走中线并经视线拉直；
规划图按 `grid_ver` 缓存（0.25 s 节流），静态地图不重复跑 A*；每帧刷新 `dist`/到达。

雷达网络（一次性）：给雷达供电 → 网线连电脑 → 有线网卡设到雷达同网段
（雷达默认 192.168.1.1 段，本机可取 192.168.1.50/24）→ 关掉 Livox Viewer
→ 允许 UDP 56000（发现）/56101（应答）/56301（点云）。
启动脚本会先探 3 秒，探不到只警告、不阻断（视觉照常跑）。

> **雷达 IP 不一定是 `192.168.1.1`**：本机实测是 `192.168.1.143`（SN `47MDL9Q0020043`）。
> 发现全靠广播，所以**不用改成 .1 也能用**；想确认现场是哪台：
> `ping 192.168.1.1` 不通就看 `ip neigh show dev <网卡>`，谁在应答就是它。
> 多网卡机器可以用 `--lidar-host 192.168.1.50` 强制只从那张网卡发探测。

---

## 1b. 预建地图导入（`my_map.pgm`，默认启用）

07 默认加载 `New_Start/07_sentry_lidar_foxglove/maps/my_map.yaml`（+ `my_map.pgm`，
424×303 @ 0.05 m，origin `[-8.1, -9.98, 0]`，来自 `cod_-rm2026_-navigation` 的 my_map），
**不再在线建图**，而是把激光对准这张静态地图做 ICP 定位、用地图做 A* 导航：

- 载入时重采样进原有 `600×600 @ 0.10 m`（±30 m）栅格：原图障碍像素覆盖的格必为障碍（薄墙不丢），
  空闲格要求 ≥75% 像素空闲，其余保持未知；**205 灰色按未知处理**（`free_thresh=0.25` 也不当可通行）。
- 地图系 = 原 yaml 的 map 坐标系（`origin`/`resolution`/`yaw` 生效）。**goal 坐标按这张地图系给**
  （不再以雷达开机处为原点）；`/slam/*`、`3D!map`、`/map/image`、`go.py` 全部用同一坐标。
- 首帧自动全局定位（空闲区 0.4 m × 15° 粗搜 + ICP）；对称走廊可能镜像误定位，已知起点建议加 `--map-pose`。
- 静态地图模式不写栅格、每帧只对地图 ICP 定位；雷达重连（`gen` 变）重新加载静态地图（位姿归初值/自动定位），
  不会清空地图。`--no-map` 时才走原来的在线建图（原点=首次定位处、重连清空重建）。
- `/nav/status` 新增 `map_static / map_file / map_origin / map_resolution`，`state` 为
  `定位中(静态地图)` / `地图定位中` / `导航中`。
- `--no-lidar --map ...` 也能加载并显示地图（`/map/image`、`/map/cells` 1.5 s 重发），但无雷达点云不做定位/导航。
- 地图范围须落在 ±30 m 内（本图 21.2×15.15 m）。

---

## 2. 设目的地（三种方式，都发到同一个入口）

```bash
# 1) Foxglove 里：3D!map 面板双击地面 —— 面板的 publish 已配成 /nav/goal
# 2) 命令行 UDP：
echo '{"x":1.5,"y":-0.4}' | nc -u -w0 127.0.0.1 9876
echo '{"clear":true}'     | nc -u -w0 127.0.0.1 9876
# 3) Foxglove 的 Publish 面板：topic=/nav/goal，payload={"x":...,"y":...}
```

坐标系是 **map**：默认预建地图时是 yaml 的 map 坐标系（`origin` 为原点）；`--no-map` 在线建图时才是
「雷达首次成功定位的位置为原点，x 为当时正前方」，单位米。
规划成功后 `/nav/scene` 里出现橙色路径，`/map/image` 上也会画出来，
`/nav/status` 的 `guide` 字段给出"左转 23° · 剩余 3.2 m"这样的文字。

### 2.0 手动点动（不建图、不规划，直接给速度）

台架试底盘、或地图还没建好时用。同一个入口（9876 / `/nav/goal`），只是字段换成 `vx/wz`：

```bash
# 前进 0.25 m/s + 右转 0.15 rad/s，400 ms 后自动停车
echo '{"vx":0.25,"wz":-0.15,"ttl_ms":400}' | nc -u -w0 127.0.0.1 9876
# 想连续走就每 100~200 ms 重发一次（真人遥控就是这么做的）；停发即停
echo '{"stop":true}'                        | nc -u -w0 127.0.0.1 9876
```

- **`ttl_ms` 默认 300，上限 3000**：这是防"最后一条停止指令丢了车还在跑"的死区开关。
- 手动优先于目标点，且**不需要雷达、不需要地图**（台架就是要没地图也能动）；
  过期后自动回落：有目标就继续导航，没目标就 `mode=0`。
- 同样受 `--nav-max-vx` / `--nav-max-wz` 限幅（默认 0.8 / 1.5），电控那边还有第三层限幅。
- 面板上看 `nav_manual` / `nav_manual_left_ms`（还能走多久）与 `nav_why=手动 剩0.3s`。

### 2.1 速度怎么真正送到下位机

```
slam2d.Navigator（A* + 路径跟踪）
  → lidar_bridge 的 nav-out 线程：20 Hz，vx/wz 先限幅
  → UDP 9877 {"mode":1,"vx":0.35,"wz":-0.2}
  → sentry_noros 的 NavLink（串口唯一持有者）
  → 串口写 **38 B 合并帧 'S','X'**：云台 6 槽 + 导航 mode/vx/wz + CRC（一次 write）
```

- **功能7 默认发合并帧**（38 B `'S','X'`），云台与导航同一个包，下位机不用二次切分。
  **电控必须先支持 `'S','X'`**；没改之前把 `_run/control.json` 写成
  `{"frame_mode": "legacy"}`（热加载，不用重启）就退回 29 B + 13 B 分两次写。
  功能5/6 不接导航（`--nav-port=0`），自动走老帧，行为与改动前逐字节一致。
- 合并帧的字段偏移、电控要改的三处、验证方法 → [通信协议.md](通信协议.md) §7.6。

- **云台 6 个 float 的偏移和字节一个都没动**（合并帧里仍是 3/7/11/15/19/23），
  所以 29 B 的 `'S','P'` 帧格式本身没变，只是功能7 默认改发 38 B 的 `'S','X'`；
  13 B 的 `'S','N'` 独立帧只在 `frame_mode=legacy` 时出现（详见 [通信协议.md](通信协议.md) §7）。
- 安全兜底：指令超过 **500 ms** 没更新、或没目标、或已到达（≤0.35 m）、
  **或刚设目标但还没规划出路径**、或串口没数据时，一律发 `mode=0` 停车；
  `serial_live` 为假时一帧都不发。
- 关掉：`start.sh --no-nav-send`（两侧都关，只显示建议速度）。

排查时看 **`Plot!nav` 的三对曲线**（建议 / 下发 / 收到）和 `[run]` 里的
`rx=m1 0.38/0.48 21ms`：`nav_mode` 恒 0 不代表没收到指令，没串口时它本来就不更新，
要对比 `nav_rx_mode`。两者语义见 [通信协议.md](通信协议.md) §7.5。

两路曲线并排看是否贴合：`/nav/vx`（建议）vs `/sentry/nav_vx`（真写进串口的）。

### 2.2 定点移动工具 `go.py`（给坐标就行）

不用记 JSON、不用开 Foxglove。它会发目标 + 订阅 `/nav/status` 打进度，到点自动退出：

```bash
/usr/bin/python3 go.py 1.5 -0.4                  # 走到 (1.5, -0.4)，到点返回 0
/usr/bin/python3 go.py 1.5 -0.4 --timeout 60     # 单点最多 60 秒
/usr/bin/python3 go.py --tour 1,0 1,1 0,1        # 依次走三个点
/usr/bin/python3 go.py --tour 1,0 1,1 --loop     # 巡逻循环
/usr/bin/python3 go.py -i                        # 交互：反复输入 "x y"
/usr/bin/python3 go.py --stop                    # 立刻停车并清目标
```

跑起来长这样（真机实测，雷达在线、串口没接所以车不动）：

```
→ 目标 (0.80, 0.00)
[  2.0s] 位姿( 0.00,-0.00) yaw +0.2°  剩余  0.80m  路径 0.8m  vx+0.53 w+0.05  前行 · 剩余 0.80 m
```

| 退出码 | 含义 |
|---|---|
| 0 | 到达（`dist ≤ 0.35 m`，或服务端报"已到达目标"） |
| 2 | 超时（已自动停车） |
| 3 | 被取消（`--stop`/`Ctrl+C`，默认会清目标停车） |

两个坑已经在工具里处理掉，自己写客户端时要注意：

- **到点后服务端会把 `goal` 清成 `None`**（`Navigator.replan()` 就这么写的），只认
  `goal_dist` 会一直等到超时 —— 必须同时看 `guide == "已到达目标"`。
- **`goal` 变 `None` 既可能是"到达"也可能是"被取消"**，靠 `guide` 区分；而刚发目标时
  状态里还躺着上一条旧状态，所以要先确认 `goal` 对得上才敢信 `goal_dist`。

---

## 3. 数据链

```
Livox Mid-360S ──UDP 56301──> livox_mid360.Receiver（发现/配置/收包，真实 stamp_ns）
    └─ slam2d.Mapper（极角降采样 → 关键帧点-面 ICP → 射线打栅格）
        └─ slam2d.Navigator（A* + 路径跟踪，三重门槛节流重规划）
            └─ lidar_bridge.LidarPublisher ──┐
sentry_noros ──UDP 9870/9874/9875──> bridge（功能6 原逻辑）──┤
lidar_bridge ──UDP 9877 vx/wz──> sentry_noros.NavLink ──串口 13 B 'S','N'──> 底盘
                                                          ├─> Foxglove WebSocket :8765
                                         lidar_bridge ────┘
```

同一个进程、同一个 WebSocket 服务，不额外占端口；没有 ROS。

---

## 4. 话题与面板

| 面板 | 话题 | 内容 |
|---|---|---|
| `3D!map` | `/lidar/points` `/map/cells` `/nav/scene` | 真实点云（map 系）+ 障碍栅格 + 机器人/路径/轨迹/目标；双击设目标 |
| `3D!vision` | `/scene` `/camera/*` `/tf` | 仿 tracker_part：`followTf=gimbal_link` 近景跟随云台；画云台、装甲板、瞄准点、弹道、**PnP 黄色十字 + 距离标签** |
| `Image!map` | `/map/image` | 占据栅格 PNG（未知深灰 / 空闲浅灰 / 障碍近黑 / 路径橙 / 机器人青） |
| `Image!raw` `Image!ann` | `/camera/raw` `/camera/annotated` | 海康原图与标注图 |
| `Plot!lidar` | `/lidar/hz` `/lidar/pts` `/lidar/matched` `/lidar/icp_res` | 点云帧率、投影点数、ICP 内点数、残差 |
| `Plot!pose` | `/slam/x` `/slam/y` `/slam/yaw_deg` `/slam/step_m` | 位姿与单帧位移 |
| `Plot!nav` | `/nav/dist_m` `/nav/path_m` `/nav/vx` `/nav/w` | 距离、路径长度、建议速度 |
| `Plot!sentry` | `/sentry/err_*` `/sentry/cmd_*` `/sentry/gimbal_*` | 视觉跟随误差 |
| `Plot!pnp` | `/sentry/pnp_dist` `/sentry/pnp_gimbal_dist` `/sentry/dist` | **PnP 相机→装甲板中心 / PnP 云台→中心 / EKF 距离**（m） |
| `Plot!perf` `Plot!tx` | `/sentry/fps` `yolo_ms` `loop_ms` `tx_age_ms` `frame_id` `tx_seq` `rx_hz` | 性能与下发记账 |
| `Indicator!*` | `/lidar/online` `/sentry/mode` `camera_ok` `serial_ok` `target_lock` `cmd_fire` | 状态灯 |
| `RawMessages!nav` `RawMessages!raw` `RawMessages!pnp` | `/nav/status` `/sentry/raw` `/sentry/pnp` | 全量 JSON / PnP 汇总 |

布局由 `make_layout.py` 生成（**不是手写 JSON**）：

```bash
/usr/bin/python3 make_layout.py -o Youhua.json --check   # 生成 + schema 校验（21 个面板）
/usr/bin/python3 make_layout.py --tree                    # 只看结构
```

> `Youhua.json` 的视觉部分仿 `tracker_part.json`：左列「标注图 over 3D（近景跟随云台）」，
> 中列「Plot!pnp + RawMessages!pnp」，右列保留雷达 `3D!map + Image!map`；
> 下方是雷达/位姿/导航/视觉/性能/下发曲线与状态灯。

### 4.1 测标定准不准：PnP 装甲板中心距离

`sentry_noros.cpp` 现在把每帧 `Solver::solve()` 里 **solvePnP 直接解出的结果**（不经过 EKF）
也写进 UDP JSON（`/sentry/raw` 和 `/sentry/pnp` 都能看到）：

| 字段 | 含义 |
|---|---|
| `pnp_count` | 本帧 PnP 解算到的装甲板数量 |
| `pnp_dist` | **相机光心 → 装甲板中心**，即 `‖tvec‖`（m） |
| `pnp_gimbal_dist` | 云台原点 → 装甲板中心（m，经过 `R_camera2gimbal/t_camera2gimbal`） |
| `pnp_gimbal_x/y/z` | 最近装甲板中心在云台系坐标（m） |
| `pnp_world_x/y/z` | 最近装甲板中心在世界系坐标（m） |
| `pnp_armors` | 每块已解算装甲板的 `{dist_cam, dist_gimbal, gx,gy,gz, wx,wy,wz, name,type,conf}` |

用法：把装甲板固定在卷尺量好的位置（例如相机正前方 2.000 m），启动 07，
在 Foxglove 的 `Plot!pnp` 看三条曲线是否稳定，或打开下面的 HTML 查看器，
在「实测距离」里填 2.000，直接读 Δ（cm / %）。

### 4.2 实时 HTML 查看器 `viewer.html`（不依赖 Foxglove）

单文件、零外部依赖，直接用浏览器打开 `viewer.html`，连接功能7 的 WS 服务：

```bash
cd New_Start/07_sentry_lidar_foxglove
# 方式一：直接双击/浏览器打开 viewer.html（默认连 ws://127.0.0.1:8765）
# 方式二：起个静态服务（端口不是 8765 时用 ?ws= 指定）
/usr/bin/python3 -m http.server 8000
# 浏览器打开 http://127.0.0.1:8000/viewer.html?ws=ws://127.0.0.1:8765
```

页面上能看到：

- **视觉 3D**：`/scene` 的云台/装甲板/目标/瞄准点/弹道 + 黄色 PnP 十字与 `PNP x.xxx m` 标签（拖拽旋转、滚轮缩放、`r` 复位）；
- **雷达 3D**：`/lidar/points` 点云 + `/map/cells` 障碍栅格 + `/nav/scene` 机器人/路径/目标；
- **导航目标设定**（雷达 3D 卡片下方）：
  - 直接填 `X / Y`（map 系，米）点 **发送目标**；点 **取消目标** 发 `{"clear":true}`；
  - **在雷达 3D 的地面或下方「占据栅格图」上点一下**即可自动填入坐标（只填不发，确认后再点发送）；
    填入后雷达 3D 里画黄色十字预览，服务端确认后变成 `/nav/scene` 的红色目标球；
  - 下方显示 `/nav/status` 的当前目标 / 距目标 / 状态 / 下发 mode；
  - **＋存点位** 把当前 X/Y 存进浏览器 localStorage，之后一键填入；点位右侧 `×` 删除；
  - 实现：走 Foxglove WS 协议的客户端 publish（与 Foxglove 的 Publish 面板同一条路）——
    `{"op":"publish","topic":"/nav/goal","data":{"x":..,"y":..}}` → 服务端 `on_publish`
    → `lidar_bridge.set_goal_text`。雷达未启用（`--no-lidar`）时服务端会忽略目标；
- **PnP 距离看板**：大号数字 `pnp_dist`、`pnp_gimbal_dist`、EKF 距离、云台系 xyz、30 s 曲线；
  填「实测距离」并选对比对象后显示 `Δ = 输出 - 实测 (cm / %)`（绿 ≤2 cm / 黄 ≤5 cm / 红 >5 cm）；
- **图像**：`/camera/annotated`、`/camera/raw`、`/map/image`；
- **原始 JSON**：`/sentry/raw`、`/sentry/pnp`、`/nav/status`；
- 顶部状态灯：WS / MODE / CAM / SER / LOCK / LIDAR / fps / 消息速率。
- WS 端口不是 8765 时改输入框地址，或加 `?ws=ws://127.0.0.1:8766`（看 `_run/ws_port`）。

---

## 5. 时间戳规则（本功能的核心要求）

1. `livox_mid360` 在 `recvfrom` 返回的那一刻取 `time.time_ns()`，作为这一帧的 `stamp_ns`；
2. 由此帧派生出的**所有**消息（点云、栅格图、导航场景、状态、每条曲线）
   header 与 WS 帧时间戳都用这个 `stamp_ns`，不用"发布时刻"；
3. `/nav/status` 额外给 `age_ms`（= 现在 − stamp）和 `stale`，
   界面上一眼能看出是不是在放旧数据；从没来过点云时 `age_ms = null`（不是 0，更不是 1e9）；
4. 视觉侧（功能6）原有字段 `frame_id` / `tx_ts_ms` / `tx_age_ms` 原样保留，
   曲线横轴用 `receiveTime`，所以"图表有时间变化"是真实的。

---

## 6. 「全为真实值」怎么落实

| 要求 | 落实方式 |
|---|---|
| 不造假数据 | 没雷达 → `/lidar/*` 一条都不发，`/lidar/online = 0`，`state = 等待雷达`；没相机 → 图像通道空着 |
| 不混坐标系 | 视觉世界系 `world`（云台原点）与雷达地图系 `map`（雷达原点）**没有标定关系**，因此拆成两个 3D 面板，各自 `followTf` 自己的 frame，不硬拼 |
| 曲线都是测量值 | 每条曲线来自一次真实匹配：点数、内点数、ICP 残差、位移、路径长度…… 没有"计数器动画"式的假信号 |
| 时间可信 | 见第 5 节；`stale=true` 时界面显示的是真实"过期"状态，而不是伪造成正在更新 |
| 点云抽稀 | 超过 `--cloud-max`（默认 8000）等间隔抽稀**真实点**，不插值、不补点 |

> 自检里出现的"合成房间"只存在于 `lidar_selftest.py` 进程内，用来验证算法与打包，
> **永远不进 Foxglove**。

---

## 7. 验证（不需要雷达/相机）

### 7.0 单文件字节调试台

打开 `debug_console.html`（Chrome/Edge）就能：

- 「云台 29 B / 上报 43 B / **导航 13 B**」三种模板，逐字节改，**「+ 追加」在 CRC 之前加任意字节**；
- Web Serial 直连 `/dev/gimbal`（先停 C++），周期下发、自动解 43 B 上行帧、CRC 实时校验；
- 连 `ws://127.0.0.1:8765` 看 07 的 WS 二进制帧，把「订阅 id / 时间戳 / payload」按字节画出来。


```bash
cd New_Start/07_sentry_lidar_foxglove

/usr/bin/python3 lidar_selftest.py            # 建图/规划/点云打包/PNG/场景/状态/协议，7 组共 30 项
/usr/bin/python3 elec_protocol.py --selftest  # 29B/43B 编解码 + CRC 表对拍
/usr/bin/python3 livox_mid360.py --probe 3    # 只探测雷达（0=发现 / 1=没有）

# 起了服务之后，用零依赖探针看通道和实际消息数（没有界面也能判断）
/usr/bin/python3 ws_probe.py -d 5
```

`lidar_selftest.py` 的实测结果（本机）：位姿误差 0.001 m / 24 帧全部成功建图 /
280 个障碍格（8×6 m 房间周长 ÷ 0.1 m）/ A\* 9 点 0.92 m / PNG 1200×1200 / 30 项全通过。

---

## 7.5 看不到相机图像，怎么查

图像这条链是 `C++ → UDP 9874/9875 分片 → 服务端重组 → WS /camera/raw`，四段任意一段断都是空白。
服务端在 Foxglove 连上 8 秒后会**自己判定并打日志**（`_run/viz.log`），照着日志走就行：

| `viz.log` 里的那句 | 断在哪 | 怎么修 |
|---|---|---|
| `服务端一帧图都没收到（img=0/0）` | C++ 没发 | C++ 没跑 / `--img-port` 不是 9874 / `control.json` 里 `publish_images=false` |
| `链路是通的（已收到 N 帧），但 C++ 报 camera_ok=0` | 相机没出帧 | **画面是占位图**，见下 |
| `图在发（N 帧），但没有任何 Image 面板订阅` | 界面没订 | 导入本目录 `layout.json`，或手动选下拉框的 topic |
| `图像正常：已发 N 帧、界面订阅 M 路` | 已经通了 | 还看不到就是面板太小/被折叠 |

**占位图长什么样**：`src/sentry_noros.cpp:363` 的 `placeholder()` 会画三行字，尺寸 960×540：

- 没识别到相机：`NO CAMERA` + `run without --no-camera after plugging the camera`
- 相机在、但拿不到帧：`CAMERA OPENING / NO FRAME` + `device present but no frame yet - check USB bandwidth / exposure`
- 底部固定一句：`degraded: pipeline keeps running, see /status/* topics`

看到这三行**就说明链路没问题，是相机没出帧**——最大嫌疑是相机挂在 USB2 (480M) 口上被带宽压死：
3072×2048 Bayer8 一帧 6.29 MB，6 fps 就是 37.7 MB/s，正好顶满 USB2 上限。
`lsusb -t` 里看到相机在 `480M` 那一档就是它，换 USB3 口即可。

不依赖界面的一键判定（存一帧下来直接看内容）：

```bash
/usr/bin/python3 ws_probe.py -d 4 --save-image /tmp/shots
# /tmp/shots/camera_raw.jpg  camera_annotated.jpg
# 正常是 800×450 的实拍画面；占位图则是深色底 + 上面那几行字
```

---

## 8. 文件说明

| 文件 | 作用 |
|---|---|
| `livox_mid360.py` | Mid-360S 发现/配置/收包；`--probe` 可用于启动前探测；无 psutil 时退回 `ip` 命令 |
| `slam2d.py` | 关键帧点-面 ICP + 占据栅格 + A\* + 路径跟踪；`Mapper.load_map` 支持预建地图（map_server yaml/pgm）静态定位 |
| `maps/my_map.yaml` + `maps/my_map.pgm` | 07 默认预建地图（`--map` 可换，`--no-map` 回在线建图） |
| `robot_model.py` | 实车几何：车体 572.25×536.31×590.86 mm、雷达中心偏后 86.87 mm/离地 511.9 mm；外接圆 0.392 m |
| `nav_scene.py` | 位姿/路径/轨迹/目标 → `foxglove.SceneUpdate`（frame=map，id 固定；车体按真实尺寸画在底盘中心，黄球标雷达中心） |
| `lidar_bridge.py` | 发布器：点云/栅格/地图 PNG/导航场景/状态/曲线；目标点 UDP 入口 |
| `foxglove_sentry.py` | 功能6 的桥 + 雷达集成（`--lidar/--no-lidar` 等参数） |
| `scene3d.py` | 视觉世界系 3D（原样沿用功能6） |
| `make_layout.py` | 生成 `Youhua.json`（21 面板：视觉仿 tracker_part + 保留雷达 + PnP 距离） |
| `viewer.html` | 单文件实时查看器（直连 WS：3D 视觉/雷达 + PnP 距离对比 + 导航目标点选/发送 + 图像 + 曲线 + 原始 JSON） |
| `elec_protocol.py` | 我↔电控 29B/43B 编解码 + CRC + 监听/回放工具 |
| `通信协议.md` | 通信协议文档（字段表、时序、故障对照、导航缺口） |
| `start.sh` `start_hik.sh` `gen_config.py` | 启动与配置生成（沿用功能6，加了雷达选项） |
| `ws_probe.py` `ws_grab.py` | 零依赖通道/图像探针（沿用功能6） |

---

## 9. 已知限制

- 二维平面假设：需要雷达**水平**安装、缓慢移动；大角度倾斜、快速旋转会掉定位；
- 没有 IMU 去畸变、没有回环校正、不跨楼层；地图 60×60 m（600 格 × 0.1 m）用完为止；
- 点云中断超过 8 s 会自动重新发现设备：在线建图模式（`--no-map`）**重连后地图从零重建**；预建地图模式重新加载地图（位姿回到初值/自动定位）；
- 预建地图固定不变、不写回；地图文件需是 ROS map_server 格式且范围在 ±30 m 内；
- 导航只给建议速度，底盘驱动需要电控扩帧（见 [通信协议.md](通信协议.md) 第 7 节）。
