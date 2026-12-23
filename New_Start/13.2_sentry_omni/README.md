# 功能 13.2：13.1 副本 + 4 轮全向轮底盘适配（平移不旋转车体）

> 目录：`New_Start/13.2_sentry_omni/`
> 运行目录：`_run/13.2_omni/`
> 启动脚本：`New_Start/13.2_sentry_omni/start.sh`
>
> 复制自功能 13.1，全部功能（全参数热调参 / 预建地图导入与运行时地图管理 / PlotJuggler 6 页签 /
> 二值化预览等）原样保留；在此基础上适配 **4 轮全向轮（正方形四顶点布局）底盘**：
>
> - 导航默认**纯平移不旋转车体**：`Navigator(holonomic=True)` 输出车体系 `(vx, vy)`，`wz` 恒 0，
>   到点即停，不再原地旋转/打转（`slam2d.py`）；`--nav-rotate` 可回退 13.1 差速转向行为。
> - 串口新增 **42 B 全向合并帧 `'S','Y'`**（云台 + `nav_mode/vx/vy/wz`，`io/gimbal/gimbal.hpp/.cpp`、
>   `src/sentry_noros.cpp`），`start.sh` 自动在 `control.json` 写入 `"frame_mode": "omni"`；
>   电控未支持 `'S','Y'` 前可把 `frame_mode` 改为 `merged`（38 B 无 vy）或 `legacy` 热回退。
> - 新增 `--nav-max-vy`（默认 0.8 m/s，车体左为正）、`--nav-rotate`；手动点动支持 `vy`；
>   `/nav/status` 新增 `vy / holonomic / nav_tx_vy`；`/nav/vy`、`/sentry/nav_vy` 上报。
>
> 与功能 7 / 13 / 14 的运行目录隔离，但 `9870 / 9874 / 9875`（C++ 写死）不能同时跑两个哨兵进程。

---

## 1. 快速开始

```bash
cd /home/feihu/sp_vision_25

# 默认：视觉 + 雷达 + 预建地图 maps/my_map.yaml + Foxglove 桥接 + 相机满速
bash New_Start/13.2_sentry_omni/start.sh

# 只自检（不启动；会打印 USB 协商速率、雷达探测结果等）
bash New_Start/13.2_sentry_omni/start.sh --check

# 不接雷达（等价功能 6，只跑视觉）
bash New_Start/13.2_sentry_omni/start.sh --no-lidar

# 不用地图：一直扫描模式（只持续采集/推送实时点云，不建图/不定位/不导航）
bash New_Start/13.2_sentry_omni/start.sh --no-map

# 换地图 / 指定地图文件夹 / 指定初始位姿
bash New_Start/13.2_sentry_omni/start.sh --maps-dir New_Start/13.2_sentry_omni/maps
bash New_Start/13.2_sentry_omni/start.sh --map maps/my_map.yaml --map-pose 3.4,0.6,0

# PlotJuggler 4：交互终端默认询问 [y/N]；也可显式指定
bash New_Start/13.2_sentry_omni/start.sh --plotjuggler   # --pj 同义
bash New_Start/13.2_sentry_omni/start.sh --no-plotjuggler # --no-pj 同义
```

启动后终端会打印调参页面与查看器地址（端口以实际打印为准，8765 被占用会自动顺延）：

```text
调参：file:///home/feihu/sp_vision_25/New_Start/13.2_sentry_omni/tune.html?ws=ws://127.0.0.1:8765
查看器：file:///home/feihu/sp_vision_25/New_Start/13.2_sentry_omni/viewer.html?ws=ws://127.0.0.1:8765
```

### 常用启动参数

| 参数 | 说明 |
|---|---|
| `-c NAME` / `--config NAME` | 换配置（`configs/NAME.yaml`，可写路径） |
| `--device CPU/GPU` | 透传给 `gen_config.py` 的推理设备（本机无 GPU 插件时必须 CPU） |
| `--com-port DEV` | 透传给 `gen_config.py` 的串口设备（默认 `/dev/gimbal`） |
| `--usb-throughput MBPS` | 相机吞吐上限 MB/s；`0` = 关闭限制跑满带宽（默认） |
| `--usb-fps FPS` | 相机帧率上限 fps；`0` = 相机自动最大（默认） |
| `--usb-pixel-format FMT` | 像素格式，默认 `BayerRG8`（1 字节/像素最省带宽） |
| `--usb-roi WxH` | ROI 居中裁切分辨率，`0x0` = 全幅 3072×2048；如 `1920x1080`、`1280x720` |
| `--no-usb-max` | 不写 `usb_*` 参数（相机沿用当前设置，等价功能 7） |
| `--lidar-ip IP` | 跳过广播发现，直连指定 Mid-360S IP |
| `--lidar-host IP` | 强制本机网卡 IP（多网卡时指定，如 `192.168.1.50`） |
| `--z-min / --z-max` | 障碍点高度带（雷达系，米；默认 `-0.25 ~ 0.65`） |
| `--lidar-flip AXES` | 雷达倒装坐标取反轴（默认 `yz`）：设备系实测 z 向下、y 向右，翻转后 x 前/y 左/z 上；`none`=不翻转 |
| `--lidar-yaw DEG` | 翻转后绕 z 轴旋转角度（默认 `0`）；命令前进却实际向右走说明雷达 x 轴相对车头差 90°，填 `90`（若反向则 `-90`） |
| `--self-margin M` | 车体自身反射过滤边距（米，默认 `0.05`）：按实测车体外廓 0.572×0.536 m + 边距在雷达系剔除自回波（`0`=仅外廓，`<0` 关闭） |
| `--clearance M` | A* 规划净空半径，以**底盘中心**为圆心（米；默认 `0` = 按车体水平外接圆 `0.392 m`；小于 `0.392` 仅告警） |
| `--maps-dir DIR` | 预建地图文件夹（默认 `New_Start/13.2_sentry_omni/maps`） |
| `--map FILE` | 显式指定预建地图 `.yaml` / `.pgm`；不指定时用 `<maps-dir>/my_map.yaml` |
| `--map-pose X,Y,YAW` | 地图系初始位姿（米/度，如 `3.4,0.6,0`）；不填 = 首帧自动全局定位 |
| `--no-map` | 不用地图：一直扫描（持续采集并推送实时点云，不建图/不定位/不规划/不导航；`tune.html` 里仍可随时导入地图切静态模式） |
| `--goal-port PORT` | 目的地 UDP 端口（默认 `9876`，`0` = 关闭） |
| `--nav-port PORT` | 视觉下发导航速度给 C++ 的 UDP 端口（默认 `9877`，`0` = 关闭） |
| `--nav-serial DEV` | **可选直发底盘串口**：shaobing 导航仓 `rm_serial_driver` 59 B `SendPacketVision`（帧头 `0xA5`，`linear_x@45 / linear_y@49 / angular_z@53` 均 ×8，`angular_z=-wz*8`，CRC16@57，115200 8N1）；**默认空=关闭**，13.2 只走 C++ 42 B `'S','Y'`；显式传 `/dev/ttyUSB0` 才额外直发 |
| `--nav-vx-sign ±1` | 底盘前后轴映射（默认 `-1`）：当前实车左右已正确、前后相反，因此只反发最终 `vx`；`vy/wz` 不变。若前后已正确传 `1`，也可在 `tune.html` 热切 |
| `--no-nav-send` | 只计算/显示速度，不向底盘下发（安全演练） |
| `--nav-max-vx M/S` | 底盘前进速度上限（默认 `0.8`） |
| `--nav-max-vy M/S` | 全向横移速度上限（默认 `0.8`，车体左为正） |
| `--nav-max-wz RAD/S` | 底盘转向角速度上限（默认 `1.5`） |
| `--nav-rotate` | 车体朝向（大 yaw）**不固定**：回退 13.1 差速转向（vy=0，靠 wz 转车体）；默认固定：全向平移（wz=0，不转车体）。运行中可在 `tune.html` 导航组「车体朝向固定（大 yaw）」热切（`control.json` 的 `nav_fix_yaw`，有值时优先于本参数） |
| `--ws-port PORT` | 指定 Foxglove 可视化端口（不指定时 8765 被占自动顺延） |
| `--plotjuggler` / `--no-plotjuggler` | 直接启动并连接 PlotJuggler / 不启动也不询问（`--pj`、`--no-pj` 同义） |
| `--pj-ws-port PORT` | PlotJuggler 专用精简 WS 端口（默认 `8767`，被占自动顺延） |
| `--no-foxglove` | 只跑哨兵，不开可视化服务 |
| `--no-camera` | 强制无相机（黑图，用于验证链路） |
| `--no-serial` | 强制虚拟云台（不发串口） |
| `--check` | 只自检，不启动 |

### 运行目录 `_run/13.2_omni/`

运行文件都放在这里（与功能 7 / 13 / 14 互不覆盖）：

```text
sentry.run.yaml          本次运行配置（gen_config.py 生成；启动项覆盖已合并）
control.json             调参覆盖（tune.html / WS publish 写入；C++ 200ms 内热加载）
startup_overrides.yaml   启动项覆盖（下次 start.sh 生成运行 yaml 时生效）
ws_port / pj_ws_port     实际使用的可视化端口 / PlotJuggler 专用 WS 端口
layout.log / viz.log / pj.log
```

---

## 2. 预建地图与运行时地图管理

13.2 默认加载 `New_Start/13.2_sentry_omni/maps/my_map.yaml`（+ `my_map.pgm`，
424×303 @ 0.05 m，origin `[-8.1, -9.98, 0]`，ROS `map_server` 格式），
**默认不做在线建图**，而是把雷达点云与静态地图做 ICP 定位，并用地图做 A* 规划/导航。

### 2.1 启动时配置

| 参数 | 说明 |
|---|---|
| （默认） | 加载 `<maps-dir>/my_map.yaml`（静态地图定位/导航） |
| `--maps-dir DIR` | 地图文件夹（默认 `New_Start/13.2_sentry_omni/maps`）；未显式 `--map` 时默认加载 `<maps-dir>/my_map.yaml` |
| `--map FILE` | 换一张地图：`.yaml` 或 `.pgm`（`.pgm` 自动找同名 `.yaml`）；支持 `image/resolution/origin/negate/occupied_thresh/free_thresh` |
| `--map-pose X,Y,YAW` | 地图系初始位姿（米/度）；不填 = 首帧自动全局定位 |
| `--no-map` | 不用地图：**一直扫描模式**（持续采集并推送实时点云，不建图/不定位/不规划/不导航；桥接参数别名 `--scan-only`） |

### 2.2 运行中地图管理（`tune.html`「地图管理」卡片，实时生效）

页面顶部新增「地图管理」卡片，**无需重启哨兵或桥接**：

- **地图文件夹**：显示/输入地图目录（`.yaml/.pgm`），点「应用文件夹并刷新」立即切换并重新扫描目录
  （同名 `.yaml` 优先，下拉列表只列 `.yaml` 一项；无同名 yaml 的 `.pgm` 也单独列出）；
- **选择地图**：下拉选择当前文件夹内的地图文件，可选填初始位姿 `x,y,yaw_deg`（留空 = 首帧自动全局定位），
  点「导入所选地图」立即切换为静态地图 ICP 定位；
- **清除地图（清空栅格/位姿/目标）**：清空栅格、ICP 参考点、位姿、航迹与导航目标；
  默认启动回到在线建图，以 `--no-map` 启动则回到一直扫描模式；同时向 Foxglove 发布空地图，
  清掉旧地图与障碍点图层；不影响哨兵视觉线程与串口；
- 卡片实时显示当前模式（静态地图定位/在线建图/一直扫描）、状态、当前地图文件、origin、分辨率、位姿、
  障碍/空闲格数以及最近一次操作结果/错误提示；
- 导入失败（文件不存在、位姿格式不对、地图解析失败）会保留当前地图并显示错误原因。

对应的 WebSocket publish 接口（Foxglove Publish 面板也可直接发）：

| Topic | JSON |
|---|---|
| `/map/control` | 见下方「地图工作台」完整命令表（含 `list/set_dir/load/clear/view/wp_*/tour_*/auto_map_*/export`；省略 `action` 时按 `clear`/`dir`/`file` 自动推断） |
| `/map/load` | `{"file":"my_map.yaml","pose":"3.4,0.6,0"}`（`pose` 可省略） |
| `/map/clear` | `{}` |

状态同时体现在：

- `/tuning/state` 的 `map` 字段（4Hz，包含 `maps_dir / maps / static / file / name / origin / resolution / pose / state / cells_obs / cells_free / msg / msg_ok / msg_at` 及工作台字段）；
- `/map/status`（JSON，地图命令/状态变化时发布）；
- `/nav/status` 的 `map_static / map_file / map_origin / map_resolution` 及工作台字段。

### 2.2.1 地图工作台（`tune.html`「地图管理」卡片下半部分，实时生效）

「地图管理」卡片下半部分是**地图工作台**：显示 `/map/image` 画布，点地图即可标记点位，
可切换建图显示模式、按点位顺序巡逻、自动移动建图、导出地图。全部无需重启，点位/显示模式/
自动建图速度持久化在 `<maps-dir>/waypoints.json`（随地图文件夹走，重启恢复）。

- **建图显示模式**（只换渲染，不改后端 SLAM）：
  - `grid` 栅格：未知=深灰、空闲=浅灰、障碍=近黑（默认）；
  - `cost` 代价：A* 贴墙代价热力图（蓝→绿→黄→红，离障碍越近代价越高；净空不足/障碍暗黑）；
  - `cloud` 点云：map 系真实点云投影（青黄点，障碍淡灰作底）。
- **标记点位**：点地图画布任意位置追加一个点位（map 系坐标，画布 ±30 m，序号按点击顺序）；
  列表支持上移/下移/删除/设为目标/清空；点位按序连线并编号绘制在 `/map/image` 上，巡逻中当前点高亮。
- **按点位顺序走**：从 #1 起依次 `nav.set_goal`，到点（或单点 90 s 超时）自动切下一个；
  可勾「循环」；走完非循环自动停车；手动 `/nav/goal`、`clear`、导入/清除地图或自动建图会退出巡逻。
- **自动移动建图**：在线建图模式下自动找 frontier（可通行空闲格 ∩ 紧邻未知区，净空只相对真实障碍
  `grid>0` 算），按 0.5 m 桶聚类选最近/信息量大的边界，逐点探索直到无未知边界；
  速度由「速度 m/s」框控制（0.10~2.0 m/s，默认 0.45），仅在自动建图时把下发速度限到此值，
  与按序巡逻/手动目标互斥；渲染图上品红菱形标出当前探索目标。
- **导出地图**：把当前栅格导出为 ROS `map_server` 格式 `<name>.pgm` + `<name>.yaml`
  （600×600 @ 0.10 m，origin `[-30.05, -30.05, 0]`，导出再导入逐格一致），并附 `<name>.waypoints.json`
  保存标记点位；三文件落在 `<maps-dir>`，刷新列表后可立即在「导入所选地图」加载。

`/map/control` 工作台命令（都支持 `action` 字段）：

| `action` | JSON 参数 | 作用 |
|---|---|---|
| `view` | `{"mode":"grid\|cost\|cloud"}` | 切换显示模式 |
| `wp_add` | `{"x":1.0,"y":0.5}` 或 `{"point":[1.0,0.5]}` | 追加点位 |
| `wp_set` | `{"points":[[x,y],...]}` | 全量替换点位 |
| `wp_del` | `{"index":0}` | 删除指定序号点位 |
| `wp_move` | `{"index":1,"delta":-1}` 或 `{"to":0}` | 调整顺序 |
| `wp_clear` | `{}` | 清空点位并停巡逻 |
| `tour_start` | `{"loop":false}` | 按点位顺序巡逻 |
| `tour_stop` | `{}` | 停止巡逻并清目标 |
| `auto_map_start` | `{"speed":0.45}` | 启动自动探索建图（速度可省） |
| `auto_map_stop` | `{}` | 停止自动建图 |
| `auto_map_speed` | `{"speed":0.45}` | 热调自动建图速度 |
| `export` | `{"name":"my_map"}` | 导出栅格+.yaml/.pgm+点位 |

状态字段（`/map/status`、`/nav/status`、`/tuning/state.map` 均有）：
`map_view / waypoints / tour_active / tour_index / tour_loop / auto_map_active / auto_map_speed / auto_map_target`。

### 2.3 一直扫描模式（`--no-map`）

`--no-map` 不再做在线建图，而是进入**一直扫描**：雷达持续采集，每来一帧点云就实时推送
`/lidar/points`（不受默认 `cloud_fps=6Hz` 抽频限制；点云仍是按 `cloud_max` 抽稀后的真实点），
状态显示 `扫描中（--no-map 仅实时扫描）`，`/nav/status` 的 `scan_only=true`、`map_static=false`：

- **不建图**：不写占据栅格、不维护 ICP 参考点（`/map/cells` 为空、栅格全未知）；
- **不定位**：位姿恒为 `(0,0,0)`，点云保持在雷达/开机坐标系下（不做 map 系变换）；
- **不导航**：`/nav/goal` 目标会被忽略并提示错误；手动点动（`{"vx":..,"wz":..}`）仍然可用；
- 设备重连（`gen` 变化）后保持一直扫描，不会清空或重建地图；
- 运行中在 `tune.html`「地图管理」导入预建地图即可切到静态地图定位；
  之后再点「清除地图」会回到一直扫描（因为启动时带了 `--no-map`）；若不带 `--no-map` 启动且清图，则回到在线建图。

### 2.4 行为与注意

- 加载地图时重采样进固定 `600×600 @ 0.10 m`（±30 m）栅格：
  - 原图障碍像素覆盖的格必为障碍（0.05 m 薄墙重采样到 0.1 m 不会丢失）；
  - 一个 0.1 m 格需 ≥75% 像素为空闲才算空闲，其余保持未知；
  - **205 灰色显式按未知处理**（避免 `free_thresh=0.25` 把未探索区误判成可通行）。
- 地图坐标系 = 原 yaml 的 map 坐标系（`origin`/`resolution`/`yaw` 生效）：
  - **goal 坐标按这张地图的 map 坐标系给**（不再以雷达开机处为原点）；
  - `/slam/x,y,yaw_deg`、`3D!map`、`/map/image`、`go.py` 等全部用同一坐标。
- 首帧自动全局定位：空闲区 0.4 m × 15° 粗搜 + ICP 精配；
  对称走廊可能镜像误定位，已知起点时建议用 `--map-pose` 或 UI 初始位姿。
- 定位状态下每帧对地图 ICP（单帧位移上限 0.65 m、残差中位数 ≤0.2 m；不满足则该帧不更新位姿）。
- 雷达重连（设备代数 `gen` 变化）时：静态地图模式重新加载当前静态地图（位姿回到初值/重新自动定位）；
  在线建图模式 / 已清除状态则重建空地图；`--no-map` 一直扫描模式保持扫描。
- `--no-lidar --map ...` 也能加载并显示地图（`/map/image`、`/map/cells` 约 1.5 s 重发一次，晚连上的
  Foxglove 也能看到），但没有雷达点云就不做定位/导航（手动点动仍可用）。
- 地图范围须落在 ±30 m 内（本图 21.2×15.15 m 没问题）。
- **车体几何（`robot_model.py`，实测）**：车身 572.25×536.31 mm、整车高 590.86 mm；
  雷达中心离地 511.9 mm、相对底盘中心前后 **-86.87 mm**（偏后）、左右 0。
  `mapper.pose` 仍是雷达中心位姿；A* 起点/终点、到达判定、`/nav/dist_m` 与 3D 车体
  统一换算到**底盘中心**（`Mapper.base_pose()`），净空默认取车体水平外接圆半径
  `hypot(572.25/2, 536.31/2) = 0.392 m`；`nav_scene` 按真实尺寸画车体+线框，并画黄球
  标出雷达中心；`/map/image` 画底盘中心足迹矩形+雷达点；`/nav/status` 增加
  `base_pose` / `clearance` / `robot_size` / `lidar_offset`。
- **自反射过滤**：雷达中心 511.9 mm 低于整车高 590.86 mm，原高度带 `-0.25~0.65` 会收到
  车体/云台上沿的回波，在地图与 3D 点云里形成围住机器人的一圈“障碍”，让规划认为
  周围全被挡住。`livox_mid360.keep_cloud_points` 与 `slam2d.project` 按 `robot_model`
  的实测外廓 + `--self-margin`（默认 0.05 m）剔除雷达系车体框内回波；`--self-margin`
  可调（>0.05 更狠剔除，0 仅剔除外廓内，<0 关闭）。
- **倒装与地面**：实测雷达倒装（设备系 z 向下、y 向右，地板在设备系 z≈+0.50 m），
  原高度带会把它当障碍，形成围住机器人的一圈点。`livox_mid360.convert_cloud_frame`
  默认 `--lidar-flip yz` 翻成 x 前/y 左/z 上，地面 z≈-0.50 m 被 `z_min=-0.25` 滤掉；
  3D 点云发布 z 加上雷达离地高 0.5119 m（地面=0，与机器人/路径同系）。
- **路径规划/跟踪优化**：A* 规划图（EDT）按 `grid_ver` 缓存 + 0.25 s 节流，
  贴墙坐标加权走走廊中线，出口视线拉直（`slam2d._smooth_cells`）；跟踪改为
  0.55 m 前视纯追踪 + 角度 PD（偏航角速度阻尼），只在 >86° 时原地快转（其余边走边转），
  小角度 1.4° 死区防抖；每帧刷新 `dist`/到达判定，静态地图不反复跑 A*。
  雷达收包改为帧末一次性翻转+过滤（每包不再跑 numpy），避免拖慢 2 kHz 收包循环。

---

## 3. 实时调参 UI

### 3.1 全参数调参页面 `tune.html`（推荐）

打开终端打印的 `tune.html?ws=ws://127.0.0.1:<端口>`。

#### 顶部实时状态
来自 `/sentry/raw`：模式、处理 fps / 接收 rx_hz、耗时、目标与锁定、瞄准/开火/弹量、
云台 yaw/pitch 指令与实际误差、串口/相机/帧有效、相机 fps/带宽/分辨率、
USB 协商速率/代数/链路/吞吐上限、曝光/增益/像素格式等。

#### 可选图像预览与帧率（默认关闭，不订阅不占带宽）
页面顶部「实时图像预览」卡片：

- **原始图像**：打开后订阅 `/camera/raw`（C++ `img_fps` 节拍）；
- **二值化图像**：打开后订阅 `/camera/binary`，由桥接按当前生效 `threshold`
  （`control.json` 的 `yaml` 覆盖优先，否则运行 yaml）用 `BGR2GRAY + THRESHOLD_BINARY` 实时生成
  （需要 `cv2` 与 `numpy`，缺失时仅该预览不可用）；
- 实时显示 **原始图像 fps**、**二值化 fps**、**YOLO 反馈 fps**（`/sentry/raw` 实测频率），
  并与 `img_fps` 设定值对照；关闭开关会主动退订，超时无帧会给出排查提示。

#### 地图管理
见第 2.2 节。

#### `control.json` 全部 37 项（热生效）
改动以增量 publish 写入 `control.json`，`sentry_noros` 200ms 内热加载：

- **算法**：`yolo_conf / ekf_accel_var / ekf_angular_var / ekf_meas_scale /
  min_detect_count / max_temp_lost / delay_time / yaw_offset_deg / pitch_offset_deg / shoot_gate_deg`
- **运行**：`mode_override / fire_enable / bullet_speed_sim / sim_yaw_deg / sim_pitch_deg /
  sim_sweep / img_fps / jpeg_quality / img_max_side / publish_images`
- **导航与帧**：`nav_enable / nav_fix_yaw / nav_vx_sign / nav_max_vx / nav_max_vy / nav_max_wz / nav_timeout_ms /
  nav_rate_hz / tx_rate_hz / frame_mode / ros2_enable`
  - `nav_fix_yaw`（bool，默认 true）：运动选项**车体朝向（大 yaw）是否固定**——true=移动时车体朝向固定，只全向平移（vx/vy，wz=0）；false=不固定，回退差速转向（vy=0，靠 wz 转车体）。改后由 `lidar_bridge.set_nav_fix_yaw()` 立即热切（无需重启，路径保留），`/nav/status` 增 `nav_fix_yaw / nav_fix_yaw_src`。
  - `nav_vx_sign`（枚举 `-1/1`，默认 `-1`）：实车轴映射。规划器内部仍定义 `+vx=车体前方`，只在真正下发前把 `vx` 乘以此符号；当前左右已对、前后反，所以默认 `-1`，`vy/wz` 不动。`tune.html` 改后立即生效，`/nav/status` 显示 `nav_vx_sign / nav_vx_sign_src`。
- **相机**：`camera.exposure_ms / gain / throughput_mbs / max_fps / roi_w / roi_h`

界面显示**当前生效值**（不显示 -1 哨兵），并标注来源：
`调参覆盖`（control.json）/ `yaml 默认` / `相机当前`（`/sentry/raw` 实时回显）/ `代码默认` / `跟随电控`。
- `delay_time` 会提示 yaml 里的高速/低速默认值；`yaw_offset_deg` / `pitch_offset_deg` 会叠加 yaml 基础偏角显示总偏角；
- 数值不夹紧：允许任意有限数值（int 项取整），滑块仅作参考；
- 服务端 `tune_schema.sanitize(clamp=False)` 校验类型（bool 必须是 true/false 等），防止 C++ `j.value()` 类型错误崩进程。

已知限制/提示：
- `shoot_gate_deg` 当前 C++ 无消费点（提示里显示 yaml 实际 `first_tolerance / second_tolerance`）；
- `frame_mode` 仅启动时决定通信帧格式；
- `camera.exposure_ms / gain` 设为 `>0` 后无法通过 JSON 回到「不改」（`-1`），需要重启；曝光/增益改动会实时下发海康 SDK 并从 `/sentry/raw` 回显。

#### `sentry.yaml` 除标定外全部可热覆盖（30 项）
写入 `control.json` 的 `yaml` 段，C++ 200ms 内生效，删掉覆盖即恢复 yaml 原值：

- **检测**：`threshold / use_traditional / use_roi / roi.{x,y,width,height} /
  max_angle_error / min_lightbar_ratio / max_lightbar_ratio / min_lightbar_length /
  min_armor_ratio / max_armor_ratio / max_side_ratio / max_rectangular_error / enemy_color`
- **跟踪 / 瞄准 / 开火**：`min_detect_count / max_temp_lost_count / outpost_max_temp_lost_count /
  yaw_offset / pitch_offset / comming_angle / leaving_angle / left_yaw_offset / right_yaw_offset /
  decision_speed / high_speed_delay_time / low_speed_delay_time /
  first_tolerance / second_tolerance / judge_distance / auto_fire`

已有 `control.json` 原字段覆盖的 yaml 键仍用原字段优先：
`min_confidence ↔ yolo_conf`、`min_detect_count`、`max_temp_lost_count ↔ max_temp_lost`、
`high/low_speed_delay_time` 可被 `delay_time` 统一覆盖、`yaw_offset/pitch_offset` 另有叠加量。

#### 启动项（下次启动生效）
`sentry.yaml` 中仅启动时读取的参数（如 `yolo_name`、`classify_model`、`yolo*_model_path`、`device`、
`camera_name`、`vid_pid`、`com_port`、`image_*`、`fov_*`、`usb_*`、`can_*`、`mode`、`quaternion_canid` 等 22 项）
可在页面编辑，写入 `_run/13.2_omni/startup_overrides.yaml`，下次 `start.sh` 生成运行 yaml 时由
`gen_config.py` 合并生效（当前进程不变）；删除该文件即恢复 `configs/sentry.yaml` 原值。

标定参数不可在页面调：`camera_matrix`、`distort_coeffs`、`R_gimbal2imubody`、`R_camera2gimbal`、`t_camera2gimbal`
（导出也不含）。

#### 卡尔曼调试 · 预测计算
输入距离、速度、转速、弹速、延时、噪声、机动强度等，计算 `t_fly`、`t_lead`、平移提前量/提前角、旋转提前角；
按 `target.cpp` 同款 Piecewise White Noise 模型做简化预测仿真，遍历 `(v1, v2, R×)` 给出推荐的
`ekf_accel_var / ekf_angular_var / ekf_meas_scale` 与参考 `delay_time`，可一键应用。

#### 导出 YAML / 预设 / 重载
- **导出 YAML**：下载 `tune13_YYYYMMDD_HHMMSS.yaml`，包含 `control:`（全部生效值 + 原键名/来源注释）、
  `yaml:`（相关 yaml 原始键只读参考）、`startup_overrides:` 段，以及运行/源 yaml 与路径信息；
- **预设**：EKF 更稳/更灵敏、偏角归零、开关火、相机满速、限 30fps、ROI 1920×1080、ROI 全幅、曝光 0.8ms；
- **重新载入磁盘值**：丢弃本地未同步改动，重读 `control.json / yaml / startup`。

#### 底层协议
页面通过 Foxglove WS 协议 publish：

```json
{"op":"publish","topic":"/tuning","data":{"ekf_accel_var":200,"camera":{"max_fps":30}}}
```

`tune132_bridge.py` 在 13 的 `foxglove_sentry.py` 上做薄封装：
- 写入前从磁盘重读 `control.json`（避免覆盖外部修改）；
- 写入前用 `tune_schema` 校验类型（不夹紧）；
- 以 4Hz 广播 `/tuning/state`（`control` + `yaml` 原值 + `config` + `startup` + `map`）；
- 运行 yaml 变化自动重读；
- 保留 `/camera/tune`、`/nav/goal`、`/tuning`、`/startup` 等原通道，新增 `/map/control`、`/map/status`。

### 3.2 `viewer.html` 相机传输面板

打开 `file:///home/feihu/sp_vision_25/New_Start/13.2_sentry_omni/viewer.html?ws=ws://127.0.0.1:<端口>`，
图像行有 4 个面板：标注图 `/camera/annotated`、相机原图 `/camera/raw`、
**二值化图 `/camera/binary`**（桥接按当前生效 `threshold` 对原图 BGR2GRAY + THRESHOLD_BINARY
现算，阈值在 `tune.html` 的「二值化阈值」改；需经 `tune132_bridge.py` 启动，`cv2/numpy` 缺失时该面板显示无图像）、
占据栅格图 `/map/image`。
左侧「相机传输 / USB 链路」卡片可实时拖动：

- **吞吐上限 MB/s**：`0` = 最大；该相机无 `DeviceLinkThroughputLimit` 节点时自动禁用并说明；
- **帧率上限 fps**：`0` = 相机自动最大；
- 按钮「最大性能（不限速）」「应用滑块」「刷新状态」；
- **ROI 预设**：全幅 3072×2048、1080p 1920×1080、720p 1280×720，或自定义 W×H 输入。
  ROI 为**居中裁切**（非像素合并）：缩小视场换帧率，采集线程会短暂停流重开（约 0.3s 黑帧）。

页面同样发 `/camera/tune`：

```json
{"op":"publish","topic":"/camera/tune","data":{"camera":{"throughput_mbs":0,"max_fps":0}}}
```

写入 `_run/13.2_omni/control.json` → `sentry_noros` 200ms 内热加载 → 采集线程 `MV_CC_Set*` 下发相机 →
下一帧 `/cam/stats` 回显。

### 3.3 Foxglove 面板

- 布局：`Youhua.json`（推荐，24 个面板，由 `make_layout.py` 生成并校验）或 `layout.json`。
  Foxglove 中 **Layouts → Import from file** 导入，数据源连 `ws://127.0.0.1:<端口>`；
  13.2 在功能 7 的 21 个面板基础上新增 `Plot!cam`（采集 fps / 生效上限 / 设定 / 带宽）、
  `Plot!imu`（47B MCU 时间戳间隔 / 到达年龄 / 帧率 / 图像-IMU 对齐）和
  `RawMessages!cam`（`/cam/stats` 全量 JSON）；含建图面板 `3D!map`（双击地面设目的地）、
  `Image!map`、`Plot!lidar`、`Plot!pose`、`Plot!nav`（建议 vx/vy/w、C++ 实际下发与收到的 vx/vy/wz）、
  `Indicator!lidar`、`RawMessages!nav` 等。
- 也可在 Foxglove Publish 面板直接发：
  - `/tuning`：`{"ekf_accel_var":200,"camera":{"max_fps":30}}`（或带 `"yaml":{...}` 热覆盖）
  - `/camera/tune`：`{"camera":{"throughput_mbs":0,"max_fps":0}}`
  - `/nav/goal`：`{"x":1.5,"y":-0.4}` 或 `{"clear":true}`；手动点动 `{"vx":0.25,"vy":0,"wz":0,"ttl_ms":400}`（全向轮可给 `vy` 横移）
  - `/map/control`、`/map/load`、`/map/clear`：见第 2.2 节

### 3.4 命令行直接改 `control.json`

```bash
# 限制到 30 fps
echo '{"camera":{"max_fps":30}}' > _run/13.2_omni/control.json
# 恢复最大
echo '{"camera":{"max_fps":0,"throughput_mbs":0}}' > _run/13.2_omni/control.json
```

---

## 4. PlotJuggler 4 实时曲线（可选）

`start.sh` 在交互终端会询问：

```text
启动 PlotJuggler 4 并自动连接（6 个曲线页签）？[y/N]
```

输入 `y` 或加 `--plotjuggler` / `--pj`：若 PlotJuggler 没开则自动启动 `plotjuggler4 --mcp`，
通过其 **Foxglove Bridge** 插件连接 `ws://127.0.0.1:<pj端口>`（默认 8767，被占自动顺延，实际端口写
`_run/13.2_omni/pj_ws_port`），并自动建 6 个曲线页签：

| 页签 | 主要曲线 |
|---|---|
| **航向角预测与跟随（yaw/pitch）**（单独一页） | `pred_yaw_deg / cmd_yaw_deg / gimbal_yaw_deg / err_yaw_deg / pred_pitch_deg / cmd_pitch_deg / gimbal_pitch_deg / err_pitch_deg / aim_valid / tg_yaw / tg_w`（`pred_*` 纯预测指向角，不含偏置补偿；`cmd_*` 最终下发目标角；`gimbal_*` 云台实际角） |
| **检测位置与预测位置** | `pnp_world_x/y/z`、`pnp_gimbal_x/y/z`（PnP 检测位置）、`tg_x/y/z`（EKF 目标中心）、`aim_x/y/z`（预测瞄准点）、`pnp_count / target_lock` |
| **卡尔曼 / 距离** | `target_num / target_lock / armor_count / tg_x/y/z / tg_vx/vy/vz / tg_yaw / tg_w / tg_r / tg_dist / pnp_dist / pnp_gimbal_dist`（`tg_*` 只在有目标时由 C++ 输出，无目标时先缺这几条，有目标后可重跑 `pj_connect.py` 补齐） |
| **通信与打弹延迟** | `rx_hz / fps / loop_ms / yolo_ms / tx_age_ms / delay_s / pred_dt_s / fly_s / tx_seq / tx_sent / nav_vx / nav_wz / nav_age_ms / bullet_speed / bullet_count / cmd_fire / aim_valid` |
| **IMU 时间戳与对齐** | `imu_ts_gap_ms / imu_age_ms / rx_hz / q_img_sync / imu_ts_valid / tx_age_ms / loop_ms / fps`（上行 47B 的 MCU 时间戳间隔、帧到达年龄、图像采集时刻 `query_q(img_t)` 是否命中；原始 `imu_ts_us` 见 `/sentry/raw` 与调参页状态栏） |
| **相机与 USB** | `cam_exposure_ms / cam_gain / cam_capture_fps / cam_bandwidth_mbs / cam_tp_limit / cam_fps_result / cam_fps_set / cam_usb_mbps / cam_link_mbps / cam_width / cam_height` |

### 实现说明
- 主 WS 端（8765）有 70+ 通道，PlotJuggler 4 的 Foxglove Bridge 插件分批订阅，
  无雷达时 `/lidar/* /slam/* /nav/*` 没数据会卡住，后面的 `/sentry/*` 看不到；
  因此 `tune132_bridge.py --pj-ws-port` 另开精简 WS 端：**只 advertise `/sentry/raw`**，
  `on_plot` 里以 **10Hz** 只发数值字段（bool 转 0/1，丢弃字符串/数组/嵌套），
  PlotJuggler 的 JSON Parser 会把它扁平化成 `/sentry/raw/<字段>` 曲线。
- `pj_connect.py` 通过 PlotJuggler MCP（`~/.local/share/PlotJuggler/PlotJuggler4/mcp-instances/*.json`
  的端口 + token，HTTP `POST /mcp`）调 `start_stream / list_topics / plot_tab / stop_stream`；
  `start.sh` 退出（Ctrl+C）时只停流、保留页签与数据，不关闭用户的 PlotJuggler 窗口。

### 放大查看历史（实时流会重置缩放）
PlotJuggler 4 的流每 50ms 都会发 `samplesIngested(live=true)`（即使没有新样本），
`PlotWidget` 收到就对相关曲线 `resetZoom()` 回到全范围 —— 实时流下框选/滚轮放大都会在 50ms 内被重置；
按空格暂停「回放」无效（流仍在跑）。正确做法：

1. 用 `pj_connect.py` 把流缓冲 `MainWindow.streamingBufferValue` 写为 `999` 秒（默认 5 秒会丢旧样本）；
   该配置只在 PlotJuggler 启动时读取，已开窗口需重启或 `--restart`；
2. **暂停流**：左侧 Sources 区域切到 **Stream** 页，点 `999 sec` 左边的 **Pause streaming** 按钮（⏸），
   冻结后即可框选/滚轮/时间轴放大，查完再点一次恢复（暂停期间数据会合并回同一数据集）；
   命令行等价：

```bash
# 手动连接/建页签（没开 PlotJuggler 会自动启动）
/usr/bin/python3 New_Start/13.2_sentry_omni/pj_connect.py --launch
# 查看状态 / 停流 / 停流并卸载旧数据集
/usr/bin/python3 New_Start/13.2_sentry_omni/pj_connect.py --status
/usr/bin/python3 New_Start/13.2_sentry_omni/pj_connect.py --stop
/usr/bin/python3 New_Start/13.2_sentry_omni/pj_connect.py --stop --unload
# 实时流下放大查看历史：冻结/恢复（自动定位并点击 Stream 页的暂停流按钮）
/usr/bin/python3 New_Start/13.2_sentry_omni/pj_connect.py --freeze
/usr/bin/python3 New_Start/13.2_sentry_omni/pj_connect.py --resume
```

`--freeze/--resume` 通过 MCP 截图 + 模板匹配 + XTest 点击按钮（模板在 `New_Start/pj_templates/`，
需要 `cv2/numpy` 与 X11；定位失败或主题/缩放不匹配时会提示手动点击）。
其他参数：`--no-tabs`（只连流不建页签）、`--stream-buffer N`（默认 999，`0` 不改）、
`--restart`（先结束运行中的 PlotJuggler 再用新缓冲重启，会丢失其未保存工作）。

---

## 5. 相机满速与 USB 传输

本机实测（`MV-CS060-10UC-PRO`，SN `DA0952993`）：

| 项目 | 实测值 |
|---|---|
| USB 协商链路 | **5000 Mbps**（USB 3.2 Gen1 / 3.0，bcdUSB 3.20）；根口 usb4 为 10000 Mbps |
| 像素格式 | `BayerRG8`（1 字节/像素） |
| 分辨率 / 每帧 | 3072×2048 / 6.00 MB（6291456 B） |
| 相机生效帧率 | **59.6 fps**（`AcquisitionFrameRateEnable=false` 自动最大） |
| 实测采集帧率 / 带宽 | **59.6 fps / 375 MB/s**（5 Gbps 链路实用上限约 400 MB/s） |
| 吞吐限制节点 | 该型号**没有** `DeviceLinkThroughputLimit`（返回 `0x80000106`）→ 自动跑满带宽 |

启动第 1 节会打印 USB 链路，例如：

```text
[OK] 海康相机在总线上: 4-1
[--] 型号: MV-CS060-10UC-PRO
[OK] USB 协商速率: 5000 Mbps（USB 3.2 Gen1 / 3.0 5Gbps，bcdUSB 3.20）
[--] USB 链路: 4-1(5000Mbps) <- usb4(10000Mbps)
```

如果协商速率显示 480 Mbps，说明线/口/USB-C 转接板是 USB2.0，需换 USB3.0/3.2。

### 已做的优化
1. **像素格式 BayerRG8**：1 字节/像素，每帧 6 MB（BGR8 同链路约只能 20 fps）；
   开流前 `MV_CC_SetEnumValueByString("PixelFormat","BayerRG8")`。
2. **帧率自动最大**：`AcquisitionFrameRateEnable=false`；需限速时 `true` + `AcquisitionFrameRate=N`。
3. **解除吞吐上限**：`DeviceLinkThroughputLimitMode=Off`（或设到 `nMax`）；节点单位自动识别
   （`nMax>=1e5` 视为 B/s，否则 Mbps）；本相机无此节点则自动跳过并说明。
4. **USB 链路检测**：读 `/sys/bus/usb/devices/<dev>/speed`、`version`、`product` 与父 hub 链；
   480 Mbps 时告警并提示换口/线/转接板。
5. **实测帧率/带宽**：采集线程每秒统计真实出帧率，`带宽 = fps × PayloadSize`，写进每帧 JSON：
   `cam_usb_mbps / cam_usb_gen / cam_link_mbps / cam_tp_limit / cam_tp_max /
   cam_fps_result / cam_capture_fps / cam_bandwidth_mbs / cam_payload_mb / cam_pixfmt ...`
6. **ROI 热调**：`camera.roi_w / roi_h`（`-1` 不改、`0` 全幅、`>0` 指定尺寸，居中裁切）→
   `HikRobot::set_roi()`；停流 → 改 Width/Height/Offset → 重开流。全幅取 `SensorWidth/SensorHeight`，
   设置前先把尺寸缩到节点最小让 Offset 归零，避免大 Offset 下相机静默 clamp。
   实测（曝光 800us）：3072×2048 59.6 fps / 1920×1080 ≈113 fps / 1280×720 ≈165 fps；
   曝光 15ms 时帧率约受 1/曝光 限制（≈66 fps），要跑满需把曝光降到 ≤8ms。

### 硬件注意
- 相机是 USB3.0（5 Gbps）设备，接 USB3.0/3.2 口或转接板；USB2.0 转接板/线会掉到 480 Mbps（≈40 MB/s）。
- 尽量直连主板 USB3 口，避免经过 USB2.0 Hub；线材用带 USB3 标识的短线。
- 本机无 GPU 时 `device` 必须为 `CPU`（`gen_config.py` 默认已把 GPU 改为 CPU）。

---

## 6. 文件说明

| 文件 | 作用 |
|---|---|
| `start.sh` | 一键启动：自检 → USB 链路检测 → 生成运行配置（合并启动项覆盖）→ 生成 Foxglove 布局 → 探测雷达 → 启可视化桥接 → 前台跑 `sentry_noros`；传入 `--control=_run/13.2_omni/control.json` |
| `tune.html` | 全参数实时调参页面：37 项 `control.json` + 30 项 yaml 热覆盖 + 启动项覆盖 + 卡尔曼预测/推荐 + 预设 + 导出 YAML + 可选原始/二值化图像预览与原始/YOLO 反馈帧率 + **地图管理与地图工作台**（导入/改文件夹/清除 + 显示模式切换 + 标记点位 + 按序巡逻 + 自动移动建图 + 导出地图） |
| `tune132_bridge.py` | 调参服务薄封装：复用 `foxglove_sentry.py`，补「写前重读磁盘 + `tune_schema` 校验 + `/tuning/state` 4Hz 广播（含 `map` 状态）」；`--pj-ws-port` 另开 PlotJuggler 专用精简 WS 端（只发 `/sentry/raw`，10Hz 数值字段） |
| `tune_schema.py` | `control.json` / `yaml` / 启动项字段类型校验与清洗（不夹紧） |
| `pj_connect.py` | PlotJuggler 4 适配：MCP 连接/建 6 页签/停流；写流缓冲 999s；`--freeze/--resume` 自动点暂停流按钮；`--launch/--status/--stop/--unload/--no-tabs/--stream-buffer/--restart` |
| `gen_config.py` | 生成 `_run/13.2_omni/sentry.run.yaml`（补 `com_port`、设备改 CPU、写默认 `usb_*`、合并 `startup_overrides.yaml`） |
| `foxglove_sentry.py` | 可视化桥接：UDP 9870/9874/9875 + 雷达点云/建图/导航 + 相机统计 → Foxglove WS；`/tuning`、`/camera/tune`、`/nav/goal`、`/map/control` 等 publish 入口 |
| `viewer.html` | 功能 7 查看器（含标注图/原图/**二值化图**/栅格图四路图像）+「相机传输 / USB 链路」调参面板（吞吐/帧率/ROI） |
| `make_layout.py` | 生成 `Youhua.json`（24 个面板，含 `3D!map`、`Image!map`、`Plot!cam`、`Plot!imu`、`RawMessages!cam` 等）并校验 |
| `Youhua.json` / `layout.json` | Foxglove 布局（**Layouts → Import from file**） |
| `maps/my_map.yaml` + `maps/my_map.pgm` | 13.2 默认预建地图（ROS map_server 格式；`--maps-dir`/`--map` 可换，运行时可在 `tune.html` 导入/清除，`--no-map` 一直扫描） |
| `slam2d.py` | Mapper（在线建图 + 预建地图加载/静态 ICP 定位 + `scan_only` 一直扫描 + `clear`）+ A* 与路径跟踪 Navigator |
| `lidar_bridge.py` | 雷达点云接收/建图/一直扫描/导航发布；地图目录扫描、运行时加载/切换文件夹/清除、`/map/status` 发布；**导航直发底盘串口**（`--nav-serial`，shaobing `rm_serial` 59 B，0xA5，失败 1 s 自动重试，状态见 `/nav/status` 的 `nav_serial*` 字段） |
| `livox_mid360.py` | Livox Mid-360S 雷达发现与点云接收（UDP 56000/56101/56301） |
| `scene3d.py` `nav_scene.py` | Foxglove 3D 场景（装甲板/瞄准/弹道；导航路径/真实尺寸车体/雷达点/目标） |
| `robot_model.py` | 实车几何：车体 572.25×536.31×590.86 mm、雷达中心偏后 86.87 mm/离地 511.9 mm；外接圆 0.392 m |
| `elec_protocol.py` `go.py` | 电控协议辅助 / 目的地命令行工具（`go.py x y`，支持 `--tour`、`--stop`） |
| `ws_probe.py` `ws_grab.py` `debug_console.html` | WS 探针 / 抓包 / 调试页面 |
| `lidar_selftest.py` | 雷达链路/建图/导航（全向 vx/vy、wz=0）/协议自检（无硬件也能跑的部分） |
| `drive_x_only.py` | 台架直驱测试：独占 `/dev/gimbal`，只发 `vx`（`vy=0, wz=0`），支持 38B `merged`（无 vy 字段，默认）/ 42B `omni`；`--print-only` 可看帧字节与 45° 全向轮轮速参考 |
| `drive_x_nav.py` | 按导航仓（shaobing）底盘协议只发 x 轴速度：`--proto rm` = `rm_serial_driver` 59B `SendPacketVision`（0xA5，`linear_x*8` @45，`linear_y=0` @49，`angular_z=0` @53，CRC16 @57，默认 `/dev/ttyUSB0`）；`--proto cod` = `cod_serial` 15B（`0xA5 + float vx/vy/vz + sum`，默认 `/dev/ttyACM0`）；`--print-only` 看字节 |
| `test_nav_serial_132.py` | （`WorkBuddy/FHU/`）导航直发串口测试：`encode_rm_nav` 与 `drive_x_nav` 对拍、`_nav_serial_send`/`_nav_out`（`nav_port=0` 仅串口）、`/nav/status` 新字段、入口参数 |
| `elec_protocol.py` | 串口协议编解码 + `--selftest`（含 42 B `'S','Y'` 全向合并帧） |
| `通信协议.md` | 上下行串口与 UDP/WS 协议说明 |
| `README.md` | 本文件 |

共享 C++ 改动（同时惠及功能 7，向后兼容）：
`io/camera.hpp/.cpp`（`CameraStats` + 可选 yaml 键 + 转发方法）、
`io/hikrobot/hikrobot.hpp/.cpp`（USB sysfs 检测、吞吐/帧率热调、实测 fps/带宽、ROI、曝光/增益）、
`src/sentry_noros.cpp`（`camera.*` 热加载、`cam_*` JSON 字段含 `cam_exposure_ms / cam_gain`、
`delay_s / pred_dt_s / fly_s / pred_yaw_deg / pred_pitch_deg` 等调试字段；
13.2 新增 `nav_max_vy`、`frame_mode=omni`、`VisionNavOmniFrame` 42 B `'S','Y'`、
`nav_vy / nav_rx_vy / frame_omni` JSON 字段与 `frame=Y42` 日志；
上行 47B MCU 时间戳字段 `imu_ts_valid / imu_ts_us / imu_ts_ms / imu_ts_gap_ms / imu_age_ms / q_img_sync`）。

---

## 7. 自检与验证

```bash
cd /home/feihu/sp_vision_25

# 启动脚本自检（USB 链路、配置生成、雷达探测；不启动进程）
bash New_Start/13.2_sentry_omni/start.sh --check

# 雷达/建图/导航/协议自检（无需硬件）
/usr/bin/python3 New_Start/13.2_sentry_omni/lidar_selftest.py

# 全向底盘（13.2）导航/协议回归（含静态地图 ICP 闭环：平移到位、雷达/车体 yaw 不旋转）
/usr/bin/python3 /home/feihu/WorkBuddy/FHU/test_omni_132.py

# C++ VisionNavOmniFrame 结构体+CRC 与 Python elec_protocol 逐字节比对
/usr/bin/python3 /home/feihu/WorkBuddy/FHU/test_omni_cpp_frame.py

# C++ sentry_noros 真实串口输出端到端（pty 虚拟电控：42B 'S','Y'/限幅/超时停车/热回退 merged）
/usr/bin/python3 /home/feihu/WorkBuddy/FHU/test_omni_serial_e2e.py

# 导航直发底盘串口（shaobing rm_serial 59B 0xA5）：编码对拍 / 单帧写 / _nav_out / status 字段
/usr/bin/python3 /home/feihu/WorkBuddy/FHU/test_nav_serial_132.py

# 前端调参页面 DOM 模拟测试 / 地图导入与运行时操作测试（位于 WorkBuddy/FHU）
/home/feihu/.workbuddy/binaries/node/versions/22.22.2/bin/node /home/feihu/WorkBuddy/FHU/test_tune132.js
```

### 常见问题速查
- **方向/画面异常、目标一直 0**：检查 `configs/sentry.yaml` 的 `enemy_color`（填反会把目标全滤掉）；
  调参页「检测/跟踪」字段可直接热改覆盖。
- **串口/云台无动作**：确认 `/dev/gimbal` 存在且 `start.sh` 日志 `serial_live` 正常；无串口时会进入虚拟云台。
- **建图/定位异常**：确认雷达在线（`--check` 会探测 3 秒）；静态地图模式看 `/nav/status` 的
  `map_static / state / pose` 与 `tune.html` 地图卡片；对称走廊先给 `--map-pose` 或清掉地图回到在线建图；
  只看实时点云/不需要地图用 `--no-map`（一直扫描）。
- **PlotJuggler 放大总跳回**：见第 4 节「放大查看历史」，先 `--freeze` 或点 Pause streaming。
- **相机掉到 480 Mbps / 帧率上不去**：换 USB3 口/线/转接板；确认 `viewer.html` 或 `control.json`
  没有误设 `max_fps` / `throughput_mbs` 上限。
