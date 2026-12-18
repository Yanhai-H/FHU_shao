# 功能99 · Sentry 运行时实时调参

在哨兵**运行过程中**改参数，不用重启进程。原理是 `sentry_ros2` / `sentry_noros`
每 200 ms 轮询 `--control` 指向的 `control.json`，文件一变就调用 `apply_control()`。

```
tune.html / tune.py / Foxglove Publish
        │  {"op":"publish","topic":"/tuning","data":{改动的键}}
        ▼
tune_bridge.py（复用功能12 foxglove_sentry.py + 3 处补丁）
        │  sanitize 校验 + clamp → 原子写 .tmp + os.replace
        ▼
_run/99_tune/control.json ──(200ms 轮询)──► sentry_ros2 / sentry_noros
```

## 一键启动

```bash
cd /home/feihu/sp_vision_25
bash New_Start/99_sentry_tuning/start.sh              # 默认 configs/sentry.yaml
bash New_Start/99_sentry_tuning/start.sh -c demo      # 换配置
bash New_Start/99_sentry_tuning/start.sh --noros      # 用 build/sentry_noros（无 ROS2）
bash New_Start/99_sentry_tuning/start.sh --no-camera --no-serial   # 无硬件调试
bash New_Start/99_sentry_tuning/start.sh --check      # 只自检
```

启动后打开终端里打印的地址：

```
file:///home/feihu/sp_vision_25/New_Start/99_sentry_tuning/tune.html?ws=ws://127.0.0.1:8766
```

- 默认 WS 端口 **8766**（被占自动顺延到 8767+，以终端打印为准，也写在 `_run/99_tune/ws_port`）。
- 运行文件都在 `_run/99_tune/`：`control.json`（调参）、`sentry.run.yaml`（运行配置）、`viz.log`（服务日志）。
- ⚠ C++ 的可视化 UDP 端口写死 `9870/9874/9875`，**不能和功能12/07 同时跑**；`start.sh` 会检测 9870 被占并提示先停掉功能12/07。

## 三种改参方式

| 方式 | 用法 | 说明 |
|---|---|---|
| 网页 `tune.html` | 浏览器打开上面的 file:// 地址 | 33 个参数全量覆盖，带实时状态回显、预设、发送记录 |
| 命令行 `tune.py` | `/usr/bin/python3 New_Start/99_sentry_tuning/tune.py ekf_accel_var=200 fire_enable=false camera.exposure_ms=2.0` | 原子写 `_run/99_tune/control.json`，`--show` 查看、`--reset` 清空、`--dry-run` 试跑 |
| Foxglove Publish | topic `/tuning`，data 为 JSON 对象 | 经同一个桥接校验后落盘 |

**只传改动的键**：C++ 对缺键 = 保持当前值，所以 `tune.html` 每次只发用户动过的那一个字段
（滑块防抖 90ms / 数字框 280ms，松手立即发），不会把其他字段重置成默认值。
`tune.py` 也是把命令行给的键合并进现有文件。

## 参数表（与 `src/sentry_ros2.cpp: apply_control` 一致）

### 算法（转发 `auto_aim::tuning()`）

| 键 | 范围 | 默认 | 说明 |
|---|---|---|---|
| `yolo_conf` | -1 ~ 1 | -1 | **>0 才生效**（覆盖 yaml `min_confidence`）；≤0 沿用 yaml |
| `ekf_accel_var` | 1 ~ 10000 | 100 | EKF 加速度方差 v1，越小越稳跟踪越慢 |
| `ekf_angular_var` | 1 ~ 10000 | 400 | EKF 角加速度方差 v2 |
| `ekf_meas_scale` | 0.05 ~ 20 | 1 | 观测噪声倍率 R×，<1 更信观测 |
| `min_detect_count` | -1 ~ 50 | -1 | **>0 才生效**；-1 沿用 yaml |
| `max_temp_lost` | -1 ~ 500 | -1 | **>0 才生效**；-1 沿用 yaml |
| `delay_time` | -1 ~ 1 | -1 | 预测提前量 s，**>=0 才生效** |
| `yaw_offset_deg` | -10 ~ 10 | 0 | Yaw 偏角补偿 |
| `pitch_offset_deg` | -10 ~ 10 | 0 | Pitch 偏角补偿 |
| `shoot_gate_deg` | 0.05 ~ 30 | 2 | ⚠ **当前 C++ 无消费点**，只写入 tuning；实际开火容差仍用 yaml `first/second_tolerance` |

### 运行

| 键 | 范围 | 默认 | 说明 |
|---|---|---|---|
| `mode_override` | -1 / 0 / 1 | -1 | -1 跟随电控；0 强制待机；1 强制自瞄 |
| `fire_enable` | bool | true | false = 满足条件也不发 shoot |
| `bullet_speed_sim` | 10 ~ 30 | 22 | 无串口/虚拟云台时的弹速 m/s |
| `sim_yaw_deg` / `sim_pitch_deg` | ±360 / ±90 | 0 | 虚拟云台角度（仅无串口或串口不活跃生效） |
| `sim_sweep` | bool | false | 虚拟云台正弦扫动（30°/10°，4s/3s） |
| `img_fps` | 1 ~ 60 | 15 | 图像推送帧率 |
| `jpeg_quality` | 20 ~ 95 | 70 | JPEG 质量 |
| `img_max_side` | 320 ~ 1920 | 800 | 图像最长边 |
| `publish_images` | bool | true | false = 不发 `/camera/raw` 与 `/camera/annotated` |

### 导航与帧

| 键 | 范围 | 默认 | 说明 |
|---|---|---|---|
| `nav_enable` | bool | true | false = 合并帧导航字段恒 0（停车），云台照发 |
| `nav_max_vx` | 0.05 ~ 3.0 | 1.2 | 导航限速 m/s |
| `nav_max_wz` | 0.05 ~ 6.0 | 2.0 | 导航限速 rad/s |
| `nav_timeout_ms` | 50 ~ 5000 | 500 | 超时发 mode=0 停车 |
| `nav_rate_hz` | 1 ~ 50 | 20 | 合并帧下发频率 |
| `frame_mode` | auto/merged/legacy | merged | ⚠ **仅启动时决定 merged 标志**，运行中改只影响日志/校验 |
| `ros2_enable` | bool | true | false = 不订阅/不发布 ROS2 话题（热生效） |

### 相机（嵌套 `camera` 对象）

| 键 | 取值 | 默认 | 说明 |
|---|---|---|---|
| `camera.exposure_ms` | -1 不改 / >0 曝光 ms | -1 | >0 立即 `set ExposureTime`；设过 >0 后无法回到“不改” |
| `camera.gain` | -1 不改 / >0 增益 dB | -1 | >0 立即 `set Gain` |
| `camera.throughput_mbs` | -1 不改 / 0 最大 / >0 MB/s | -1 | USB 吞吐上限 |
| `camera.max_fps` | -1 不改 / 0 最大 / >0 fps | -1 | 帧率上限 |
| `camera.roi_w` / `camera.roi_h` | -1 不改 / 0 全幅 / >0 px | -1 | 居中裁切 ROI |

相机 SDK 调参失败不会回滚 control 值；真实范围由相机决定（`tune.html` 的滑块只是常用区间）。

## 为什么需要 `tune_bridge.py`（不直接用功能12 的 `foxglove_sentry.py`）

1. **防覆盖外部修改**：功能12 的 Bridge 把 control.json 读进内存后不再同步磁盘，
   外部用 `tune.py`/手改后，下一次 WS publish 会把旧内存值合并写回。补丁：每次 publish 前先重读磁盘。
2. **防 C++ 崩溃**：`apply_control` 对 bool/string 字段用 `j.value()`，类型不符会抛
   `nlohmann::json::type_error`（未被 catch）直接带崩哨兵。补丁：`tune_schema.sanitize()` 严格校验类型、
   按 apply_control 范围 clamp、丢弃未知键。
3. **状态回显**：新增 `/tuning/state` 通道，4Hz 广播磁盘上的 control.json，
   `tune.html` 据此显示每个字段是“已写入”还是“默认”，以及服务端当前真实值。

## 文件说明

| 文件 | 作用 |
|---|---|
| `start.sh` | 一键启动：自检 → 复用功能12 `gen_config.py` 生成配置 → 起 `tune_bridge.py` → 前台跑哨兵 |
| `tune_bridge.py` | WS 服务（复用功能12，补丁版），`/tuning` 写入 + `/tuning/state` 广播 |
| `tune.html` | 调参页面：33 个字段、实时状态、预设、发送记录、control.json 回显 |
| `tune_schema.py` | 字段类型/范围单一真源 + `sanitize()` / 原子读写 |
| `tune.py` | 命令行热调参（不依赖 WS） |
| `README.md` | 本文件 |

## 已验证

- `tune.py` / `tune_schema.py`：clamp、类型校验、未知键丢弃、合并写盘。
- `tune_bridge.py`：WS 握手、`/tuning/state` 订阅、publish 落盘、非法类型不崩、外部修改不被覆盖、4Hz 状态跟随。
- `tune.html`：Node 模拟 DOM/WS 28 项测试通过（回显、单键发送、clamp、bool/枚举/相机嵌套、预设、重新载入、防抖、断线）。
- 真实 C++：`build/sentry_noros ... --control=_run/99_tune/control.json` 热改后 0.2s 内打印
  `[ctl] ... ekf(v1=200,...) 开火=false`、`mode_override=0` 后 `[run] mode=IDLE ... rev=3`。
