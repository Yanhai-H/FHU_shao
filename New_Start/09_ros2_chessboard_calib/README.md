# 功能 9 · ROS2 方格标定（camera_calibration）

用 ROS2 官方 `camera_calibration` 给海康相机做棋盘格标定，再把标定结果转成
`sp_vision_25` 的 `configs/*.yaml` 内参格式（`camera_matrix` / `distort_coeffs`）。

本机已确认：`/opt/ros/humble` 可用，`ros-humble-camera-calibration 3.0.5` 已安装，
`/usr/bin/python3` 下 `rclpy`、`cv_bridge` 可导入。

## 一条命令搞定

在项目根目录 `/home/feihu/sp_vision_25` 执行（先把 MVS 客户端关掉，它独占相机）：

```bash
bash New_Start/09_ros2_chessboard_calib/start.sh
```

这条命令会：① 后台起海康相机 → `/image_raw` 图像发布器（**同时弹出一个 “camera tuner” 调参窗口**：滑块实时调增益/曝光/亮度，见下）；② 前台直接打开
`cameracalibrator` 标定窗口（内部命令就是
`ros2 run camera_calibration cameracalibrator --size 11x8 --square 0.015 image:=/image_raw camera:=/camera --no-service-check`）；
③ 窗口关掉后自动停发布器并提示转换命令。

标定完（点 SAVE 后）把结果写进 `configs/sentry.yaml`：

```bash
/usr/bin/python3 New_Start/09_ros2_chessboard_calib/calib_to_sentry.py --apply configs/sentry.yaml
```

`--size 11x8` 是**内角点数**（11×8 个内角点 = 12×9 个方格），`--square 0.015` 是
格边长 15 mm（单位米）。板子不同就改 `start.sh --size 11x8 --square 0.015` 这两个参数。

## 标定时调增益 / 亮度：camera tuner 窗口

`start.sh` 默认会多开一个 OpenCV 窗口 **“camera tuner”**（和 cameracalibrator 并排）：

| 控件 | 作用 |
|---|---|
| `Gain (dB)` 滑块 | 相机模拟增益，线性刻度，范围取自相机 `Gain` 的 min/max |
| `Exposure (ms)` 滑块 | 曝光时间（= 调亮度），**对数刻度**（曝光跨度常是 15 us ~ 1 s，线性拖不动） |
| `Brightness` 滑块 | 相机上报支持才会出现（`GetIntValue("Brightness")` 成功才有） |

- 拖动滑块立即写相机（`MV_CC_SetFloatValue("Gain"/"ExposureTime")` / `SetIntValue("Brightness")`），
  旁边的 cameracalibrator 窗口和 `/image_raw` 订阅者立刻看到亮度变化。
- 画面左上叠加当前值 + `mean x/255`（整幅图均值），判断过曝（>220）/过暗（<40）。
- 按 **s** 把当前值存到同目录 `camera_tune.json`（`gain_db` / `exposure_ms` / `brightness`）。
- 按 **q** 或 **Esc** 只关闭调参窗口，图像发布和标定继续。
- 不想开这个窗口：`start.sh --no-ui`。

只想调参、不标定也不发 ROS：单独跑

```bash
/usr/bin/python3 New_Start/09_ros2_chessboard_calib/camera_tuner.py
/usr/bin/python3 New_Start/09_ros2_chessboard_calib/camera_tuner.py --exposure-ms 10 --gain 8
```

（和 `start.sh` 互斥：相机独占，同一时间只能一个进程打开。）

## 分终端方式（等价）

```bash
# 终端 A：只起图像流（不自动开标定窗口；同样会带调参窗口，--no-ui 可关）
bash New_Start/09_ros2_chessboard_calib/start.sh --no-calib

# 终端 B：
source /opt/ros/humble/setup.bash
ros2 run camera_calibration cameracalibrator --size 11x8 --square 0.015 \
    image:=/image_raw camera:=/camera --no-service-check
```

> 注意：**必须先有终端 A 的图像流**。只跑终端 B 时窗口能开、但永远没有画面
> （`Added sample` 一行都不会出）——这就是“不行”最常见的原因。

## cameracalibrator 窗口操作

1. 把棋盘格在相机前各处移动：左/右/上/下/远/近、倾斜（俯仰/偏航/滚转都要覆盖）。
2. 窗口右侧 **X / Y / Size / Skew** 四条进度条都变绿。
3. 点 **CALIBRATE**，等出结果。
4. 点 **SAVE** → 写到 `/tmp/calibrationdata.tar.gz`（每次 SAVE 覆盖上一次）。
5. **不要点 COMMIT**：本机没有 `set_camera_info` 服务（命令里带了
   `--no-service-check` 只是跳过启动检查），COMMIT 会卡在等服务上。
   SAVE 之后直接关窗口（或 `Ctrl+C`）即可。
6. 窗口如果比屏幕大（3072×2048 分辨率时约 3170×2050），用鼠标把窗口拖小即可
   （OpenCV 的 `WINDOW_NORMAL` 窗口可缩放，按钮在画面右侧那一列）。

## 标定结果转换（calib_to_sentry.py）

```bash
# 1) 默认读 /tmp/calibrationdata.tar.gz，打印 sentry.yaml 格式片段
/usr/bin/python3 New_Start/09_ros2_chessboard_calib/calib_to_sentry.py

# 2) 指定 tar.gz 或直接从包里解的 ost.yaml
/usr/bin/python3 New_Start/09_ros2_chessboard_calib/calib_to_sentry.py /tmp/calibrationdata.tar.gz
/usr/bin/python3 New_Start/09_ros2_chessboard_calib/calib_to_sentry.py ost.yaml

# 3) 存成文件
/usr/bin/python3 New_Start/09_ros2_chessboard_calib/calib_to_sentry.py -o calib_inner.yaml

# 4) 直接把 4 个键写回 configs/sentry.yaml（自动备份 sentry.yaml.bak.<时间戳>）
/usr/bin/python3 New_Start/09_ros2_chessboard_calib/calib_to_sentry.py --apply configs/sentry.yaml
```

输出片段（可直接粘贴到 `configs/sentry.yaml`）：

```yaml
image_width: 1440
image_height: 1080
camera_matrix: [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
distort_coeffs: [k1, k2, p1, p2, k3]
```

`--apply` 只替换这 4 个键所在行，原文件的注释、其它键、CRLF 行尾都保留。

## 注意事项

- **必须用 `/usr/bin/python3`**（系统 3.10）。PATH 里的 `python3` 可能是 3.13，
  `import rclpy` 会报 `_rclpy_pybind11.cpython-313...so isn't present`。
  `start.sh` 已强制 `PY=/usr/bin/python3`。
- **分辨率必须对得上**：`ost.yaml` 的 `image_width/height` 就是发布给标定节点的
  图像分辨率。`--apply` 会一起改 `configs/sentry.yaml` 的 `image_width/height`。
  海康满分辨率是 3072×2048，`/image_raw` 发的就是相机当前取流分辨率；
  之前 `sentry.yaml` 写 1280×720 而内参按 1280×1024 标定，是"目标不在中心"的根因之一。
- **不需要 `camera_info` 话题**：cameracalibrator 只订阅 `Image`；命令里的
  `--no-service-check` 跳过 `set_camera_info` 服务检查，所以只起图像发布节点即可。
- **启动顺序无所谓**：发布端用 RELIABLE/VOLATILE 的 QoS。cameracalibrator 如果
  先启动，会用系统默认 QoS 订阅，也能收到（不要改成 BEST_EFFORT）。
- **不用真相机也能自检链路**：
  ```bash
  bash New_Start/09_ros2_chessboard_calib/start.sh --image 某张棋盘格.png
  # 也可以单独验话题（另开终端）
  ros2 topic hz /image_raw        # 应看到 10 Hz 左右
  ```
- **自检环境**：`bash New_Start/09_ros2_chessboard_calib/check.sh`（等价 `start.sh --check`，
  检查 ROS2 / camera_calibration / rclpy / MVS SDK / 是否插着海康相机）。
- **停止图像流**：`start.sh` 默认模式下关窗口会自动停；`--no-calib` 残留时用
  `bash New_Start/09_ros2_chessboard_calib/stop.sh`。
- 启动 `cameracalibrator` 时的 `Found remap rule ... This syntax is deprecated`
  警告是 ROS2 对 `image:=...` 旧写法的提示，不影响使用，可忽略。
- `ost.yaml` 若标定时用了 `-k 3` / `--k-coefficients 3`（8 参数 rational_polynomial），
  转换脚本会丢弃 k4,k5,k6 并打印提示——`sp_vision_25` 用的是 5 参数模型
  `[k1, k2, p1, p2, k3]`；默认 `plumb_bob` 正好对齐。
- `start.sh` 默认模式把发布器输出写到 `logs/publisher.log`（出错先看这个）。
