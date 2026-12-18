# 功能 10 · 手眼标定（相机 → 云台）

标定相机在云台坐标系下的安装位姿，结果写进 `configs/sentry.yaml` 的  
`R_camera2gimbal`（旋转，9 个数）和 `t_camera2gimbal`（平移，米）。

- 计算用的是仓库自带的 `calibration/calibrate_handeye.cpp`  
  （`cv::calibrateHandEye`，默认 TSAI 方法），产物 `build/calibrate_handeye`；  
  另有 `calibration/calibrate_robotworld_handeye.cpp` 可作交叉验证。
- 数据格式与官方 `calibration/capture.cpp` 完全一致：`<n>.jpg` + `<n>.txt`  
  （`txt` 一行 `w x y z` 四元数）。
- 官方 `capture` 通过 `io::CBoard` 读 **SocketCAN can0** 上的 IMU 四元数；  
  本机下位机走**串口 `/dev/gimbal`**（43 字节帧里带 q wxyz），所以本目录自带  
  `capture_serial.py`（海康相机 + 串口四元数）做采集。有 `can0` 时脚本会自动  
  改用官方 `build/capture`。

> **和功能 9 的关系**：功能 9 标的是**内参**（`camera_matrix` / `distort_coeffs`），  
> 功能 10 标的是**外参**（`R_camera2gimbal` / `t_camera2gimbal`）。先做功能 9，  
> 把内参写进 `configs/sentry.yaml`，再做功能 10。

---

## 一、前置条件

1. **内参已写入 `configs/sentry.yaml`**  
   功能 9 标完后执行过：
   ```bash
   /usr/bin/python3 New_Start/09_ros2_chessboard_calib/calib_to_sentry.py --apply configs/sentry.yaml
   ```
   `configs/calibration.yaml` 本身没有 `camera_matrix` / `distort_coeffs`，直接拿它跑  
   `calibrate_handeye` 会因缺键崩掉；`start.sh` 会自动生成合并配置  
   `_run/calibration_handeye.yaml`（从 `sentry.yaml` 借内参），不用手改。
2. **标定板：对称圆点板（不是棋盘格！）**  
   手眼标定源码用的是 `cv::findCirclesGrid`，默认找 **10 列 × 7 行圆点、相邻圆点  
   中心距 40 mm** 的对称圆点板（见 `configs/calibration.yaml` 的  
   `pattern_cols / pattern_rows / center_distance_mm`）。  
   板子不一样就加参数，例如：`--cols 11 --rows 8 --center-distance-mm 30`。  
   （功能 9 用的 11×8 棋盘格**不能**直接用于这里。）
3. **硬件**
   - 海康相机（USB `2bdf:0001`），先关掉 MVS 客户端（它独占相机）；
   - 下位机上电并通过串口 `/dev/gimbal` 输出四元数（默认 115200），  
     或 `can0` 上有 CBoard IMU 四元数；
   - 在**图形桌面终端**运行（采集预览、标定逐张弹窗都需要 `DISPLAY`）。
4. 先跑一次自检：
   ```bash
   cd /home/feihu/sp_vision_25
   bash New_Start/10_handeye_calib/check.sh
   ```

---

## 二、标定步骤（三步）

### 第 1 步：采集（移动云台，按 s 保存）

1. 把圆点板**固定在墙上或支架上**（整个标定过程不能动），云台相机正对板子，  
   让板子完整入画（距离约 0.6~1.2 m，圆点清晰、不反光、不过曝）。
2. 启动采集：
   ```bash
   bash New_Start/10_handeye_calib/start.sh --stage capture
   ```
   会弹出预览窗口：显示圆点识别框（`board 10x7: FOUND`）、当前四元数状态、  
   已保存张数。默认走串口采集（海康 + `/dev/gimbal`）；没有串口设备时自动改用  
   官方 `build/capture`（CAN）。
3. 操作：
   - 转动云台到不同姿态，**停稳**（四元数数值不再变化）后按 **`s`** 保存；
   - 按 **`q`** 退出。
4. 采集要求：
   - 采 **10~20 组**，姿态要**有旋转变化**：yaw 左右各 ±15°~25°、  
     pitch 上仰/下俯 ±10°~~15°，尽量让 roll 也有变化。不要只做 1~~2 个姿态或  
     纯平移——姿态变化太小会让手眼方程病态、解不稳定。
   - 每帧板子都要能识别（窗口显示 `FOUND`）。识别失败的帧标定时会被  
     `[failure]` 跳过；最好删掉对应的 `<n>.jpg` / `<n>.txt` 或补拍。  
     注意：`calibrate_handeye` 遇到第一个缺号就停止往后读，删了中间帧要把  
     后面的编号依次前移保持连续（`start.sh` 会在标定前提示断号/缺配对）。
   - 数据保存在 `New_Start/10_handeye_calib/_run/img_with_q/`：  
     `1.jpg + 1.txt`、`2.jpg + 2.txt`……（`txt` 内容：`w x y z`）。
   - 串口采集可以分多次跑：编号自动接着最大编号往后排，不会覆盖旧数据。  
     想重新开始就换一个 `--data-dir` 目录（例如 `--data-dir _run/data2`）。  
     注意官方 `build/capture`（CAN）每次从 1 开始编号，会覆盖同名旧文件。
   - 相机曝光/增益默认**读相机当前参数**（打开相机后从 SDK 读回，与 sentry 运行时  
     一致，不覆盖相机设置）；采集预览窗口**底部有 Exposure (ms) / Gain (dB) 两条滑块**，  
     拖动立即写相机实时生效，保存的图用当时参数（第 3 行实时显示 `exp/gain`）；  
     `--exposure-ms 15 --gain 16` 只是滑块初始值（也是无滑块时写入相机的初值）。  
     CAN 采集（`build/capture`）用合并配置里的 `exposure_ms`/`gain`，`prepare_config.py`  
     优先从 `configs/sentry.yaml`（当前运行配置）取，没有再退回 `configs/calibration.yaml`。  
     采集预览第 3 行会显示 `mean xx/255`、当前曝光和增益：  
     `mean` 在 60~120 左右最好；过 160 容易过曝、圆点发白；`FOUND/not found` 看识别。  
     想单独先调参看画面（不采图），也可跑功能 9 的 `camera_tuner.py`  
     （相机是独占的，不能和采集同时开）。

### 第 2 步：标定（自动逐张识别 → 出结果 → 质量校验）

```bash
bash New_Start/10_handeye_calib/start.sh --stage calib
```

- 自动生成合并配置并批量标定（默认无窗口，`--no-show`；想逐张弹窗看识别结果加
  `--manual`，每张图按任意键）。
- 标定程序做了这些优化：
  - **暗图兜底**：圆点板识别先试原图，失败自动用 CLAHE 增强 / 自适应阈值重试
    （暗图/低对比度很常见；采集预览和保存前检查也使用同一套兜底）；
  - **逐帧过滤**：`solvePnP(IPPE)` 后用 LM 精修，重投影误差 > `max_reproj_px`
    （默认 5 px，可在 `configs/calibration.yaml` 里加 `max_reproj_px` 调整）的帧直接丢弃并提示；
  - **多方法择优**：TSAI / PARK / HORAUD / ANDREFF / DANIILIDIS 全跑一遍，
    按标定板世界位姿离散度（位置 RMS + 10×姿态 RMS）选最优，并打印对比表；
  - **内参/分辨率检查**：内参主点与采集图分辨率不匹配时，`prepare_config.py`、
    `capture_serial.py`、标定程序、`verify.py` 都会给出警告（旧内参/旧相机最常见的坑）；
  - **姿态变化检查**：云台两帧最大转角 < 15° 会警告；有效帧 < 6 帧提示补拍。
- 终端先打印每张 `[success]` / `[failure]`（附重投影 px），最后输出：


  ```yaml
  R_gimbal2imubody: [1, 0, 0, 0, 1, 0, 0, 0, 1]
  R_camera2gimbal: [ ... 9 个数 ... ]
  t_camera2gimbal: [ ... 3 个数，单位米 ... ]
  ```
- 自动做**质量校验**（把标定结果代回去，看标定板在世界系里是否"不动"）：
  - `好`：位置 RMS < 5 mm 且姿态 RMS < 1°；
  - `一般`：位置 < 20 mm 且姿态 < 3°（可接受，建议补拍更多姿态）；
  - `差`：检查板子是否固定、姿态变化是否够大、内参是否与当前分辨率匹配、  
    保存时云台是否停稳。
- 结果保存为 `_run/handeye_result.yaml`（带简单注释：每个键的含义与单位）；原始日志在 `_run/calib_stdout.log`、  
  `_run/calib_stderr.log`。
- 可选交叉验证：`--method robotworld` 用 `calibrate_robotworld_handeye`  
  再算一遍（输出同样 3 个键），对比两次的 `R_camera2gimbal` / `t_camera2gimbal`  
  是否接近。

### 第 3 步：写入 `configs/sentry.yaml`

```bash
bash New_Start/10_handeye_calib/start.sh --stage apply
```

或直接：

```bash
/usr/bin/python3 New_Start/10_handeye_calib/apply_result.py \
    New_Start/10_handeye_calib/_run/handeye_result.yaml --apply configs/sentry.yaml
```

- 只替换 3 个生效行：`R_gimbal2imubody`、`R_camera2gimbal`、`t_camera2gimbal`；  
  保留注释与 CRLF 行尾；先备份 `configs/sentry.yaml.bak.<时间戳>`。
- 被注释掉的历史行（`# t_camera2gimbal: ...`）保持原样不动。
- 重启使用该配置的程序（如 `sentry_noros`）才生效。

> 想一条命令跑完采集 + 标定 + 写回：
>
> ```bash
> bash New_Start/10_handeye_calib/start.sh --apply
> ```
>
> （不加 `--apply` 时不会动 `sentry.yaml`，只打印写回命令。）

---

## 三、参数速查

```bash
bash New_Start/10_handeye_calib/start.sh --help
```

| 选项                                         | 说明                                                      |
| ------------------------------------------ | ------------------------------------------------------- |
| `--stage all\|capture\|calib\|apply`       | 默认 `all`：采集→标定→校验→打印结果                                  |
| `--source auto\|serial\|can`               | 采集方式。`auto`：有串口设备用串口，否则有 `can0` 用官方 `capture`           |
| `--data-dir DIR`                           | 数据目录（默认 `_run/img_with_q`）                              |
| `--config FILE`                            | 基础配置（默认 `configs/calibration.yaml`）                     |
| `--sentry FILE`                            | 内参/写回目标（默认 `configs/sentry.yaml`）                       |
| `--intrinsics FILE`                        | 用功能 9 的 `calibration_result.yaml` 覆盖内参                  |
| `--cols N --rows N --center-distance-mm X` | 覆盖标定板参数（默认 10 / 7 / 40）                                 |
| `--com-port DEV`                           | 串口云台设备（默认 `sentry.yaml` 的 `com_port`，没有则 `/dev/gimbal`） |
| `--method handeye\|robotworld`             | 标定算法（默认 `handeye`；`robotworld` 作交叉验证）                   |
| `--manual`                                 | 标定时逐张弹窗显示识别结果（默认批量无窗口自动跑）                              |
| `--apply`                                  | 标定完直接写回 `--sentry`（先备份）                                 |
| `--no-verify`                              | 跳过板子位姿离散度校验                                             |
| `--check`                                  | 等价于 `check.sh`                                          |

单独使用各脚本：

```bash
# 只生成合并配置
/usr/bin/python3 New_Start/10_handeye_calib/prepare_config.py

# 只采集（串口），不经过 start.sh
/usr/bin/python3 New_Start/10_handeye_calib/capture_serial.py \
    --config New_Start/10_handeye_calib/_run/calibration_handeye.yaml \
    --out New_Start/10_handeye_calib/_run/img_with_q

# 只用已有数据重新标定（不采集）
bash New_Start/10_handeye_calib/start.sh --stage calib

# 只校验结果
/usr/bin/python3 New_Start/10_handeye_calib/verify.py \
    --data-dir New_Start/10_handeye_calib/_run/img_with_q \
    --config New_Start/10_handeye_calib/_run/calibration_handeye.yaml \
    --result New_Start/10_handeye_calib/_run/handeye_result.yaml

# 只写回
/usr/bin/python3 New_Start/10_handeye_calib/apply_result.py --apply configs/sentry.yaml
```

---

## 四、原理与数据流

1. `calibrate_handeye.cpp` 对每张 `<n>.jpg` + `<n>.txt`：
   - 读四元数 `q(w,x,y,z)`，`R_gimbal2world = R_gimbal2imubody^T · q · R_gimbal2imubody`；
   - `cv::findCirclesGrid` 找 10×7 圆点，`cv::solvePnP(..., SOLVEPNP_IPPE)` 得  
     标定板→相机的 `rvec, tvec`（mm）；
   - `cv::calibrateHandEye` 解出相机→云台的 `R_camera2gimbal`、`t_camera2gimbal`  
     （平移从 mm 换算成 m）。
2. `R_gimbal2imubody` 是**输入假设**（默认单位阵），手眼标定本身不估计它，  
   程序只是原样抄回输出；`prepare_config.py` 从 `sentry.yaml` 借用，所以写回时  
   不会改变它的含义。
3. 两套采集源产出的 `<n>.jpg` + `<n>.txt` 格式完全相同：
   - `capture_serial.py`：海康 MVS 取流（复用功能 9 的 `HikSource`）+ 串口 43 字节  
     帧（帧头 `'S','P'`，`[3:19]` 为 q wxyz，CRC-16/MCRF4XX 覆盖 0..40）；
   - 官方 `build/capture`：`io::Camera` + `io::CBoard`（SocketCAN）。
4. 为什么 `start.sh` 里标定命令写的是 `-c=<配置>`：OpenCV `CommandLineParser`  
   的怪癖，`-c 文件` 会被当成位置参数（输入目录），导致读文件当目录崩掉。

---

## 五、常见问题

| 现象                                                                 | 原因 / 解决                                                                                                                                                                                                     |
| ------------------------------------------------------------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `./build/calibrate_handeye -c configs/calibration.yaml` 崩（YAML 缺键） | `calibration.yaml` 没有内参。用 `start.sh`（会自动生成 `_run/calibration_handeye.yaml`），别直接拿 `calibration.yaml` 跑                                                                                                       |
| `capture` 刷 `SocketCAN::open() failed`、卡在 `Waiting for q...`       | 没有 `can0`。默认自动检测会走串口 `capture_serial.py`；也可显式 `--source serial`。要 CAN：`sudo ip link set can0 up type can bitrate 1000000`                                                                                   |
| 采集窗口一直 `NO QUATERNION`                                             | 串口没收到四元数帧：`stty -F /dev/gimbal -a` 看波特率（应 115200）；确认下位机上电发帧；串口被 `sentry_noros` 等占用会抢字节（`check.sh` 会列出占用进程）                                                                                                  |
| 打开海康相机失败                                                           | 先关 MVS 客户端；`lsusb \| grep 2bdf:` 确认相机在；`/dev/bus/usb` 没挂载时 `sudo mount -t usbfs usbfs /dev/bus/usb`                                                                                                         |
| 圆点板识别不到                                                            | 必须是**对称圆点板**（棋盘格不行）；太远/太小/反光/过曝都会失败，调曝光增益或靠近；板子参数要和 `--cols/--rows/--center-distance-mm` 一致                                                                                                                 |
| `At least 3 measurements are needed`                               | 有效识别不足 3 帧：看输出里 `[failure]` 的行，删掉对应 `<n>.jpg`/`<n>.txt` 或补拍                                                                                                                                                 |
| 校验判定「差」                                                            | 板子被碰动过；姿态变化太小；内参和实际分辨率不匹配（先功能 9 重标）；保存时云台没停稳                                                                                                                                                                |
| 平移量明显异常                                                            | 检查四元数方向约定/零漂（采集预览里 yaw/pitch/roll 应随云台转动合理变化）；确认标定板是平的、参数正确                                                                                                                                                 |
| 采集时按 `s` 提示「没收到新的四元数帧」                                             | 串口断流/波特率不对；等 1 秒再按，或重新插线后重启采集                                                                                                                                                                               |
| 采集/标定窗口打不开                                                         | 必须在图形桌面终端运行（`echo $DISPLAY` 非空）                                                                                                                                                                             |
| 画面太暗、圆点板一片黑 / 识别不到                                                 | ① 在采集预览窗口**拖 Exposure / Gain 滑块实时加到能看清**（第 3 行数值同步更新，`mean` 到 60~120 左右再按 `s`；滑块读不到时用 `--exposure-ms 15`/`--gain 16`~`24`）；② 开顶灯/补光灯，避开窗户逆光；③ 板子掉到机位下方/偏心时视野暗，靠近并居中；④ 曝光/增益改了只影响采集画面，数据里只存图+四元数，**已采的旧图不用重采** |
| 画面太亮/反光（白点发白）                                                      | 把曝光降到 5~~8 ms 或增益降到 8~~12 dB；避免灯正对板子反光/窗外逆光；板子不要离镜头太近                                                                                                                                                       |
