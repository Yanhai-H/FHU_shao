# 功能 8 · 棋盘格标定与雷达建图

在 Ubuntu 22.04 的项目根目录执行。首次安装依赖时运行 `sudo apt install libopencv-dev python3-opencv python3-numpy python3-scipy`。

```bash
bash New_Start/08_chessboard_foxglove/start.sh --calibrate
bash New_Start/08_chessboard_foxglove/start.sh
```

第一条命令打开 OpenCV 标定窗口。换几个角度采集棋盘格，按 **S** 保存到 `chessboard_camera_parameters.xml`，按 **Esc** 退出。标定板默认是 **9 列 × 6 行内角点，格边长 25 mm**，按实物修改 `configs/calibration_chessboard.sh` 顶部的参数。使用标定视频时，把视频路径加在 `--calibrate` 后面。

第二条命令打开相机 `0` 和 Mid-360S 雷达数据流。Foxglove 连接 `ws://127.0.0.1:8765`，导入本目录的 `layout.json` 查看原图、去畸变图、占据栅格和 3D 点云。服务在前台运行，按 **Ctrl+C** 结束。两次运行请使用同一工作目录，或用 `--calibration` 指定 XML。去畸变需要相同的镜头设置和图像分辨率。

- 复查录像时传 `--video 录像.mp4`。相机编号通过 `--camera` 修改。
- 只看相机可传 `--no-lidar`，只看地图可传 `--no-camera`。雷达网卡手动指定时，使用 `--lidar-host` 和 `--lidar-ip`。
- 将启动参数换成 `--check` 可验证依赖及已有的标定 XML。

功能 8 复用功能 7 的雷达接收、建图及 Foxglove 数据格式，并使用棋盘格内参矫正相机画面。相机和雷达各用自身坐标系。功能 8 的入口仅用于标定与观测。
