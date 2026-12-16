#!/usr/bin/env bash
set -eu

# 在项目根目录运行 bash configs/calibration_chessboard.sh [标定视频]
# 按实物填写横向和纵向的内角点数，以及单格边长（毫米）。
#
# 注意：本脚本调用的 opencv_interactive-calibration 只能读 V4L2 摄像头
#（/dev/video0 这类）或视频文件。海康 MV-CS060 等 USB3 工业相机不走 UVC，
# 系统里不会出现 /dev/video0，用它一定失败 —— 那种情况请改用工作区里的
# hik_chessboard_calib.py（见下方提示）。
pattern_cols=9
pattern_rows=6
square_size_mm=25
camera_id=0
output_file=chessboard_camera_parameters.xml

if (( $# > 1 )); then
    printf '%s\n' '用法：bash configs/calibration_chessboard.sh [标定视频]' >&2
    exit 2
fi
if ! command -v opencv_interactive-calibration >/dev/null 2>&1; then
    printf '%s\n' '请先安装 OpenCV 标定工具：sudo apt install libopencv-dev' >&2
    exit 127
fi

# 没有摄像头也不给视频时，别让工具吐一句 "Unable to open video source"
# 就以 0 退出（看起来像"跑完了、什么都没发生"），在这里把原因说清楚。
if (( $# == 0 )) && ! ls /dev/video* >/dev/null 2>&1; then
    if command -v lsusb >/dev/null 2>&1 && lsusb 2>/dev/null | grep -q '2bdf:'; then
        printf '%s\n' \
            '检测到海康工业相机（USB 2bdf:*），但它不走 UVC，不会生成 /dev/video0，' \
            'opencv_interactive-calibration 打不开它。请改用海康取流标定：' \
            '' \
            '  /usr/bin/python3 /home/feihu/WorkBuddy/FHU/hik_chessboard_calib.py' \
            '' \
            '已有图片/视频时也能直接标：' \
            '  /usr/bin/python3 /home/feihu/WorkBuddy/FHU/hik_chessboard_calib.py --from-dir 图片目录' \
            '  /usr/bin/python3 /home/feihu/WorkBuddy/FHU/hik_chessboard_calib.py --from-video 录像.mp4' >&2
        exit 1
    fi
    printf '%s\n' \
        '未找到 /dev/video* 摄像头，也没有指定视频文件。' \
        '本工具只能读 V4L2 摄像头或视频文件，用法：' \
        '  bash configs/calibration_chessboard.sh 标定录像.mp4' >&2
    exit 1
fi

input_arg="-ci=$camera_id"
if (( $# == 1 )); then
    input_arg="-v=$1"
fi

exec opencv_interactive-calibration -t=chessboard \
    "-w=$pattern_cols" "-h=$pattern_rows" "-sz=$square_size_mm" \
    "$input_arg" "-of=$output_file"
