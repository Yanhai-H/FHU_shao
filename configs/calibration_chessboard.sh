#!/usr/bin/env bash
set -eu

# 在项目根目录运行 bash configs/calibration_chessboard.sh [标定视频]
# 按实物填写横向和纵向的内角点数，以及单格边长（毫米）。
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

input_arg="-ci=$camera_id"
if (( $# == 1 )); then
    input_arg="-v=$1"
fi

exec opencv_interactive-calibration -t=chessboard \
    "-w=$pattern_cols" "-h=$pattern_rows" "-sz=$square_size_mm" \
    "$input_arg" "-of=$output_file"
