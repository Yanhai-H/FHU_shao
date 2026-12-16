#!/usr/bin/env bash
# 功能 9 · 环境自检（ROS2 / camera_calibration / rclpy / MVS SDK / 相机）
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$HERE/start.sh" --check
