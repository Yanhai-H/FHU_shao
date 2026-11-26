#!/usr/bin/env bash
# 一键启动 Foxglove 可视化链路
#
#   Plotter(UDP 9870) -> plotter_bridge.py -> ROS2 -> foxglove_bridge(:8765)
#
# 用法:
#   ./foxglove.sh            启动两个桥，Ctrl-C 一起退出
#   ./foxglove.sh --studio   同时打开 Foxglove Studio

set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT" || exit 1

if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "错误: 未找到 /opt/ros/humble/setup.bash" >&2
  exit 1
fi

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash

export LD_LIBRARY_PATH="$ROOT/io/hikrobot/lib/amd64:$ROOT/io/mindvision/lib/amd64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

PY_PID=""
FG_PID=""

cleanup() {
  [ -n "$PY_PID" ] && kill "$PY_PID" 2>/dev/null
  [ -n "$FG_PID" ] && kill "$FG_PID" 2>/dev/null
}
trap cleanup INT TERM EXIT

echo "启动 JSON -> ROS2 桥 (UDP 9870) ..."
/usr/bin/python3 tools/plotter_bridge.py &
PY_PID=$!

sleep 1

echo "启动 foxglove_bridge (ws://0.0.0.0:8765) ..."
ros2 run foxglove_bridge foxglove_bridge &
FG_PID=$!

if [ "${1:-}" = "--studio" ]; then
  sleep 2
  echo "打开 Foxglove Studio ..."
  foxglove-studio &
fi

cat <<'TIP'

------------------------------------------------------------------
已就绪。Foxglove Studio 里:
  Open connection -> Foxglove WebSocket -> ws://localhost:8765
然后另开终端跑数据源:
  ./run_test.sh auto_aim_test --end-index=200
------------------------------------------------------------------
按 Ctrl-C 结束。

TIP

wait
