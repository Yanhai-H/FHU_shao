#!/usr/bin/env bash
# ============================================================================
# New_Start 公共环境（被各功能脚本 source，不单独执行）
#
# 只做四件事：定路径、定颜色/日志函数、找串口、探 ROS2。
# 各功能目录下的 *.sh 一律 `source "$HERE/../common/env.sh"`，不要重复实现。
# ============================================================================

# 目录锚定：common/ 的上一级就是 New_Start/，再上一级是 sp_vision_25/
NS_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PROJECT_ROOT="$(cd "$NS_ROOT/.." && pwd)"

# ROS2 安装位置（可用环境变量覆盖，如 ROS_SETUP=/opt/ros/foxy/setup.bash）
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"

# ⚠ 必须是系统 python3.10：rclpy 只给 3.10 编过。
# PATH 里的 python3 可能是 managed 的 3.13，import rclpy 会直接失败。
PY=/usr/bin/python3

# ---------------------------------------------------------------- 颜色 / 日志
if [ -t 1 ]; then
  C_RED=$'\033[31m'; C_GRN=$'\033[32m'; C_YEL=$'\033[33m'
  C_CYN=$'\033[36m'; C_DIM=$'\033[2m'; C_BLD=$'\033[1m'; C_OFF=$'\033[0m'
else
  C_RED=; C_GRN=; C_YEL=; C_CYN=; C_DIM=; C_BLD=; C_OFF=
fi

info() { printf '%s[info]%s %s\n' "$C_CYN" "$C_OFF" "$*"; }
ok()   { printf '%s[ ok ]%s %s\n' "$C_GRN" "$C_OFF" "$*"; }
warn() { printf '%s[warn]%s %s\n' "$C_YEL" "$C_OFF" "$*" >&2; }
err()  { printf '%s[fail]%s %s\n' "$C_RED" "$C_OFF" "$*" >&2; }
dim()  { printf '%s        %s%s\n' "$C_DIM" "$*" "$C_OFF"; }
hr()   { printf '%s%s%s\n' "$C_DIM" "------------------------------------------------------------" "$C_OFF"; }
die()  { err "$*"; exit 1; }

# ---------------------------------------------------------------- ROS2
# source 后返回 0；找不到 setup.bash 返回 1
# ⚠ 必须在 source 前后临时关掉 `set -u`：ROS2 的 setup.bash 内部大量引用
#   未定义变量（AMENT_TRACE_SETUP_FILES 等），在 -u 下会直接 "unbound variable"
#    让整个脚本静默退出，表现为"跑到一半什么都没打印就没了"。
ros_source() {
  [ -f "$ROS_SETUP" ] || return 1
  set +u
  # shellcheck disable=SC1090
  source "$ROS_SETUP" >/dev/null 2>&1
  local rc=$?
  set -u
  return $rc
}

# 用 $PY 能不能 import rclpy（这才是 plotter_bridge 真正需要的）
ros_py_ok() { "$PY" -c 'import rclpy' >/dev/null 2>&1; }

# ---------------------------------------------------------------- 串口
# 查找优先级：
#   1. /dev/gimbal         —— udev SYMLINK 建的固定名（最稳，换口也不变）
#   2. /dev/serial/by-id/* —— 系统自动建，内核保证，不依赖自定义规则
#   3. /dev/ttyUSB* /dev/ttyACM* —— 兜底
# 成功时 echo 设备路径并返回 0；找不到返回 1
find_serial() {
  local d
  [ -e /dev/gimbal ] && { echo /dev/gimbal; return 0; }

  for d in /dev/serial/by-id/*; do
    [ -e "$d" ] && { echo "$d"; return 0; }
  done

  for d in /dev/ttyUSB* /dev/ttyACM*; do
    [ -e "$d" ] && { echo "$d"; return 0; }
  done

  return 1
}

# 谁正打开着这个串口（by-id 是软链，先解析成真实节点）
# 输出每行 "pid=xxx cmd"，没人占用时输出空
serial_holders() {
  local node="$1" p fd link out=""
  node="$(readlink -f "$node" 2>/dev/null || echo "$node")"

  for p in /proc/[0-9]*; do
    [ -d "$p/fd" ] || continue
    for fd in "$p"/fd/*; do
      link="$(readlink "$fd" 2>/dev/null)" || continue
      [ "$link" = "$node" ] || continue
      out+="pid=$(basename "$p") $(tr '\0' ' ' < "$p/cmdline" 2>/dev/null)"$'\n'
      break
    done
  done

  printf '%s' "$out"
}

# ---------------------------------------------------------------- 端口
# 注意：不要用 `ss | grep -q`，pipefail 下 grep 命中即退会让 ss 吃 SIGPIPE(141)，
# 整条管道被判失败，出现"端口明明被占用却报空闲"的假阴性。统一先取全量再匹配。
port_in_use_udp() {
  local out; out="$(ss -lun 2>/dev/null)"
  case "$out" in *":$1 "*) return 0 ;; esac
  return 1
}
port_in_use_tcp() {
  local out; out="$(ss -ltn 2>/dev/null)"
  case "$out" in *":$1 "*) return 0 ;; esac
  return 1
}

# 从 base 开始向后找第一个空闲端口（最多试 n 个），成功 echo 端口号
find_free_udp() {
  local base="$1" n="${2:-10}" i
  for ((i = 0; i < n; i++)); do
    port_in_use_udp $((base + i)) || { echo $((base + i)); return 0; }
  done
  return 1
}
find_free_tcp() {
  local base="$1" n="${2:-10}" i
  for ((i = 0; i < n; i++)); do
    port_in_use_tcp $((base + i)) || { echo $((base + i)); return 0; }
  done
  return 1
}

# 启动一个后台进程并写 pid 文件；0.8 秒内退出则打印日志并失败
# 用法: spawn_bg <名字> <日志> <pid文件> <命令...>
#
# 用 setsid 让它自成进程组：ros2 run 本身是个 python 启动器，它会再 fork 真正的
# 节点进程，只 kill 启动器 pid 会留下孤儿节点继续占着 8765 端口。自成一组后可以
# 用 `kill -- -PGID` 一次收掉整组。
spawn_bg() {
  local name="$1" log="$2" pidf="$3"; shift 3
  mkdir -p "$(dirname "$log")" "$(dirname "$pidf")"
  setsid "$@" >"$log" 2>&1 &
  local pid=$!
  echo "$pid" >"$pidf"
  sleep 0.8
  if ! kill -0 "$pid" 2>/dev/null; then
    err "$name 启动后立即退出，日志末尾："
    tail -n 15 "$log" >&2
    return 1
  fi
  return 0
}

# 按 pid 文件停止进程（整组）
kill_pidf() {
  local pidf="$1" name="$2" pid
  [ -f "$pidf" ] || return 0
  pid="$(cat "$pidf" 2>/dev/null)"
  if [ -n "${pid:-}" ] && kill -0 "$pid" 2>/dev/null; then
    kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null
    sleep 0.4
    kill -KILL -- "-$pid" 2>/dev/null || kill -KILL "$pid" 2>/dev/null
    ok "$name 已停止 (pid=$pid)"
  fi
  rm -f "$pidf"
}

# 找出正在跑的 python 版 foxglove_nows.py
# 不能用 `pgrep -f foxglove_nows.py`：调用方自己的命令行里就含这个字符串
# （`bash -c "... ./check.sh"`），会把 shell 本身也匹配进来，产生假阳性。
# 这里判断「第一个参数是 python」，shell 进程的 $2 是 -c，自然被排除。
nows_pids() {
  ps -eo pid=,args= 2>/dev/null \
    | awk '$2 ~ /python/ && /foxglove_nows\.py/ {print $1}'
}
