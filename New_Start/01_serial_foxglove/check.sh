#!/usr/bin/env bash
# ============================================================================
# 功能1 辅助：环境自检（只读，不改任何东西）
#
# 把「跑不起来」拆成 8 个可判定的检查项，逐条给结论和修复命令。
# 启动报错时先跑这个，比看长日志快。
# ============================================================================
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../common/env.sh
source "$HERE/../common/env.sh"

LIVE="$PROJECT_ROOT/tools/gimbal_live.py"
BRIDGE="$PROJECT_ROOT/tools/plotter_bridge.py"
LAYOUT="$HERE/layout.json"
UDP_PORT=9871
FOX_PORT=8765

FAIL=0
pass() { ok "$*"; }
fail() { err "$*"; FAIL=$((FAIL + 1)); }
skip() { warn "$*"; }

printf '%s\n' "${C_BLD}功能1 · 环境自检${C_OFF}"
dim "项目根目录: $PROJECT_ROOT"
hr

# ---------------------------------------------------------------- 1. 脚本与布局
echo "${C_BLD}[1/8] 必要文件${C_OFF}"
for f in "$LIVE" "$BRIDGE" "$LAYOUT"; do
  if [ -f "$f" ]; then
    pass "$(basename "$f")"
  else
    fail "缺失: $f"
  fi
done

# ---------------------------------------------------------------- 2. 串口
echo
echo "${C_BLD}[2/8] 串口设备${C_OFF}"
PORT="$(find_serial)" || PORT=""
if [ -n "$PORT" ] && [ -e "$PORT" ]; then
  pass "找到 $PORT"
  [ -r "$PORT" ] && pass "当前用户可读" \
                 || fail "无读权限（sudo usermod -aG dialout \$USER && newgrp dialout）"
  HOLD="$(serial_holders "$PORT")"
  if [ -n "$HOLD" ]; then
    skip "被占用（启动前请停掉对方，否则两边都收不全）："
    printf '%s' "$HOLD" | sed 's/^/        /'
  else
    pass "无人占用"
  fi
else
  fail "未找到串口（/dev/gimbal、by-id、ttyUSB*、ttyACM* 都没有）"
fi

# ---------------------------------------------------------------- 3. ROS2
echo
echo "${C_BLD}[3/8] ROS2 环境${C_OFF}"
if ros_source; then
  pass "已 source $ROS_SETUP（$ROS_DISTRO）"
else
  fail "找不到 $ROS_SETUP"
fi

# ---------------------------------------------------------------- 4. Python
echo
echo "${C_BLD}[4/8] Python 与 rclpy${C_OFF}"
if [ -x "$PY" ]; then
  pass "解释器 $PY  ($("$PY" -V 2>&1))"
else
  fail "$PY 不存在"
fi
if ros_py_ok; then
  pass "import rclpy 正常"
else
  fail "$PY 无法 import rclpy —— 必须用系统 python3.10，不能用 managed 的 3.13"
  dim "PATH 里的 python3 是: $(command -v python3 2>/dev/null || echo 未找到)"
fi

# ---------------------------------------------------------------- 5. Foxglove
echo
echo "${C_BLD}[5/8] foxglove_bridge${C_OFF}"
if command -v ros2 >/dev/null 2>&1; then
  pass "ros2 命令可用"
  if ros2 pkg prefix foxglove_bridge >/dev/null 2>&1; then
    pass "foxglove_bridge 已安装（$(ros2 pkg prefix foxglove_bridge 2>/dev/null)）"
  else
    fail "未安装：sudo apt install ros-\${ROS_DISTRO}-foxglove-bridge"
  fi
else
  fail "找不到 ros2 命令（先 source $ROS_SETUP）"
fi

# ---------------------------------------------------------------- 6. 端口
echo
echo "${C_BLD}[6/8] 端口占用${C_OFF}"
if port_in_use_udp "$UDP_PORT"; then
  skip "UDP $UDP_PORT 被占用"
  dim "若是上次残留：./stop.sh；若是别的程序：start.sh 会自动顺延到 9872 起"
else
  pass "UDP $UDP_PORT 空闲"
fi
if port_in_use_tcp "$FOX_PORT"; then
  skip "TCP $FOX_PORT 被占用"
  dim "start.sh 会自动改用 8766 起，终端会打印实际地址"
else
  pass "TCP $FOX_PORT 空闲"
fi

# ---------------------------------------------------------------- 7. 布局一致性
echo
echo "${C_BLD}[7/8] 布局字段 vs 实际发出字段${C_OFF}"
"$PY" - "$LAYOUT" "$LIVE" <<'PY'
import json, re, sys

layout_path, live_path = sys.argv[1], sys.argv[2]

try:
    with open(layout_path, encoding="utf-8") as f:
        layout = json.load(f)
except Exception as e:                      # noqa: BLE001
    print(f"[fail] 布局 JSON 解析失败: {e}")
    sys.exit(1)

# 递归收集所有 "/gimbal/xxx" 引用
topics = set()
def walk(node):
    if isinstance(node, dict):
        for v in node.values():
            walk(v)
    elif isinstance(node, list):
        for v in node:
            walk(v)
    elif isinstance(node, str) and "/gimbal/" in node:
        topics.add(node.split("/gimbal/", 1)[1].split(".")[0].split("/")[0])

walk(layout)
topics.discard("")

src = open(live_path, encoding="utf-8").read()
# gimbal_live.py 的 emit() 里以 "g_xxx": / "s_xxx": 形式写进 msg
emitted = set(re.findall(r'"(g_[a-z0-9_]+|s_[a-z0-9_]+)"\s*:', src))

extra = {"json"}                            # bridge --raw 额外发布
missing = sorted(t for t in topics if t not in emitted and t not in extra)

if not topics:
    print("[fail] 布局里没有任何 /gimbal/ 引用，导入后会是空面板")
    sys.exit(1)

print(f"[ ok ] 布局引用 {len(topics)} 个字段，脚本发出 {len(emitted)} 个字段")
if missing:
    print(f"[fail] 布局引用了脚本不会发的字段: {', '.join(missing)}")
    sys.exit(1)
print("[ ok ] 所有引用字段都有来源，不会有 NO DATA 面板")
PY
[ $? -ne 0 ] && FAIL=$((FAIL + 1))

# ---------------------------------------------------------------- 8. 日志
echo
echo "${C_BLD}[8/8] 上次运行日志${C_OFF}"
if [ -d "$HERE/logs" ]; then
  for f in bridge.log foxglove.log; do
    if [ -s "$HERE/logs/$f" ]; then
      skip "$f 末尾 3 行："
      tail -n 3 "$HERE/logs/$f" | sed 's/^/        /'
    fi
  done
  [ -s "$HERE/logs/bridge.log" ] || [ -s "$HERE/logs/foxglove.log" ] || pass "暂无日志（还没跑过）"
else
  pass "暂无日志目录"
fi

# ---------------------------------------------------------------- 汇总
echo
hr
if [ "$FAIL" -eq 0 ]; then
  ok "全部检查通过 → 直接运行 ./start.sh"
  exit 0
else
  err "有 $FAIL 项未通过，按上面提示逐个修"
  exit 1
fi
