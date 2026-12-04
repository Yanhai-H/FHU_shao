#!/usr/bin/env bash
# ============================================================================
# 功能2 辅助：环境自检（只读）
#
# 功能2 没有 ROS 依赖，所以检查项比功能1 少，重点在
# 「串口能不能开」「python 标准库够不够」「布局里的字段脚本会不会发」。
# ============================================================================
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../common/env.sh
source "$HERE/../common/env.sh"

APP="$HERE/foxglove_nows.py"
LAYOUT="$HERE/layout.json"
WS_PORT=8765

FAIL=0
pass() { ok "$*"; }
fail() { err "$*"; FAIL=$((FAIL + 1)); }
skip() { warn "$*"; }

printf '%s\n' "${C_BLD}功能2 · 环境自检（无 ROS）${C_OFF}"
dim "项目根目录: $PROJECT_ROOT"
hr

# ---------------------------------------------------------------- 1. 文件
echo "${C_BLD}[1/6] 必要文件${C_OFF}"
for f in "$APP" "$LAYOUT"; do
  [ -f "$f" ] && pass "$(basename "$f")" || fail "缺失: $f"
done

# ---------------------------------------------------------------- 2. 串口
echo
echo "${C_BLD}[2/6] 串口设备${C_OFF}"
PORT="$(find_serial)" || PORT=""
if [ -n "$PORT" ] && [ -e "$PORT" ]; then
  pass "找到 $PORT"
  [ -r "$PORT" ] && pass "当前用户可读" \
                 || fail "无读权限（sudo usermod -aG dialout \$USER && newgrp dialout）"
  HOLD="$(serial_holders "$PORT")"
  if [ -n "$HOLD" ]; then
    skip "被占用（启动前先停掉对方）："
    printf '%s' "$HOLD" | sed 's/^/        /'
  else
    pass "无人占用"
  fi
else
  fail "未找到串口（无硬件时可用 ./start.sh --selftest 验证协议链路）"
fi

# ---------------------------------------------------------------- 3. Python
echo
echo "${C_BLD}[3/6] Python 与依赖${C_OFF}"
if [ -x "$PY" ]; then
  pass "解释器 $PY ($("$PY" -V 2>&1))"
else
  fail "$PY 不存在"
fi
if "$PY" -c 'import socket,select,struct,termios,json,hashlib,base64,select' 2>/dev/null; then
  pass "标准库齐全（socket/select/struct/termios/json/hashlib/base64）"
else
  fail "标准库缺失"
fi

# 这版故意不依赖 ROS：源码里出现 rclpy / rospy 就说明拿错了文件
if grep -qE '^\s*(import|from)\s+(rclpy|rospy)' "$APP" 2>/dev/null; then
  fail "源码里出现 rclpy/rospy —— 这不是纯标准库版本"
else
  pass "无 ROS 依赖（未 import rclpy/rospy）"
fi

# ---------------------------------------------------------------- 4. 端口
echo
echo "${C_BLD}[4/6] WebSocket 端口${C_OFF}"
if port_in_use_tcp "$WS_PORT"; then
  skip "TCP $WS_PORT 被占用"
  dim "start.sh 会自动顺延到 8766 起，终端会打印实际地址"
else
  pass "TCP $WS_PORT 空闲"
fi

# ---------------------------------------------------------------- 5. 布局 vs 频道
echo
echo "${C_BLD}[5/6] 布局字段 vs 脚本频道${C_OFF}"
"$PY" - "$LAYOUT" "$APP" <<'PY'
import ast, json, sys

layout_path, app_path = sys.argv[1], sys.argv[2]

# 从源码 AST 取 FIELDS，避免 import 触发副作用
src = open(app_path, encoding="utf-8").read()
tree = ast.parse(src)
fields = None
for node in tree.body:
    if isinstance(node, ast.Assign) and len(node.targets) == 1:
        t = node.targets[0]
        if isinstance(t, ast.Name) and t.id == "FIELDS":
            fields = [e.value for e in node.value.elts]
if fields is None:
    print("[fail] 源码里找不到 FIELDS 列表")
    sys.exit(1)

try:
    layout = json.load(open(layout_path, encoding="utf-8"))
except Exception as e:                       # noqa: BLE001
    print(f"[fail] 布局 JSON 解析失败: {e}")
    sys.exit(1)

refs = set()
def walk(n):
    if isinstance(n, dict):
        for v in n.values(): walk(v)
    elif isinstance(n, list):
        for v in n: walk(v)
    elif isinstance(n, str) and "/gimbal/" in n:
        refs.add(n.split("/gimbal/", 1)[1].split(".")[0])
walk(layout)

if not refs:
    print("[fail] 布局里没有任何 /gimbal/ 引用")
    sys.exit(1)

missing = sorted(r for r in refs if r not in fields)
print(f"[ ok ] 脚本 advertise {len(fields)} 个频道，布局引用 {len(refs)} 个字段")
if missing:
    print(f"[fail] 布局引用了脚本不会发的字段: {', '.join(missing)}")
    sys.exit(1)
print("[ ok ] 引用字段全部有来源，不会出现 NO DATA 面板")
PY
[ $? -ne 0 ] && FAIL=$((FAIL + 1))

# ---------------------------------------------------------------- 6. 残留
echo
echo "${C_BLD}[6/6] 运行状态${C_OFF}"
NOWSRUN="$(nows_pids)"
if [ -n "$NOWSRUN" ]; then
  skip "已有实例在跑（pid: $(echo $NOWSRUN | tr '\n' ' ')）"
  dim "停掉: ./stop.sh"
else
  pass "没有残留实例"
fi

echo
hr
if [ "$FAIL" -eq 0 ]; then
  ok "全部检查通过 → ./start.sh"
  exit 0
else
  err "有 $FAIL 项未通过，按上面提示处理"
  exit 1
fi
