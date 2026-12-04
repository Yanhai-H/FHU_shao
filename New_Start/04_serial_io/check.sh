#!/usr/bin/env bash
# ============================================================================
# 功能4 辅助：环境自检（只读，不会向下位机写任何字节）
#
# 和 start.sh 的区别：start.sh 只做"能不能启动"的必要检查，
# 这里把每一环都摊开，尤其是「布局引用的通道脚本会不会发」和「协议字节对不对」。
#
#   ./check.sh                全量检查
#   ./check.sh --probe        额外做一次真实收帧体检（读 2 秒）
#   ./check.sh --port /dev/ttyUSB0 --baud 115200
# ============================================================================
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../common/env.sh
source "$HERE/../common/env.sh"

PORT=""
BAUD=115200
WS_PORT=8765
CTRL_PORT=9872
DO_PROBE=0

while [ $# -gt 0 ]; do
  case "$1" in
    --port)      PORT="${2:-}"; shift 2 ;;
    --baud)      BAUD="${2:-115200}"; shift 2 ;;
    --ws-port)   WS_PORT="${2:-8765}"; shift 2 ;;
    --ctrl-port) CTRL_PORT="${2:-9872}"; shift 2 ;;
    --probe)     DO_PROBE=1; shift ;;
    --no-probe)  DO_PROBE=0; shift ;;
    -h|--help)   sed -n '3,14p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *)           warn "忽略未知参数: $1"; shift ;;
  esac
done

FAIL=0
pass() { ok "$*"; }
fail() { err "$*"; FAIL=$((FAIL + 1)); }
skip() { warn "$*"; }

printf '%s\n' "${C_BLD}功能4 · 环境自检${C_OFF}"
dim "项目根目录: $PROJECT_ROOT"
hr

# ---------------------------------------------------------------- 1. 文件
echo "${C_BLD}[1/8] 必要文件${C_OFF}"
for f in serial_io.py tx.py io_check.py proto.py \
         layout_1_link.json layout_2_loop.json layout_1_link_all.json; do
  [ -f "$HERE/$f" ] && pass "$f" || fail "缺失: $HERE/$f"
done

# ---------------------------------------------------------------- 2. 协议
echo
echo "${C_BLD}[2/8] 协议字节（与 C++ io/gimbal/gimbal.hpp 对齐）${C_OFF}"
if "$PY" "$HERE/proto.py" 2>&1 | sed 's/^/        /'; then
  pass "6 项全过：下行 29 字节 / 上行 43 字节 / CRC 能抓单字节错误"
else
  fail "协议自检未通过（上面有具体项）"
fi

# ---------------------------------------------------------------- 3. 串口
echo
echo "${C_BLD}[3/8] 串口设备${C_OFF}"
if [ -z "$PORT" ]; then PORT="$(find_serial)" || PORT=""; fi
if [ -n "$PORT" ] && [ -e "$PORT" ]; then
  pass "找到 $PORT"
  if [ -r "$PORT" ] && [ -w "$PORT" ]; then
    pass "可读可写（下发需要写权限）"
  else
    fail "权限不足（sudo usermod -aG dialout \$USER && newgrp dialout）"
  fi
  HOLD="$(serial_holders "$PORT")"
  if [ -n "$HOLD" ]; then
    fail "已被占用（本功能要独占，否则收不全、下发会抢写）："
    printf '%s' "$HOLD" | sed 's/^/        /'
  else
    pass "无人占用"
  fi
else
  fail "未找到串口（无硬件可用 ./start.sh --selftest 验证协议与布局）"
fi

# ---------------------------------------------------------------- 4. python
echo
echo "${C_BLD}[4/8] Python 与依赖${C_OFF}"
if [ -x "$PY" ]; then
  pass "解释器 $PY ($("$PY" -V 2>&1))"
else
  fail "$PY 不存在"
fi
if "$PY" -c 'import socket,select,struct,termios,json,hashlib,base64' 2>/dev/null; then
  pass "标准库齐全（socket/select/struct/termios/json/hashlib/base64）"
else
  fail "标准库缺失"
fi
if grep -qE '^\s*(import|from)\s+(rclpy|rospy)' "$HERE/serial_io.py" 2>/dev/null; then
  fail "serial_io.py 里出现 rclpy/rospy —— 这不是纯标准库版本"
else
  pass "无 ROS 依赖"
fi

# ---------------------------------------------------------------- 5. 端口
echo
echo "${C_BLD}[5/8] 端口${C_OFF}"
if port_in_use_tcp "$WS_PORT"; then
  skip "TCP $WS_PORT 被占用（start.sh 会自动顺延，终端会打印实际值）"
else
  pass "TCP $WS_PORT 空闲（Foxglove WebSocket）"
fi
if port_in_use_udp "$CTRL_PORT"; then
  skip "UDP $CTRL_PORT 被占用（start.sh 会自动顺延）"
else
  pass "UDP $CTRL_PORT 空闲（指令口）"
fi

# ---------------------------------------------------------------- 6. 布局
echo
echo "${C_BLD}[6/8] 布局字段 vs 脚本频道${C_OFF}"
LAYOUTS=("$HERE/layout_1_link.json" "$HERE/layout_2_loop.json")
# 全量布局存在就一起校验（覆盖 49 个通道那张）
[ -f "$HERE/layout_1_link_all.json" ] && LAYOUTS+=("$HERE/layout_1_link_all.json")
"$PY" - "${LAYOUTS[@]}" "$HERE/serial_io.py" <<'PY'
import ast, json, sys

layouts, app_path = sys.argv[1:-1], sys.argv[-1]

src = open(app_path, encoding="utf-8").read()
fields = None
for node in ast.parse(src).body:
    if isinstance(node, ast.Assign) and len(node.targets) == 1:
        t = node.targets[0]
        if isinstance(t, ast.Name) and t.id == "FIELDS":
            fields = [e.value for e in node.value.elts]
if fields is None:
    print("[fail] serial_io.py 里找不到 FIELDS 列表")
    sys.exit(1)

allrefs = set()
bad = []
for lp in layouts:
    try:
        layout = json.load(open(lp, encoding="utf-8"))
    except Exception as e:                       # noqa: BLE001
        print(f"[fail] {lp} 解析失败: {e}")
        sys.exit(1)

    if not isinstance(layout.get("layout"), dict):
        print(f"[fail] {lp} 的 layout 不是嵌套对象（会报 Unknown panel type）")
        sys.exit(1)

    refs = set()
    def walk(n):
        if isinstance(n, dict):
            for v in n.values(): walk(v)
        elif isinstance(n, list):
            for v in n: walk(v)
        elif isinstance(n, str) and n.startswith("/io/"):
            refs.add(n.split("/io/", 1)[1].split(".")[0])
    walk(layout)
    if not refs:
        print(f"[fail] {lp} 里没有任何 /io/ 引用")
        sys.exit(1)
    allrefs |= refs
    miss = sorted(r for r in refs if r not in fields)
    if miss:
        bad.append((lp, miss))

print(f"[ ok ] 脚本 advertise {len(fields)} 个频道，{len(layouts)} 个布局共引用 {len(allrefs)} 个字段")
if bad:
    for lp, miss in bad:
        print(f"[fail] {lp} 引用了脚本不会发的字段: {', '.join(miss)}")
    sys.exit(1)
unused = sorted(f for f in fields if f not in allrefs)
print("[ ok ] 布局引用全部有来源，不会出现 NO DATA 面板")
if unused:
    print(f"       注：有 {len(unused)} 个通道没进布局（脚本照发，只是没面板）："
          f"{', '.join(unused[:8])}{' ...' if len(unused) > 8 else ''}")
PY
[ $? -ne 0 ] && FAIL=$((FAIL + 1))

# ---------------------------------------------------------------- 7. 收帧体检
echo
echo "${C_BLD}[7/8] 收帧体检${C_OFF}"
if [ "$DO_PROBE" = "1" ]; then
  if [ -n "$PORT" ] && [ -e "$PORT" ]; then
    # io_check.py 默认只读；这里绝不加 --tx-test，体检不动云台
    OUT="$("$PY" "$HERE/io_check.py" -p "$PORT" -b "$BAUD" -t 2 2>&1)"
    RC=$?
    printf '%s\n' "$OUT" | sed 's/^/        /'
    if [ "$RC" -eq 0 ]; then
      pass "下位机在发，帧可解析"
    else
      fail "收帧异常（退出码 $RC，见上面的结论）"
    fi
  else
    skip "没有串口，跳过"
  fi
else
  skip "未开启（加 --probe 会读 2 秒真实串口，只读）"
fi

# ---------------------------------------------------------------- 8. 运行状态
echo
echo "${C_BLD}[8/8] 运行状态${C_OFF}"
RUNNING="$(ps -eo pid=,args= 2>/dev/null | awk '$2 ~ /python/ && /serial_io\.py/ {print $1}' | tr '\n' ' ')"
if [ -n "${RUNNING// /}" ]; then
  skip "已有收发台在跑（pid: ${RUNNING% }）"
  if "$PY" "$HERE/tx.py" --status --ctrl-port "$CTRL_PORT" >$HERE/logs/.status.$$ 2>&1; then
    sed 's/^/        /' $HERE/logs/.status.$$
    pass "指令口有响应"
  else
    sed 's/^/        /' $HERE/logs/.status.$$
    skip "指令口没响应（它可能用了别的 --ctrl-port）"
  fi
  rm -f $HERE/logs/.status.$$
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
