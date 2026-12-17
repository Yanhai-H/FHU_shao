#!/usr/bin/env bash
# 功能11 环境自检：python 依赖 / 串口 / 布局 / 端口
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../common/env.sh
source "$HERE/../common/env.sh"

FAIL=0
pass() { ok "$*"; }
fail() { err "$*"; FAIL=1; }

hr
info "功能11 自检"
hr

# 1) python 与依赖
if [ -x "$PY" ]; then
  pass "python: $PY ($("$PY" -V 2>&1))"
else
  fail "找不到 $PY"
fi

"$PY" - "$HERE" <<'EOF'
import os, sys
here = sys.argv[1]
root = os.path.abspath(os.path.join(here, "..", ".."))
f7 = os.path.join(root, "New_Start", "07_sentry_lidar_foxglove")
sys.path.insert(0, f7)
import elec_protocol as ep
import foxglove_sentry as f7mod
print("import ok: elec_protocol UP_LEN=%d, foxglove_sentry.Hub=%s" % (ep.UP_LEN, f7mod.Hub.__name__))
EOF
if [ $? -eq 0 ]; then
  pass "依赖导入正常（复用 07 的 elec_protocol + foxglove_sentry）"
else
  fail "依赖导入失败（检查 $PROJECT_ROOT/New_Start/07_sentry_lidar_foxglove）"
fi

# 2) 布局
LAYOUT="$HERE/layout.json"
if [ -f "$LAYOUT" ]; then
  if "$PY" "$PROJECT_ROOT/tools/check_foxglove_layout.py" "$LAYOUT" >/dev/null 2>&1; then
    pass "布局校验通过: $LAYOUT"
  else
    fail "布局校验失败: $LAYOUT（重新生成：$PY $HERE/make_layout.py --check）"
  fi
else
  fail "缺少 layout.json（生成：$PY $HERE/make_layout.py --check）"
fi

# 3) 串口
if PORT="$(find_serial)"; then
  pass "串口: $PORT"
  holders="$(serial_holders "$PORT" || true)"
  if [ -n "$holders" ]; then
    warn "$PORT 当前被占用："
    printf '%s' "$holders" | sed 's/^/        /' >&2
  fi
else
  warn "没找到串口（/dev/gimbal、/dev/serial/by-id/*、/dev/ttyUSB*）"
  dim "没有电控也能看界面：./start.sh --sim"
fi

# 4) WS 端口
if port_in_use_tcp 8765; then
  warn "TCP 8765 已被占用（start.sh 会自动顺延，或手动 --ws-port 8766）"
else
  pass "TCP 8765 空闲"
fi

hr
if [ "$FAIL" -eq 0 ]; then
  ok "自检通过"
else
  err "自检有问题（见上）"
fi
exit "$FAIL"
