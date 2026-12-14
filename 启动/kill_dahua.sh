#!/usr/bin/env bash
# =============================================================================
# 彻底切断大华 MVviewer 对系统库搜索路径的污染
#
# 背景
# -----
# 大华 MVviewer 的相机 SDK 叫 libMVSDK.so，与本仓库迈德威视(MindVision)的库
# 完全同名，但**没有** CameraSetAeState 这个符号。大华安装时会做三件事：
#
#   1) /etc/ld.so.conf.d/MV_SDK.conf           → 把 /opt/DahuaTech/MVviewer/lib
#                                                注册进系统链接器缓存
#   2) /usr/lib/libMVSDK.so -> /opt/DahuaTech/...  → 默认搜索路径里也有一份
#   3) ~/.bashrc: export LD_LIBRARY_PATH=/opt/DahuaTech/MVviewer/lib:$LD_LIBRARY_PATH
#
# 结果：任何需要 libMVSDK.so 的程序都会加载到大华那份，运行时报
#   symbol lookup error: ... undefined symbol: CameraSetAeState
#
# 远不止 MVSDK 一项：/opt/DahuaTech/MVviewer/lib 里还塞了一份 ffmpeg
# （libavcodec.so.58 / libswscale.so.5 等），会把 OpenCV 自己的 ffmpeg 顶掉。
#
# 本工程已经在代码层面解决（默认「海康专用构建」，二进制不含 libMVSDK.so），
# 这个脚本负责把系统层面的污染也清干净，让整机只走海康。
#
# 用法
# ----
#   sudo bash 启动/kill_dahua.sh            # 执行清理（自动备份）
#   sudo bash 启动/kill_dahua.sh --check    # 只看现状，不改任何东西
#   sudo bash 启动/kill_dahua.sh --restore  # 从最近一次备份还原
#
# 所有被移走的东西都进 /var/backups/dahua-pollution/<时间戳>/，可完整还原。
# =============================================================================
set -uo pipefail

# 以下路径支持环境变量覆盖，方便在临时目录里做自测（见 启动/kill_dahua.sh --selftest）
STATE_ROOT="${SP_DAHUA_STATE_ROOT:-/var/backups/dahua-pollution}"
CONF="${SP_DAHUA_CONF:-/etc/ld.so.conf.d/MV_SDK.conf}"
USRLIB="${SP_DAHUA_USRLIB:-/usr/lib}"

# 非默认 CONF 视为自测：不真的重建系统缓存
LDCONFIG=(ldconfig)
[ "$CONF" != "/etc/ld.so.conf.d/MV_SDK.conf" ] && LDCONFIG=(true)

case "${1:-}" in
  --check)    MODE="check" ;;
  --restore)  MODE="restore" ;;
  --selftest) MODE="selftest" ;;
  "")         MODE="remove" ;;
  -h|--help)  sed -n '2,32p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
  *)          echo "未知参数: $1（-h 看用法）"; exit 2 ;;
esac

# 自测：在临时目录里造一套假环境跑完整流程，不碰任何系统文件
if [ "$MODE" = "selftest" ]; then
  T="$(mktemp -d)"
  mkdir -p "$T/etc" "$T/usrlib"
  printf '/opt/DahuaTech/MVviewer/lib\n' > "$T/etc/MV_SDK.conf"
  : > "$T/usrlib/libMVSDK.so"
  printf 'export PATH=/usr/bin\n# keep me\nexport LD_LIBRARY_PATH=/opt/DahuaTech/MVviewer/lib:$LD_LIBRARY_PATH\necho done\n' > "$T/.bashrc"
  export SP_DAHUA_STATE_ROOT="$T/backups" SP_DAHUA_CONF="$T/etc/MV_SDK.conf" \
         SP_DAHUA_USRLIB="$T/usrlib" SP_DAHUA_BASHRCS="$T/.bashrc"
  echo "== 自测环境: $T =="
  bash "$0" --check; echo "-- check 退出码 $?（预期 1）"
  bash "$0"; echo "-- remove 退出码 $?（预期 0）"
  echo "-- 清理后 bashrc:"; sed 's/^/   /' "$T/.bashrc"
  echo "-- 清理后 conf 存在? $([ -e "$T/etc/MV_SDK.conf" ] && echo yes || echo no)（预期 no）"
  echo "-- usrlib 剩下:"; ls "$T/usrlib" | sed 's/^/   /'
  bash "$0" --check; echo "-- 复检退出码 $?（预期 0）"
  bash "$0" --restore; echo "-- restore 退出码 $?"
  echo "-- 还原后 bashrc:"; sed 's/^/   /' "$T/.bashrc"
  echo "-- 还原后 conf 存在? $([ -e "$T/etc/MV_SDK.conf" ] && echo yes || echo no)（预期 yes）"
  echo "-- 还原后 usrlib 剩下:"; ls "$T/usrlib" | sed 's/^/   /'
  rm -rf "$T"
  exit 0
fi

if [ "$(id -u)" -ne 0 ]; then
  echo "需要 root：sudo bash $0 ${1:-}"
  exit 1
fi

# 要处理的 bashrc 列表。
# sudo 调用时 SUDO_USER 是真实用户；直接 root 登录（本机常态）时，
# ~ 是 /root，真正被 source 的是 /home/*/.bashrc，必须都覆盖到。
BASHRCS=()
if [ -n "${SP_DAHUA_BASHRCS:-}" ]; then
  IFS=':' read -r -a BASHRCS <<< "$SP_DAHUA_BASHRCS"
elif [ -n "${SUDO_USER:-}" ] && [ "$SUDO_USER" != "root" ]; then
  BASHRCS+=("$(getent passwd "$SUDO_USER" | cut -d: -f6)/.bashrc")
elif [ "$(id -u)" -eq 0 ]; then
  for f in /home/*/.bashrc /root/.bashrc; do
    [ -f "$f" ] && BASHRCS+=("$f")
  done
else
  BASHRCS+=("$HOME/.bashrc")
fi

# 大华往 /usr/lib 里放的东西（/usr/lib 是默认搜索路径，优先级很高）
USRLIB_ITEMS=(
  libMVSDK.so
  libMVSDK.so.2.1.0.127634
  libMVSDKGuiQt.so
  libMVSDKGuiQt.so.1
)

bold() { printf '\033[1m%s\033[0m\n' "$*"; }
ok()   { printf '\033[32m[ ok ]\033[0m %s\n' "$*"; }
warn() { printf '\033[33m[ ?? ]\033[0m %s\n' "$*"; }
bad()  { printf '\033[31m[ !! ]\033[0m %s\n' "$*"; }
info() { printf '\033[36m[ .. ]\033[0m %s\n' "$*"; }

# ---------------------------------------------------------------------------
# 现状体检
# ---------------------------------------------------------------------------
do_check() {
  local rc=0
  bold "== 大华污染体检 =="

  if [ -f "$CONF" ]; then
    bad "ldconfig 注册文件仍在: $CONF"
    sed 's/^/        /' "$CONF"
    rc=1
  else
    ok "ldconfig 注册文件已移除"
  fi

  # 自测模式下 CONF 是假的，ld.so.cache 检查没有意义
  if [ "$CONF" = "/etc/ld.so.conf.d/MV_SDK.conf" ]; then
    case "$(ldconfig -p 2>/dev/null)" in
      *DahuaTech*) bad "ld.so.cache 里仍有 /opt/DahuaTech 条目"; rc=1 ;;
      *)           ok "ld.so.cache 干净" ;;
    esac
  else
    info "[自测] 跳过 ld.so.cache 检查"
  fi

  local hit f any=0
  for f in "${BASHRCS[@]}"; do
    # 只认「生效的」export 行，被注释掉的不算
    hit=$(grep -n '^[[:space:]]*export[[:space:]]\+LD_LIBRARY_PATH=.*DahuaTech' "$f" 2>/dev/null)
    if [ -n "$hit" ]; then
      bad "$f 里仍注入 LD_LIBRARY_PATH:"
      echo "$hit" | sed 's/^/        /'
      rc=1; any=1
    fi
  done
  [ $any -eq 0 ] && ok "bashrc 无大华注入（查了 ${#BASHRCS[@]} 个文件）"

  local it
  for it in "${USRLIB_ITEMS[@]}"; do
    if [ -e "$USRLIB/$it" ] || [ -L "$USRLIB/$it" ]; then
      warn "$USRLIB/$it 存在 -> $(readlink -f "$USRLIB/$it" 2>/dev/null)"
      rc=1
    fi
  done
  [ $rc -eq 0 ] && ok "$USRLIB 无大华残留" || true

  # 关键验证：工程二进制到底还依不依赖 libMVSDK.so
  local bin
  for bin in build/camera_test build/sentry_noros build/standard; do
    [ -x "$bin" ] || continue
    if readelf -d "$bin" 2>/dev/null | grep -q 'libMVSDK\.so'; then
      bad "$bin 仍依赖 libMVSDK.so（旧构建，需重新编译）"
      rc=1
    else
      ok "$bin 不依赖 libMVSDK.so"
    fi
  done

  echo
  [ $rc -eq 0 ] && echo "结论: 已经是纯海康环境" || echo "结论: 仍有大华残留，执行 sudo bash $0"
  return $rc
}

# ---------------------------------------------------------------------------
# 清理
# ---------------------------------------------------------------------------
do_remove() {
  local stamp dir
  stamp="$(date +%Y%m%d-%H%M%S)"
  dir="$STATE_ROOT/$stamp"
  mkdir -p "$dir" || { bad "无法创建备份目录 $dir"; exit 1; }
  bold "== 备份到 $dir =="

  # 1) 移除 ldconfig 注册
  # 不用 cp -a：-a 含 -p，会尝试复制 mtime；部分容器/overlay 上 utimes 返回
  # EPERM，cp 整体判失败，后面的 rm 就不会执行（备份"看起来成功"其实没做成）。
  if [ -f "$CONF" ]; then
    if cp "$CONF" "$dir/MV_SDK.conf" && [ -s "$dir/MV_SDK.conf" ]; then
      rm -f "$CONF" && ok "已移除 $CONF"
    else
      bad "备份 $CONF 失败，已放弃移除（未改动现状）"
    fi
  else
    info "$CONF 不存在，跳过"
  fi

  # 2) 注释掉 bashrc 里的注入行（逐个用户，保留原文件备份）
  local f base hitany=0
  for f in "${BASHRCS[@]}"; do
    [ -f "$f" ] || continue
    # 只看生效的 export 行，避免把已注释的再处理一遍
    grep -q '^[[:space:]]*export[[:space:]]\+LD_LIBRARY_PATH=.*DahuaTech' "$f" || continue
    hitany=1
    base=$(echo "${f#/}" | tr '/' '_')          # home_feihu_.bashrc
    if ! { cp "$f" "$dir/bashrc-$base" && [ -s "$dir/bashrc-$base" ]; }; then
      bad "备份 $f 失败，跳过该文件（未改动它）"
      continue
    fi
    sed -i 's|^\(export LD_LIBRARY_PATH=/opt/DahuaTech/MVviewer/lib:.*\)$|# [已禁用·sp_vision 海康专用] \1|' "$f"
    if grep -q '^export LD_LIBRARY_PATH=/opt/DahuaTech' "$f"; then
      bad "自动注释失败，请手动处理 $f 里的 DahuaTech 行"
    else
      ok "已注释 $f 中的大华 LD_LIBRARY_PATH"
      printf '%s\tbashrc-%s\n' "$f" "$base" >> "$dir/paths.txt"
    fi
  done
  [ $hitany -eq 0 ] && info "bashrc 无大华注入，跳过"

  # 3) 移走 /usr/lib 里的大华同名库（/usr/lib 在默认搜索路径里）
  local it moved=0
  for it in "${USRLIB_ITEMS[@]}"; do
    if [ -e "$USRLIB/$it" ] || [ -L "$USRLIB/$it" ]; then
      mv "$USRLIB/$it" "$dir/usrlib-$it" && { ok "已移走 $USRLIB/$it"; moved=1; }
    fi
  done
  [ $moved -eq 0 ] && info "$USRLIB 无同名库，跳过"

  # 4) 重建缓存
  "${LDCONFIG[@]}" && ok "已重建 ld.so.cache"

  echo
  bold "== 复检 =="
  do_check
  echo
  info "还原方法: sudo bash $0 --restore"
  warn "大华 MVviewer 图形程序将无法启动（这正是不用大华的意思）"
}

# ---------------------------------------------------------------------------
# 还原
# ---------------------------------------------------------------------------
do_restore() {
  local dir
  dir="$(ls -1d "$STATE_ROOT"/*/ 2>/dev/null | sort | tail -1)"
  if [ -z "$dir" ]; then
    bad "$STATE_ROOT 下没有备份"; exit 1
  fi
  bold "== 从 $dir 还原 =="

  [ -f "$dir/MV_SDK.conf" ] && cp "$dir/MV_SDK.conf" "$CONF" && ok "已还原 $CONF"

  # bashrc：按 paths.txt 里的原始路径还原
  local orig name
  if [ -f "$dir/paths.txt" ]; then
    while IFS=$'\t' read -r orig name; do
      [ -n "$orig" ] && [ -f "$dir/$name" ] || continue
      if cp "$dir/$name" "$orig" 2>/dev/null; then
        ok "已还原 $orig"
      else
        bad "还原 $orig 失败"
      fi
    done < "$dir/paths.txt"
  fi

  local f
  for f in "$dir"/usrlib-*; do
    [ -e "$f" ] || continue
    name="${f##*/usrlib-}"
    mv "$f" "$USRLIB/$name" && ok "已还原 $USRLIB/$name"
  done

  "${LDCONFIG[@]}" && ok "已重建 ld.so.cache"
  warn "注意：还原后工程二进制若仍是海康专用构建，不受影响（它本来就不依赖 MVSDK）"
}

case "$MODE" in
  check)   do_check ;;
  remove)  do_remove ;;
  restore) do_restore ;;
esac
