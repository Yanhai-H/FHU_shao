#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HERE/../common/env.sh"

if [[ "${1:-}" == --calibrate ]]; then
    shift
    exec bash "$PROJECT_ROOT/configs/calibration_chessboard.sh" "$@"
fi

if ! "$PY" -B -c 'import cv2, numpy, scipy' 2>/dev/null; then
    die "请先安装依赖：sudo apt install python3-opencv python3-numpy python3-scipy"
fi
exec "$PY" -B "$HERE/viewer.py" "$@"
