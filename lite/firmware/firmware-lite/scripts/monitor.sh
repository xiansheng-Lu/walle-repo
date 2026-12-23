#!/usr/bin/env bash
# Lite 串口监视
#   ./monitor.sh                    自动找串口
#   ./monitor.sh -p /dev/ttyACM0    指定串口
#   ./monitor.sh -b 115200          指定波特率（默认 115200）
# 退出：Ctrl+]
set -euo pipefail

PORT=""
BAUD="${LITE_BAUD_MON:-115200}"

while getopts "p:b:h" opt; do
  case "$opt" in
    p) PORT="$OPTARG" ;;
    b) BAUD="$OPTARG" ;;
    h) sed -n '2,6p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) exit 1 ;;
  esac
done

die() { printf '\033[1;31m[monitor] %s\033[0m\n' "$*" >&2; exit 1; }

if [ -z "$PORT" ]; then
  for p in /dev/ttyACM0 /dev/ttyACM1 /dev/ttyUSB0 /dev/ttyUSB1; do
    [ -e "$p" ] && { PORT="$p"; break; }
  done
fi
[ -n "$PORT" ] || die "没找到串口（ls /dev/ttyACM* /dev/ttyUSB*）"
[ -r "$PORT" ] || die "$PORT 不可读，检查 dialout 组权限：sudo usermod -aG dialout \$USER"

BUILD="${LITE_BUILD_DIR:-$HOME/lite-build}"
echo "[monitor] $PORT @ $BAUD （Ctrl+] 退出）"

if command -v idf.py >/dev/null 2>&1; then
  exec idf.py -B "$BUILD" -p "$PORT" monitor -b "$BAUD"
fi

if python3 -c "import serial" 2>/dev/null; then
  exec python3 -m serial.tools.miniterm --raw "$PORT" "$BAUD"
fi

die "既没有 idf.py 也没有 pyserial。装一个：pip install pyserial"
