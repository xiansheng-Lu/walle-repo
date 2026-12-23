#!/usr/bin/env bash
# Lite 烧录脚本
#   ./flash.sh                 自动找串口
#   ./flash.sh -p /dev/ttyACM0 指定串口
#   ./flash.sh -e              先整片擦除（换分区表/换固件分支时必做）
#   ./flash.sh -m              烧完直接进 monitor
# 环境变量：LITE_PROJ（工程根）、LITE_BUILD_DIR（构建目录，默认 ~/lite-build）、IDF_PATH
set -euo pipefail

PROJ="${LITE_PROJ:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
BUILD="${LITE_BUILD_DIR:-$HOME/lite-build}"
PORT=""
ERASE=0
MON=0
BAUD="${LITE_BAUD:-460800}"

usage() { sed -n '2,9p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0; }

while getopts "p:emh" opt; do
  case "$opt" in
    p) PORT="$OPTARG" ;;
    e) ERASE=1 ;;
    m) MON=1 ;;
    h) usage ;;
    *) usage ;;
  esac
done

say() { printf '\033[1;36m[flash]\033[0m %s\n' "$*"; }
die() { printf '\033[1;31m[flash] %s\033[0m\n' "$*" >&2; exit 1; }

# 1) 工程检查
[ -f "$PROJ/CMakeLists.txt" ] || die "找不到工程：$PROJ（设 LITE_PROJ=/path/to/firmware-lite）"
cd "$PROJ"

# 2) IDF 环境
if ! command -v idf.py >/dev/null 2>&1; then
  [ -n "${IDF_PATH:-}" ] && [ -f "$IDF_PATH/export.sh" ] \
    || die "没有 idf.py。先执行：. ${IDF_PATH:-<IDF>}/export.sh"
  # shellcheck disable=SC1091
  . "$IDF_PATH/export.sh" >/dev/null
fi
command -v idf.py >/dev/null 2>&1 || die "IDF 环境加载失败"

# 3) 串口
if [ -z "$PORT" ]; then
  for p in /dev/ttyACM0 /dev/ttyACM1 /dev/ttyUSB0 /dev/ttyUSB1; do
    [ -e "$p" ] && { PORT="$p"; break; }
  done
fi
[ -n "$PORT" ] || die "没找到串口。插上板子或用 -p 指定（ls /dev/ttyACM* /dev/ttyUSB*）"
[ -r "$PORT" ] || die "$PORT 不可读，检查权限：sudo usermod -aG dialout \$USER"

say "工程 $PROJ"
say "构建 $BUILD"
say "串口 $PORT @ ${BAUD}"

# 4) 擦除
if [ "$ERASE" = "1" ]; then
  say "erase-flash（分区表已改时必须）"
  idf.py -B "$BUILD" -p "$PORT" erase-flash
fi

# 5) 构建 + 烧录
idf.py -B "$BUILD" -p "$PORT" -b "$BAUD" flash

# 6) 结果摘要
say "镜像："
ls -l "$BUILD/firmware-lite.bin" "$BUILD/bootloader/bootloader.bin" \
      "$BUILD/partition_table/partition-table.bin" 2>/dev/null | awk '{printf "  %10s  %s\n", $5, $9}'

if [ "$MON" = "1" ]; then
  exec "$PROJ/scripts/monitor.sh" -p "$PORT"
fi
say "完成。看日志：./scripts/monitor.sh -p $PORT"
