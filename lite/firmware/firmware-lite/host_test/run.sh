#!/bin/sh
# 宿主机测试：默认用 cc；无 cc 时可用 "CC='zig cc' ./run.sh"
set -e
cd "$(dirname "$0")"
CC=${CC:-cc}
mkdir -p build

SRC="$(ls ../components/lite_core/src/*.c)"
# shellcheck disable=SC2086
$CC -std=c99 -O1 -Wall -Wextra -Wno-unused-parameter \
    -I../components/lite_core/include \
    $SRC test_main.c fake_cloud.c \
    -o build/hosttest

./build/hosttest
