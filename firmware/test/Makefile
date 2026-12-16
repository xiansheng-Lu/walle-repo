# 主机侧测试 / 仿真构建（不依赖 ESP-IDF）
#   make -C test          构建并运行单元测试
#   make -C test sim      构建 stdio 仿真 MCU（与 fake_mcu 同协议）
#   make -C test clean
CC      ?= cc
CFLAGS  ?= -std=c11 -O1 -g -Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers
CORE     = ../core/proto.c ../core/motion.c ../core/safety.c \
           ../core/robot.c ../core/commands.c ../core/joint_table.c
LDLIBS   = -lm

all: run

host_test.out: host_test.c $(CORE)
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

host_sim.out: host_sim.c $(CORE)
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

run: host_test.out
	./host_test.out

sim: host_sim.out

clean:
	rm -f host_test.out host_sim.out

.PHONY: all run sim clean
