# 호스트 단위 테스트: make -C firmware/protocol/test
CC ?= gcc
CFLAGS ?= -std=c99 -Wall -Wextra -Werror -O2
OUT ?= ./build

all: $(OUT)/test_motor_proto
	$(OUT)/test_motor_proto

$(OUT)/test_motor_proto: test_motor_proto.c ../motor_proto.c ../motor_proto.h
	mkdir -p $(OUT)
	$(CC) $(CFLAGS) -I.. -o $@ test_motor_proto.c ../motor_proto.c

clean:
	rm -rf $(OUT)

.PHONY: all clean
