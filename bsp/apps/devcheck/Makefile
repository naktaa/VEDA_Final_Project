include ../../common.mk

APP_CFLAGS ?= -Wall -Wextra -O2
# motor 항목: 상태 플래그 비트(motor_proto.h)와 장치 인터페이스(stm32_motor_uapi.h) 헤더만 쓴다.
PROTO_DIR := ../../../firmware/protocol
MOTOR_DIR := ../../drivers/stm32_motor

.PHONY: app deploy clean

app: devcheck

devcheck: devcheck.c $(PROTO_DIR)/motor_proto.h $(MOTOR_DIR)/stm32_motor_uapi.h
	$(APP_CC) $(APP_CFLAGS) -I$(PROTO_DIR) -I$(MOTOR_DIR) devcheck.c -o $@ -lasound -lm

deploy: app
	scp devcheck $(PI_HOST):$(PI_APP_DIR)/

clean:
	$(RM) devcheck
