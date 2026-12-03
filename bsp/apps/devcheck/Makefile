include ../../common.mk

APP_CFLAGS ?= -Wall -Wextra -O2
PROTO_DIR := ../../../firmware/protocol

.PHONY: app deploy clean

app: devcheck

devcheck: devcheck.c $(PROTO_DIR)/motor_proto.c $(PROTO_DIR)/motor_proto.h
	$(APP_CC) $(APP_CFLAGS) -I$(PROTO_DIR) devcheck.c $(PROTO_DIR)/motor_proto.c -o $@ -lasound -lm

deploy: app
	scp devcheck $(PI_HOST):$(PI_APP_DIR)/

clean:
	$(RM) devcheck
