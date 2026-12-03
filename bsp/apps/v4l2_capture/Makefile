include ../../common.mk

APP_CFLAGS ?= -Wall -Wextra -O2

.PHONY: app deploy clean

app: v4l2_capture

v4l2_capture: v4l2_capture.c
	$(APP_CC) $(APP_CFLAGS) $< -o $@

deploy: app
	scp v4l2_capture raw_tool.py $(PI_HOST):$(PI_APP_DIR)/

clean:
	$(RM) v4l2_capture
