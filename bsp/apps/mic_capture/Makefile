include ../../common.mk

APP_CFLAGS ?= -Wall -Wextra -O2

.PHONY: app deploy clean

app: mic_capture

mic_capture: mic_capture.c
	$(APP_CC) $(APP_CFLAGS) $< -o $@ -lasound -lm

deploy: app
	scp mic_capture mic_plot.py $(PI_HOST):$(PI_APP_DIR)/

clean:
	$(RM) mic_capture
