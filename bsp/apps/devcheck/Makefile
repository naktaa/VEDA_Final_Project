include ../../common.mk

APP_CFLAGS ?= -Wall -Wextra -O2

.PHONY: app deploy clean

app: devcheck

devcheck: devcheck.c
	$(APP_CC) $(APP_CFLAGS) $< -o $@ -lasound -lm

deploy: app
	scp devcheck $(PI_HOST):$(PI_APP_DIR)/

clean:
	$(RM) devcheck
