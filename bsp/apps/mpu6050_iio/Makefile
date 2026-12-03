include ../../common.mk

APP_CFLAGS ?= -Wall -Wextra -O0 -g

.PHONY: app deploy clean

app: mpu6050_iio_app

mpu6050_iio_app: mpu6050_iio_app.c
	$(APP_CC) $(APP_CFLAGS) $< -o $@

deploy: app
	scp mpu6050_iio_app imu_plot.py $(PI_HOST):$(PI_APP_DIR)/

clean:
	$(RM) mpu6050_iio_app
