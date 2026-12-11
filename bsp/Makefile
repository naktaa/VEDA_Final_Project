# 수동 경로(직접 빌드한 커널) 전체 빌드. 개별 빌드는 각 폴더에서 make 한다.
MODULE_DIRS := drivers/mpu6050_iio drivers/imx219_study drivers/inmp441_codec drivers/pca9685_simple drivers/stm32_motor
APP_DIRS := apps/devcheck apps/mpu6050_iio apps/v4l2_capture apps/mic_capture

.PHONY: all modules overlays apps clean

all: modules overlays apps

modules:
	set -e; for d in $(MODULE_DIRS); do $(MAKE) -C $$d modules; done

overlays:
	$(MAKE) -C overlays overlays

apps:
	set -e; for d in $(APP_DIRS); do $(MAKE) -C $$d app; done

clean:
	for d in $(MODULE_DIRS) $(APP_DIRS) overlays; do $(MAKE) -C $$d clean; done
