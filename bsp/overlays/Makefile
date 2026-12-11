include ../common.mk

# dtbo 이름은 config.txt의 dtoverlay=<이름> 과 같아야 한다.
OVERLAYS := mpu6050-iio.dtbo imx219-study.dtbo inmp441-study.dtbo srf04.dtbo stm32-motor.dtbo

.PHONY: overlays deploy clean

overlays: $(OVERLAYS)

%.dtbo: %-overlay.dts
	"$(DTC)" -@ -I dts -O dtb -o $@ $<

deploy: overlays
	scp $(OVERLAYS) $(PI_HOST):$(PI_OVERLAY_DIR)/

clean:
	$(RM) $(OVERLAYS)
