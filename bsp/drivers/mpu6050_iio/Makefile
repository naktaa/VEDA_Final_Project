ifneq ($(KERNELRELEASE),)
obj-m := mpu6050_iio.o
else
include ../../common.mk

.PHONY: modules deploy clean

modules:
	$(KBUILD) modules

deploy: modules
	scp mpu6050_iio.ko $(PI_HOST):$(PI_MODULE_DIR)/

clean:
	$(KBUILD) clean
endif
