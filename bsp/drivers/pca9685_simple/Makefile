ifneq ($(KERNELRELEASE),)
obj-m := pca9685_simple.o
else
include ../../common.mk

.PHONY: modules deploy clean

modules:
	$(KBUILD) modules

deploy: modules
	scp pca9685_simple.ko $(PI_HOST):$(PI_MODULE_DIR)/

clean:
	$(KBUILD) clean
endif
