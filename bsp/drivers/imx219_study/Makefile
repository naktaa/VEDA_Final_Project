ifneq ($(KERNELRELEASE),)
obj-m := imx219_study.o
else
include ../../common.mk

.PHONY: modules deploy clean

modules:
	$(KBUILD) modules

deploy: modules
	scp imx219_study.ko $(PI_HOST):$(PI_MODULE_DIR)/

clean:
	$(KBUILD) clean
endif
