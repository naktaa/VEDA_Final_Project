ifneq ($(KERNELRELEASE),)
obj-m := inmp441_codec.o
else
include ../../common.mk

.PHONY: modules deploy clean

modules:
	$(KBUILD) modules

deploy: modules
	scp inmp441_codec.ko $(PI_HOST):$(PI_MODULE_DIR)/

clean:
	$(KBUILD) clean
endif
