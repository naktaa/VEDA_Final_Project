ifneq ($(KERNELRELEASE),)
obj-m := stm32_motor.o
# stm32_motor.c가 firmware/protocol/motor_proto.c를 #include한다.
ccflags-y := -I$(src)/../../../firmware/protocol
else
include ../../common.mk

.PHONY: modules deploy clean

modules:
	$(KBUILD) modules

deploy: modules
	scp stm32_motor.ko $(PI_HOST):$(PI_MODULE_DIR)/

clean:
	$(KBUILD) clean
endif
