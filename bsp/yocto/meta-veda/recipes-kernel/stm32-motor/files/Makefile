# stm32_motor.c가 #include하는 motor_proto.c·헤더는 SRC_URI로 같은 폴더(${S})에 놓인다.
obj-m := stm32_motor.o

.PHONY: modules modules_install clean

modules:
	$(MAKE) -C $(KERNEL_SRC) M=$(CURDIR) modules

modules_install:
	$(MAKE) -C $(KERNEL_SRC) M=$(CURDIR) modules_install

clean:
	rm -f *.o *.ko *.mod *.mod.c .*.cmd Module.symvers modules.order
