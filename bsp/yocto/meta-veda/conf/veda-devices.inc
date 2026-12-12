RPI_KERNEL_DEVICETREE_OVERLAYS:append = " \
    overlays/mpu6050-iio.dtbo \
    overlays/inmp441-study.dtbo \
    overlays/srf04.dtbo \
    overlays/i2c-pwm-pca9685a.dtbo \
    overlays/imx219-study.dtbo \
    overlays/stm32-motor.dtbo \
    "

ENABLE_I2C = "1"
KERNEL_MODULE_AUTOLOAD += "i2c-dev"

# mpu6050-iio가 0x68을 잡으므로 tank는 [imu] backend=iio(100Hz)여야 한다. 기본값 i2cdev(500Hz)는 EBUSY(bsp/docs/yocto.md 4장).
RPI_EXTRA_CONFIG:append = "\ndtoverlay=mpu6050-iio\ndtoverlay=i2c-pwm-pca9685a,addr=0x40\ndtoverlay=inmp441-study\ndtoverlay=srf04\ndtoverlay=disable-bt\ndtoverlay=imx219-study\ndtoverlay=stm32-motor"

# firmware가 만든 DT를 U-Boot를 거쳐 커널에 전달한다.
RPI_USE_U_BOOT = "1"

# GPIO14/15 UART(PL011, disable-bt)는 STM32 모터 링크가 쓴다(firmware/stm32).
# stm32-motor overlay가 uart0 아래 serdev 자식을 붙여 커널 드라이버(/dev/stm32_motor)가 포트를 잡는다. disable-bt 뒤에 둔다.
# U-Boot 때문에 ENABLE_UART=1(enable_uart=1)은 두고, 커널 콘솔(console=serial0)과 getty만 뺀다.
CMDLINE_SERIAL = ""
SERIAL_CONSOLES = ""
