SUMMARY = "STM32 motor link serdev driver (/dev/stm32_motor)"
LICENSE = "GPL-2.0-only"
LIC_FILES_CHKSUM = "file://${COMMON_LICENSE_DIR}/GPL-2.0-only;md5=801f80980d171dd6425610833a22dbe6"

# 프레임 모듈은 STM32 펌웨어와 같은 firmware/protocol 파일을 쓴다.
FILESEXTRAPATHS:prepend := "${THISDIR}/files:${THISDIR}/../../../../drivers/stm32_motor:${THISDIR}/../../../../../firmware/protocol:"

SRC_URI = " \
    file://stm32_motor.c \
    file://stm32_motor_uapi.h \
    file://motor_proto.c \
    file://motor_proto.h \
    file://Makefile \
    "
S = "${WORKDIR}"

inherit module
