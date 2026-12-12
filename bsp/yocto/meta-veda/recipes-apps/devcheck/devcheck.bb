SUMMARY = "VEDA BSP device integration checks"
LICENSE = "GPL-2.0-only"
LIC_FILES_CHKSUM = "file://${COMMON_LICENSE_DIR}/GPL-2.0-only;md5=801f80980d171dd6425610833a22dbe6"

# devcheck motor 항목은 상태 플래그(firmware/protocol/motor_proto.h)와 장치 인터페이스(drivers/stm32_motor) 헤더만 쓴다.
FILESEXTRAPATHS:prepend := "${THISDIR}/../../../../apps/devcheck:${THISDIR}/../../../../../firmware/protocol:${THISDIR}/../../../../drivers/stm32_motor:"

SRC_URI = "file://devcheck.c file://motor_proto.h file://stm32_motor_uapi.h"
S = "${WORKDIR}"

DEPENDS = "alsa-lib"

do_compile() {
	${CC} ${CFLAGS} ${LDFLAGS} -I${S} ${S}/devcheck.c -o devcheck -lasound -lm
}

do_install() {
	install -d ${D}${bindir}
	install -m 0755 ${B}/devcheck ${D}${bindir}/devcheck
}
