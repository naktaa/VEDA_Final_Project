SUMMARY = "VEDA BSP device integration checks"
LICENSE = "GPL-2.0-only"
LIC_FILES_CHKSUM = "file://${COMMON_LICENSE_DIR}/GPL-2.0-only;md5=801f80980d171dd6425610833a22dbe6"

# devcheck uart 항목은 STM32와 같은 프레임 모듈(firmware/protocol)을 쓴다.
FILESEXTRAPATHS:prepend := "${THISDIR}/../../../../apps/devcheck:${THISDIR}/../../../../../firmware/protocol:"

SRC_URI = "file://devcheck.c file://motor_proto.c file://motor_proto.h"
S = "${WORKDIR}"

DEPENDS = "alsa-lib"

do_compile() {
	${CC} ${CFLAGS} ${LDFLAGS} -I${S} ${S}/devcheck.c ${S}/motor_proto.c -o devcheck -lasound -lm
}

do_install() {
	install -d ${D}${bindir}
	install -m 0755 ${B}/devcheck ${D}${bindir}/devcheck
}
