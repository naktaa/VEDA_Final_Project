FILESEXTRAPATHS:prepend := "${THISDIR}/files:${THISDIR}/../../../../overlays:"

SRC_URI += " \
    file://veda.cfg \
    file://mpu6050-iio-overlay.dts \
    file://inmp441-study-overlay.dts \
    file://srf04-overlay.dts \
    file://imx219-study-overlay.dts \
    file://stm32-motor-overlay.dts \
    "

# checkout과 work-shared 이동이 끝난 소스에 배치한다.
do_patch:append() {
	install -m 0644 ${WORKDIR}/mpu6050-iio-overlay.dts ${S}/arch/arm/boot/dts/overlays/
	install -m 0644 ${WORKDIR}/inmp441-study-overlay.dts ${S}/arch/arm/boot/dts/overlays/
	install -m 0644 ${WORKDIR}/srf04-overlay.dts ${S}/arch/arm/boot/dts/overlays/
	install -m 0644 ${WORKDIR}/imx219-study-overlay.dts ${S}/arch/arm/boot/dts/overlays/
	install -m 0644 ${WORKDIR}/stm32-motor-overlay.dts ${S}/arch/arm/boot/dts/overlays/
}
