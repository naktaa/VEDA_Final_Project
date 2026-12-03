SUMMARY = "INMP441 ASoC study codec"
LICENSE = "GPL-2.0-only"
LIC_FILES_CHKSUM = "file://${COMMON_LICENSE_DIR}/GPL-2.0-only;md5=801f80980d171dd6425610833a22dbe6"

FILESEXTRAPATHS:prepend := "${THISDIR}/files:${THISDIR}/../../../../drivers/inmp441_codec:"

SRC_URI = " \
    file://inmp441_codec.c \
    file://Makefile \
    "
S = "${WORKDIR}"

inherit module
