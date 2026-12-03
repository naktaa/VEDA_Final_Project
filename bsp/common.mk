# bsp/ 아래 Makefile이 함께 쓰는 경로·툴체인 값이다. 명령줄에서 덮어쓴다 (예: make KDIR=~/linux).
BSP_ROOT := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
KDIR ?= $(abspath $(BSP_ROOT)/../out/kernel-rpi4)
ARCH ?= arm64
CROSS_COMPILE ?= aarch64-linux-gnu-
APP_CC ?= $(CROSS_COMPILE)gcc
DTC ?= $(KDIR)/scripts/dtc/dtc
PI_HOST ?= pi
PI_MODULE_DIR ?= bsp/modules
PI_OVERLAY_DIR ?= bsp/overlays
PI_APP_DIR ?= bsp/apps

KBUILD = $(MAKE) -C "$(KDIR)" M="$(CURDIR)" \
	ARCH="$(ARCH)" CROSS_COMPILE="$(CROSS_COMPILE)" LOCALVERSION=
