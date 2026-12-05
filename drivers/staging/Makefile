# SPDX-License-Identifier: GPL-2.0
# Makefile for staging directory

obj-y				+= media/
obj-y				+= typec/
obj-$(CONFIG_IIO)		+= iio/
obj-$(CONFIG_ANDROID)		+= android/
ifneq ($(subst ",,$(CONFIG_MTK_SENSOR_ARCHITECTURE)),2.0)
obj-$(CONFIG_NANOHUB)		+= nanohub/
endif
