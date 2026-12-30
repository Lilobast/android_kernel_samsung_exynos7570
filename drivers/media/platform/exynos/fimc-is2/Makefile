# SPDX-License-Identifier: GPL-2.0
# fimc-is2 v3.20 camera driver of the Samsung 3.18 kernel for the Galaxy J3 2017, ported to 4.19.
# Only the files of this SoC and of the two sensors (rear S5K3L2, front S5K5E3) are here.

obj-$(CONFIG_VIDEO_J3_FIMC_IS2) += fimc-is.o

fimc-is-y := j3-cam-main.o j3-is-iommu.o j3-csis-phy.o j3-cam-test.o fimc-is-mem.o
fimc-is-y += fimc-is-core.o fimc-is-spi.o fimc-is-i2c.o fimc-is-debug.o fimc-is-pipe.o fimc-is-framemgr.o \
	fimc-is-groupmgr.o fimc-is-resourcemgr.o fimc-is-devicemgr.o fimc-is-video.o fimc-is-video-sensor.o \
	fimc-is-video-3aa.o fimc-is-video-3aac.o fimc-is-video-3aap.o fimc-is-video-isp.o fimc-is-video-ispc.o \
	fimc-is-video-ispp.o fimc-is-video-dis.o fimc-is-video-scc.o fimc-is-video-scp.o fimc-is-video-mcs.o \
	fimc-is-video-mcsp.o fimc-is-video-vra.o fimc-is-video-ssvc0.o fimc-is-video-ssvc1.o fimc-is-video-ssvc2.o \
	fimc-is-video-ssvc3.o fimc-is-subdev-ctrl.o fimc-is-device-flite.o fimc-is-device-ischain.o fimc-is-time.o \
	fimc-is-dvfs.o fimc-is-dt.o fimc-is-clk-gate.o fimc-is-device-preprocessor.o fimc-is-video-preprocessor.o \
	fimc-is-binary.o fimc-is-interface-wrap.o fimc-is-device-sensor.o fimc-is-device-csi_v2.o
fimc-is-y += $(addprefix interface/, fimc-is-interface-ischain.o fimc-is-interface-library.o \
	fimc-is-interface-vra.o fimc-is-interface-ddk.o)
fimc-is-y += $(addprefix hardware/, fimc-is-hw-control.o fimc-is-hw-3aa.o fimc-is-hw-isp.o fimc-is-hw-tpu.o \
	fimc-is-hw-vra.o fimc-is-hw-dm.o fimc-is-hw-mcscaler-v2.o)
fimc-is-y += $(addprefix hardware/api/, fimc-is-hw-api-common.o fimc-is-hw-api-vra.o \
	fimc-is-hw-api-mcscaler-v122_123.o)
fimc-is-y += $(addprefix ischain/, setup-fimc-is.o setup-fimc-is-sensor.o setup-fimc-is-module.o \
	setup-fimc-is-preprocessor.o)
fimc-is-y += $(addprefix ischain/fimc-is-v3_20_0/, fimc-is-hw-pwr.o fimc-is-hw-chain.o fimc-is-hw-dvfs.o \
	fimc-is-subdev-3aa.o fimc-is-subdev-3ac.o fimc-is-subdev-3ap.o fimc-is-subdev-isp.o fimc-is-subdev-ixc.o \
	fimc-is-subdev-ixp.o fimc-is-subdev-mcs.o fimc-is-subdev-mcsp.o fimc-is-subdev-vra.o)
fimc-is-y += $(addprefix sensor/, fimc-is-helper-i2c.o flite/fimc-is-hw-bsc-v1_20_0.o csi2/fimc-is-hw-csi-v4_0.o)
fimc-is-y += $(addprefix sensor/module_framework/, fimc-is-interface-sensor.o fimc-is-interface-actuator.o \
	fimc-is-control-sensor.o fimc-is-control-actuator.o fimc-is-device-sensor-peri.o \
	actuator/fimc-is-helper-actuator-i2c.o actuator/fimc-is-actuator-dw9807.o \
	cis/fimc-is-cis.o cis/fimc-is-cis-3l2.o cis/fimc-is-cis-5e3.o \
	flash/fimc-is-helper-flash-i2c.o flash/fimc-is-flash-i2c.o \
	modules/fimc-is-device-module-base.o modules/fimc-is-device-module-3l2.o modules/fimc-is-device-module-5e3.o)
fimc-is-y += $(addprefix vendor/mcd/, fimc-is-vender.o fimc-is-sec-define.o crc32.o fimc-is-sysfs.o \
	fimc-is-device-from.o fimc-is-device-eeprom.o)

d := $(srctree)/drivers/media/platform/exynos/fimc-is2
ccflags-y += -include $(d)/j3-cam-config.h
ccflags-y += $(addprefix -I$(d)/, . include interface hardware hardware/api vendor vendor/mcd sensor \
	sensor/module_framework ischain/fimc-is-v3_20_0)
# stock code: unused leftovers of other SoCs and sensors
ccflags-y += -Wno-shift-count-negative -Wno-shift-count-overflow -Wno-unused-variable -Wno-unused-function -Wno-unused-but-set-variable -Wno-declaration-after-statement -Wno-missing-braces -Wno-implicit-enum-enum-cast
# the kinds that would break a 64-bit port must stop the build
ccflags-y += -Werror=incompatible-pointer-types -Werror=int-conversion -Werror=implicit-function-declaration \
	-Werror=return-type -Werror=int-to-pointer-cast -Werror=pointer-to-int-cast -Werror=format
