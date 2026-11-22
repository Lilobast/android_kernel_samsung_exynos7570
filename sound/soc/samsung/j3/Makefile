# Galaxy J3 2017 audio (3.18 port). Options of the stock j3y17lte defconfig that 4.19 no longer has as
# Kconfig symbols are defined here (PM_RUNTIME was folded into PM in 3.19).
ccflags-y += -include $(srctree)/sound/soc/samsung/j3/j3_compat.h -I$(srctree)/sound/soc/samsung/j3
ccflags-y += -DCONFIG_PM_RUNTIME -DCONFIG_SND_SAMSUNG_AUDSS -DCONFIG_SND_SOC_EXYNOS_AUDMIXER 	-DCONFIG_SND_SOC_I2S_TXSLOT_NUMBER=2 -DCONFIG_SND_SOC_I2S_RXSLOT_NUMBER=2
ccflags-y += -ferror-limit=0 -Wno-error -Wno-unused-variable -Wno-unused-function -Wno-implicit-enum-enum-cast -Wno-enum-conversion
obj-y += dma.o i2s.o idma.o lpass-exynos7570.o eax-dai.o eax-dma.o
obj-y += cod9002x.o exynos-audmixer.o dummy_codec.o universal7570-cod9002.o
