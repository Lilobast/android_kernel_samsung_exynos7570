ccflags-y := -I$(srctree)/drivers/misc/j3_gnss -I$(srctree)/drivers/misc/j3_modem/j3inc -include $(srctree)/drivers/misc/j3_modem/j3_modem_config.h \
	-Wno-error -Wno-format -Wno-unused-function -Wno-unused-variable
obj-$(CONFIG_J3_GNSS) += j3_gnss.o
j3_gnss-y := gnss_main.o gnss_io_device.o gnss_keplerctl_device.o gnss_link_device_shmem.o gnss_link_device_memory.o pmu-gnss.o gnss_utils.o
