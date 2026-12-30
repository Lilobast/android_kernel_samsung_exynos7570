ccflags-y := -I$(srctree)/drivers/misc/j3_modem -include $(srctree)/drivers/misc/j3_modem/j3_modem_config.h \
	-DCONFIG_OPTION_REGION=\"EUR\" -Wno-error -Wno-format -Wno-unused-function -Wno-unused-variable
obj-$(CONFIG_J3_MODEM) += j3_modem_gate.o mcu_ipc.o shm_ipc.o j3_pmu_cp.o modem_main.o modem_variation.o modem_io_device.o modem_utils.o link_device_shmem.o \
	link_device_memory_snapshot.o link_device_memory_flow_control.o link_device_memory_debug.o link_device_memory_sbd.o \
	modem_notifier.o modem_ctrl_ss310ap.o
