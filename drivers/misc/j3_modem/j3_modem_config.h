/* Options of the stock j3y17lte defconfig for the imported SIPC modem interface, plus 3.18 -> 4.19 glue. */
#ifndef J3_MODEM_CONFIG_H
#define J3_MODEM_CONFIG_H
#undef CONFIG_LINK_DEVICE_MEMORY
#undef CONFIG_SEC_MODEM_IF
#define CONFIG_MCU_IPC 1
#define CONFIG_SHM_IPC 1
#define CONFIG_SEC_SIPC_MODEM_IF 1
#define CONFIG_SEC_MODEM_SS310AP 1
#define CONFIG_UMTS_MODEM_SS310AP 1
#define CONFIG_LINK_DEVICE_SHMEM 1
#define CONFIG_CP_SECURE_BOOT 1
#ifndef CONFIG_SOC_EXYNOS7570
#define CONFIG_SOC_EXYNOS7570 1
#endif

#undef CONFIG_EXYNOS_BUSMONITOR
#undef CONFIG_USB_ANDROID_SAMSUNG_COMPOSITE
#undef CONFIG_MUIC_NOTIFIER
#undef CONFIG_ARGOS
#undef CONFIG_LINK_DEVICE_NAPI
#ifndef __ASSEMBLY__
#include <linux/compiler.h>
#include <linux/sched.h>
#include <linux/sched/signal.h>
#include <linux/sched/clock.h>
#include <linux/timekeeping.h>
#include <linux/uaccess.h>
#include <uapi/linux/sched/types.h>
#ifndef ACCESS_ONCE
#define ACCESS_ONCE(x) (*(volatile typeof(x) *)&(x))
#endif
#endif
#endif
