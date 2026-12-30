/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __J3_MODEM_H__
#define __J3_MODEM_H__
#include <linux/platform_device.h>

/* true only with "j3_modem=1" on the kernel command line */
extern bool j3_modem_enabled;
void j3_modem_stay_awake(bool on);

/* module_platform_driver() that registers nothing when the modem is off: no probe, no interrupt, no register access */
#define j3_modem_platform_driver(drv)				\
static int __init drv##_j3_init(void)				\
{								\
	return j3_modem_enabled ? platform_driver_register(&(drv)) : 0; \
}								\
device_initcall(drv##_j3_init)

#endif
