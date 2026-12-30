// SPDX-License-Identifier: GPL-2.0
/* Switch for the built-in modem: off unless the kernel is started with j3_modem=1. The modem itself starts only through /dev/umts_boot0. */
#include <linux/genhd.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/moduleparam.h>
#include <linux/pm_wakeup.h>
#include "j3_modem.h"

#undef MODULE_PARAM_PREFIX
#define MODULE_PARAM_PREFIX "j3_modem."

bool j3_modem_enabled;
static struct wakeup_source *j3_modem_ws;
static bool j3_modem_running;
static bool j3_modem_awake = true;

static int __init j3_modem_setup(char *s)
{
	return kstrtobool(s, &j3_modem_enabled);
}
early_param("j3_modem", j3_modem_setup);

/* /sys/module/j3_modem/parameters/efs_guard: j3ril refuses to run on a kernel without the block guard for EFS/CPEFS */
static int j3_guard_get(char *b, const struct kernel_param *kp)
{
#ifdef J3_PART_GUARD
	return sprintf(b, "Y\n");
#else
	return sprintf(b, "N\n");
#endif
}

static int j3_guard_set(const char *v, const struct kernel_param *kp)
{
	return -EPERM;
}

static const struct kernel_param_ops j3_guard_ops = { .get = j3_guard_get, .set = j3_guard_set };
module_param_cb(efs_guard, &j3_guard_ops, NULL, 0444);

void j3_modem_stay_awake(bool on)
{
	j3_modem_running = on;
	if (!j3_modem_ws)
		return;
	if (on && j3_modem_awake)
		__pm_stay_awake(j3_modem_ws);
	else
		__pm_relax(j3_modem_ws);
}

/* /sys/module/j3_modem/parameters/stay_awake */
static int j3_awake_set(const char *v, const struct kernel_param *kp)
{
	int ret = param_set_bool(v, kp);

	if (!ret)
		j3_modem_stay_awake(j3_modem_running);
	return ret;
}

static const struct kernel_param_ops j3_awake_ops = { .get = param_get_bool, .set = j3_awake_set };
module_param_cb(stay_awake, &j3_awake_ops, &j3_modem_awake, 0644);

static int __init j3_modem_init(void)
{
	pr_info("j3-modem: %s\n", j3_modem_enabled ? "enabled (j3_modem=1)" : "off");
	if (j3_modem_enabled)
		j3_modem_ws = wakeup_source_register(NULL, "j3_modem");
	return 0;
}
subsys_initcall(j3_modem_init);
