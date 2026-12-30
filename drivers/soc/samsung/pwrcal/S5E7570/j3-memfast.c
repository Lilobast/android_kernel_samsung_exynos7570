// SPDX-License-Identifier: GPL-2.0
/* J3 2017: memory at 830 MHz instead of 666, off at start. No voltage change. See oneui9/src/kernel-memfast.py */
#include <linux/module.h>
#include <linux/suspend.h>
#include <linux/thermal.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>
#include <soc/samsung/cal-if.h>
#include "../pwrcal.h"
#include "../pwrcal-env.h"
#include "../pwrcal-clk.h"
#include "../pwrcal-dfs.h"
#include "../pwrcal-vclk.h"
#include "S5E7570-vclk.h"

#define J3_STOCK_KHZ	666000
#define J3_FAST_KHZ	830000
#define J3_MIN_UV	893000
#define J3_HOT_MC	76000	/* the heat limiter starts here too */

extern struct vclk *cal_get_vclk(unsigned int id);
static DEFINE_MUTEX(j3_lock);
static bool on, j3_hot;
static uint n_hot;
module_param(n_hot, uint, 0444);
static void j3_fn(struct work_struct *w);
static DECLARE_DEFERRABLE_WORK(j3_work, j3_fn);

static unsigned long j3_hw_khz(bool store)	/* from the registers, not the stored value */
{
	struct pwrcal_vclk_dfs *dfs = container_of(cal_get_vclk(dvfs_mif), struct pwrcal_vclk_dfs, vclk);
	unsigned long f, r;

	spin_lock_irqsave(dfs->lock, f);
	r = dfs->table->private_getrate(dfs->table);
	if (store && r)
		dfs->vclk.vfreq = r;
	spin_unlock_irqrestore(dfs->lock, f);
	return r;
}

static int j3_set(unsigned long khz)	/* j3_lock held */
{
	unsigned long hw = j3_hw_khz(true);

	if (!hw)
		return -EIO;
	if (hw != khz && (cal_dfs_set_rate(dvfs_mif, khz) < 0 || j3_hw_khz(false) != khz)) {
		pr_err("j3-memfast: %lu -> %lu failed, now %lu\n", hw, khz, j3_hw_khz(false));
		return -EIO;
	}
	return 0;
}

static int j3_temp(void)
{
	struct thermal_zone_device *z = thermal_zone_get_zone_by_name("soc");
	int t;

	return IS_ERR(z) || thermal_zone_get_temp(z, &t) ? 999000 : t;
}

static int j3_volt_ok(void)
{
	static struct dvfs_rate_volt rv[32];
	struct regulator *r = regulator_get(NULL, "BUCK1");
	int uv, need = 0, i, n;

	if (IS_ERR_OR_NULL(r))
		return -ENODEV;
	uv = regulator_get_voltage(r);
	regulator_put(r);
	n = cal_dfs_get_rate_asv_table(dvfs_mif, rv);
	for (i = 0; i < n && i < 32; i++)
		if (rv[i].rate == J3_FAST_KHZ)
			need = rv[i].volt;
	if (!need || uv < J3_MIN_UV || uv < need) {
		pr_err("j3-memfast: refused, BUCK1 %d uV, needs %d\n", uv, need);
		return -EPERM;
	}
	return 0;
}

static void j3_fn(struct work_struct *w)
{
	int t = j3_temp();

	mutex_lock(&j3_lock);
	if (on) {
		if (!j3_hot && t >= J3_HOT_MC) {
			j3_hot = true;
			n_hot++;
			j3_set(J3_STOCK_KHZ);
		} else if (j3_hot && t < J3_HOT_MC - 8000) {
			j3_hot = false;
			j3_set(J3_FAST_KHZ);
		}
		schedule_delayed_work(&j3_work, HZ);
	}
	mutex_unlock(&j3_lock);
}

static int j3_on_set(const char *s, const struct kernel_param *kp)
{
	bool v;
	int ret = kstrtobool(s, &v);

	if (ret)
		return ret;
	mutex_lock(&j3_lock);
	if (v && !on) {
		ret = j3_volt_ok();
		if (!ret)
			ret = j3_set(J3_FAST_KHZ);
		if (!ret) {
			on = true;
			j3_hot = false;
			schedule_delayed_work(&j3_work, HZ);
		}
	} else if (!v && on) {
		on = false;
		ret = j3_set(J3_STOCK_KHZ);
	}
	pr_info("j3-memfast: %d, memory %lu kHz (%d)\n", on, j3_hw_khz(false), ret);
	mutex_unlock(&j3_lock);
	return ret;
}
static const struct kernel_param_ops j3_on_ops = { .set = j3_on_set, .get = param_get_bool };
module_param_cb(on, &j3_on_ops, &on, 0644);
static int j3_khz_get(char *b, const struct kernel_param *kp)
{
	return scnprintf(b, PAGE_SIZE, "%lu\n", j3_hw_khz(false));
}
static const struct kernel_param_ops j3_khz_ops = { .get = j3_khz_get };
module_param_cb(khz, &j3_khz_ops, NULL, 0444);

static int j3_pm(struct notifier_block *n, unsigned long e, void *p)
{
	mutex_lock(&j3_lock);
	if (on && e == PM_SUSPEND_PREPARE)
		j3_set(J3_STOCK_KHZ);
	else if (on && e == PM_POST_SUSPEND && !j3_hot)
		j3_set(J3_FAST_KHZ);
	mutex_unlock(&j3_lock);
	return NOTIFY_DONE;
}
static struct notifier_block j3_pm_nb = { .notifier_call = j3_pm };

static int __init j3_memfast_init(void)
{
	return register_pm_notifier(&j3_pm_nb);
}
late_initcall(j3_memfast_init);
MODULE_LICENSE("GPL v2");
