// SPDX-License-Identifier: GPL-2.0
/*
 * Galaxy J3 2017 (Exynos 7570) CPU frequency scaling through pwrcal dvfs_cpucl0 (stock exynos-sc-cpufreq
 * calls the same cal_dfs_set_rate). One cluster, 4 x A53, one shared policy.
 *
 * Frequency only: the CPU rail (S2MPU06 BUCK1) has no voltage control on this 4.19 port (giving it a range
 * hung the kernel, see the pmic dtsi), so it stays at the bootloader's voltage for the boot clock. Every level
 * offered here is at or below the boot clock, so it is always within that voltage; lower clocks still cut the
 * dynamic power. Levels = stock DT cl0_max_support_idx 5 .. cl0_min_support_idx 14, capped at the boot rate.
 *
 * Optional voltage scaling (EXPERIMENTAL, off by default): echo 1 > /sys/module/j3_cpufreq/parameters/dvs.
 * BUCK1 is the shared SoC rail (stock: cpucl0, g3d, mif, int, disp and cam all name BUCK1), so the voltage is
 * max(cpu ASV voltage for the level, floor_uv), floor_uv defaulting to 775 mV (MIF and G3D at 830 MHz need
 * 762.5 mV in the pwrcal ASV tables). The rail has no DT voltage range (a range made the regulator core touch it
 * at boot and hung the kernel), so the selector is written through the S2MPU06 driver's own ops, raised before a
 * clock increase and lowered after a decrease, never above max_uv. Turning dvs off restores the boot voltage.
 */
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/delay.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <linux/regulator/driver.h>
#include "../regulator/internal.h"
#include "../soc/samsung/pwrcal/pwrcal.h"
#include "../soc/samsung/pwrcal/S5E7570/S5E7570-vclk.h"

#define J3_CL0_MAX_IDX	5	/* stock cl0_max_support_idx */
#define J3_CL0_MIN_IDX	14	/* stock cl0_min_support_idx */
#define J3_RAMP_UV_US	12000	/* BUCK1 regulator-ramp-delay */

static struct cpufreq_frequency_table *j3_freq_table;
static unsigned int j3_boot_khz;

/* --- experimental BUCK1 voltage scaling --- */
static unsigned int j3_asv_uv[32];		/* pwrcal ASV voltage per pwrcal level */
static int j3_asv_n;
static struct regulator_dev *j3_rdev;
static int j3_boot_uv, j3_cur_uv;
static DEFINE_MUTEX(j3_dvs_lock);

static unsigned int floor_uv = 775000;
module_param(floor_uv, uint, 0644);
MODULE_PARM_DESC(floor_uv, "lowest BUCK1 voltage (shared rail: MIF/G3D need 762.5 mV at 830 MHz)");
static unsigned int max_uv = 950000;
module_param(max_uv, uint, 0644);
MODULE_PARM_DESC(max_uv, "highest BUCK1 voltage the driver will ever set");

static int j3_buck1_set(int uv)
{
	const struct regulator_desc *d = j3_rdev->desc;
	int sel, ret, delay;

	if (uv == j3_cur_uv)
		return 0;
	sel = DIV_ROUND_UP(uv - (int)d->min_uV, (int)d->uV_step);
	if (sel < 0 || sel > (int)d->vsel_mask)
		return -EINVAL;
	ret = d->ops->set_voltage_sel(j3_rdev, sel);
	if (ret)
		return ret;
	delay = DIV_ROUND_UP(abs(uv - j3_cur_uv), J3_RAMP_UV_US) + 25;	/* settle margin */
	udelay(delay);
	j3_cur_uv = uv;
	return 0;
}

static int j3_level_uv(int pwrcal_idx)
{
	int uv = pwrcal_idx < j3_asv_n ? j3_asv_uv[pwrcal_idx] : j3_boot_uv;

	if (uv < (int)floor_uv)
		uv = floor_uv;
	if (uv > (int)max_uv)
		uv = max_uv;
	return uv;
}

static bool dvs;
static int j3_dvs_set(const char *val, const struct kernel_param *kp)
{
	bool on;
	int ret = kstrtobool(val, &on);

	if (ret)
		return ret;
	mutex_lock(&j3_dvs_lock);
	if (on && !j3_rdev) {
		struct regulator *r = regulator_get(NULL, "BUCK1");

		if (IS_ERR_OR_NULL(r) || !r->rdev->desc->ops->set_voltage_sel ||
		    !r->rdev->desc->ops->get_voltage_sel || !r->rdev->desc->uV_step) {
			pr_err("j3-cpufreq: dvs: BUCK1 not usable\n");
			mutex_unlock(&j3_dvs_lock);
			return -ENODEV;
		}
		j3_rdev = r->rdev;
		ret = j3_rdev->desc->ops->get_voltage_sel(j3_rdev);
		j3_boot_uv = ret < 0 ? 0 : j3_rdev->desc->min_uV + ret * j3_rdev->desc->uV_step;
		if (j3_boot_uv < 700000 || j3_boot_uv > 1100000) {
			pr_err("j3-cpufreq: dvs: BUCK1 reads %d uV, refusing\n", j3_boot_uv);
			j3_rdev = NULL;
			mutex_unlock(&j3_dvs_lock);
			return -EIO;
		}
		j3_cur_uv = j3_boot_uv;
		pr_info("j3-cpufreq: dvs: BUCK1 at %d uV (sel reg 0x%x)\n", j3_boot_uv, j3_rdev->desc->vsel_reg);
	}
	if (j3_rdev) {
		/* the current level's voltage, or the boot voltage when turning off */
		unsigned int khz = (unsigned int)cal_dfs_get_rate(dvfs_cpucl0);
		int i, uv = j3_boot_uv;

		for (i = 0; on && j3_freq_table[i].frequency != CPUFREQ_TABLE_END; i++)
			if (j3_freq_table[i].frequency == khz)
				uv = j3_level_uv(j3_freq_table[i].driver_data);
		ret = j3_buck1_set(uv);
		pr_info("j3-cpufreq: dvs %s: %u kHz at %d uV (%d)\n", on ? "on" : "off", khz, j3_cur_uv, ret);
	}
	dvs = on;
	mutex_unlock(&j3_dvs_lock);
	return 0;
}
static const struct kernel_param_ops j3_dvs_ops = { .set = j3_dvs_set, .get = param_get_bool };
module_param_cb(dvs, &j3_dvs_ops, &dvs, 0644);
MODULE_PARM_DESC(dvs, "EXPERIMENTAL: scale the BUCK1 voltage with the CPU clock");

static int j3_cpufreq_target_index(struct cpufreq_policy *policy, unsigned int index)
{
	unsigned int khz = j3_freq_table[index].frequency;
	unsigned int old = (unsigned int)cal_dfs_get_rate(dvfs_cpucl0);
	int uv, ret;

	if (khz > j3_boot_khz)	/* never above the voltage the bootloader set */
		return -EINVAL;

	mutex_lock(&j3_dvs_lock);
	if (!dvs || !j3_rdev) {
		mutex_unlock(&j3_dvs_lock);
		return cal_dfs_set_rate(dvfs_cpucl0, khz) < 0 ? -EIO : 0;
	}
	uv = j3_level_uv(j3_freq_table[index].driver_data);
	if (khz > old && j3_buck1_set(uv)) {	/* voltage up first */
		mutex_unlock(&j3_dvs_lock);
		return -EIO;
	}
	ret = cal_dfs_set_rate(dvfs_cpucl0, khz) < 0 ? -EIO : 0;
	if (!ret && khz < old)
		j3_buck1_set(uv);			/* then down after the clock */
	mutex_unlock(&j3_dvs_lock);
	return ret;
}

static unsigned int j3_cpufreq_get(unsigned int cpu)
{
	return (unsigned int)cal_dfs_get_rate(dvfs_cpucl0);
}

static int j3_cpufreq_init(struct cpufreq_policy *policy)
{
	policy->clk = NULL;
	cpumask_setall(policy->cpus);
	return cpufreq_generic_init(policy, j3_freq_table, 100000);	/* 100 us */
}

static struct cpufreq_driver j3_cpufreq_driver = {
	.name = "j3-cpufreq",
	.flags = CPUFREQ_STICKY | CPUFREQ_NEED_INITIAL_FREQ_CHECK,
	.verify = cpufreq_generic_frequency_table_verify,
	.target_index = j3_cpufreq_target_index,
	.get = j3_cpufreq_get,
	.init = j3_cpufreq_init,
	.attr = cpufreq_generic_attr,
};

static int __init j3_cpufreq_register(void)
{
	unsigned long rates[32] = { 0 };
	int n, i, k = 0;

	if (!of_machine_is_compatible("samsung,exynos7570"))
		return -ENODEV;

	j3_boot_khz = (unsigned int)cal_dfs_get_rate(dvfs_cpucl0);
	n = cal_dfs_get_rate_table(dvfs_cpucl0, rates);
	if (n <= J3_CL0_MIN_IDX || n > 32 || !j3_boot_khz) {
		pr_err("j3-cpufreq: pwrcal table %d levels, boot %u kHz: not registering\n", n, j3_boot_khz);
		return -ENODEV;
	}

	j3_freq_table = kcalloc(J3_CL0_MIN_IDX - J3_CL0_MAX_IDX + 2, sizeof(*j3_freq_table), GFP_KERNEL);
	if (!j3_freq_table)
		return -ENOMEM;
	/* pwrcal lists the fastest level first; cpufreq tables may be in any order */
	for (i = J3_CL0_MAX_IDX; i <= J3_CL0_MIN_IDX; i++) {
		if (rates[i] > j3_boot_khz)
			continue;
		j3_freq_table[k].driver_data = i;
		j3_freq_table[k++].frequency = rates[i];
		pr_info("j3-cpufreq: level %d: %lu kHz\n", i, rates[i]);
	}
	j3_freq_table[k].frequency = CPUFREQ_TABLE_END;
	pr_info("j3-cpufreq: %d levels, boot %u kHz (voltage fixed at boot level)\n", k, j3_boot_khz);

	{	/* ASV voltages for the experimental dvs switch */
		static struct dvfs_rate_volt rv[32];
		int m = cal_dfs_get_rate_asv_table(dvfs_cpucl0, rv);

		for (i = 0; i < m && i < 32; i++) {
			if (rv[i].rate != rates[i]) {	/* tables must line up, else no dvs */
				m = 0;
				break;
			}
			j3_asv_uv[i] = rv[i].volt;
		}
		j3_asv_n = m > 0 ? min(m, 32) : 0;
	}
	if (k < 2) {
		kfree(j3_freq_table);
		return -ENODEV;
	}
	return cpufreq_register_driver(&j3_cpufreq_driver);
}
late_initcall(j3_cpufreq_register);

MODULE_DESCRIPTION("Galaxy J3 2017 CPU frequency scaling (pwrcal)");
MODULE_LICENSE("GPL v2");
