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
#include <linux/thermal.h>
#include <linux/workqueue.h>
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
static int j3_base_uv;			/* fixed voltage while dvs is off: boot, or the 1430 MHz one */
static unsigned int j3_top_khz, j3_stock_khz;	/* highest clock allowed now; stock maximum (0: not on this chip) */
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

/* finds BUCK1 and its boot voltage once; j3_dvs_lock held */
static int j3_buck1_get(void)
{
	struct regulator *r;
	int ret;

	if (j3_rdev)
		return 0;
	r = regulator_get(NULL, "BUCK1");
	if (IS_ERR_OR_NULL(r) || !r->rdev->desc->ops->set_voltage_sel ||
	    !r->rdev->desc->ops->get_voltage_sel || !r->rdev->desc->uV_step) {
		pr_err("j3-cpufreq: dvs: BUCK1 not usable\n");
		return -ENODEV;
	}
	j3_rdev = r->rdev;
	ret = j3_rdev->desc->ops->get_voltage_sel(j3_rdev);
	j3_boot_uv = ret < 0 ? 0 : j3_rdev->desc->min_uV + ret * j3_rdev->desc->uV_step;
	if (j3_boot_uv < 700000 || j3_boot_uv > 1100000) {
		pr_err("j3-cpufreq: dvs: BUCK1 reads %d uV, refusing\n", j3_boot_uv);
		j3_rdev = NULL;
		return -EIO;
	}
	j3_cur_uv = j3_boot_uv;
	pr_info("j3-cpufreq: dvs: BUCK1 at %d uV (sel reg 0x%x)\n", j3_boot_uv, j3_rdev->desc->vsel_reg);
	j3_base_uv = j3_boot_uv;
	return 0;
}

static bool dvs;
static int j3_dvs_set(const char *val, const struct kernel_param *kp)
{
	bool on;
	int ret = kstrtobool(val, &on);

	if (ret)
		return ret;
	mutex_lock(&j3_dvs_lock);
	if (on) {
		ret = j3_buck1_get();
		if (ret) {
			mutex_unlock(&j3_dvs_lock);
			return ret;
		}
	}
	if (j3_rdev) {
		/* the current level's voltage, or the boot voltage when turning off */
		unsigned int khz = (unsigned int)cal_dfs_get_rate(dvfs_cpucl0);
		int i, uv = j3_base_uv;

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

#define J3_TURBO_MAX_UV	1050000
static int j3_turbo_uv(int idx)		/* table voltage of a step above 1430 MHz, or an error */
{
	int uv = idx < j3_asv_n ? j3_asv_uv[idx] : 0;

	return uv >= j3_base_uv && j3_base_uv && uv <= J3_TURBO_MAX_UV ? uv : -ERANGE;
}

static int j3_cpufreq_target_index(struct cpufreq_policy *policy, unsigned int index)
{
	unsigned int khz = j3_freq_table[index].frequency;
	unsigned int old = (unsigned int)cal_dfs_get_rate(dvfs_cpucl0);
	int uv, ret;


	mutex_lock(&j3_dvs_lock);
	if (khz > j3_top_khz) {		/* never above what the voltage is set for */
		mutex_unlock(&j3_dvs_lock);
		return -EINVAL;
	}
	if (!dvs || !j3_rdev) {
		int hi = j3_stock_khz && khz > j3_stock_khz ? j3_turbo_uv(j3_freq_table[index].driver_data) : 0;

		if (hi < 0 || (hi && (!j3_rdev || (hi > j3_cur_uv && j3_buck1_set(hi))))) {
			mutex_unlock(&j3_dvs_lock);
			return -EIO;
		}
		ret = cal_dfs_set_rate(dvfs_cpucl0, khz) < 0 ? -EIO : 0;
		if (!ret && j3_rdev && j3_base_uv && j3_cur_uv > max(hi, j3_base_uv))
			j3_buck1_set(max(hi, j3_base_uv));
		mutex_unlock(&j3_dvs_lock);
		return ret;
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

static int j3_cpufreq_verify(struct cpufreq_policy *policy)
{
	cpufreq_verify_within_limits(policy, 0, j3_top_khz);
	return cpufreq_generic_frequency_table_verify(policy);
}

static bool stock_max, j3_turbo;
static int j3_stock_max_set(const char *val, const struct kernel_param *kp)
{
	unsigned int khz;
	bool on;
	int uv, ret = kstrtobool(val, &on);

	if (ret)
		return ret;
	if (!j3_top_khz || !j3_stock_khz)
		return -ENODEV;		/* too early, or this chip has no higher step */
	uv = j3_asv_uv[J3_CL0_MAX_IDX];
	if (on == stock_max)
		return 0;
	if (j3_turbo)
		return -EBUSY;	/* turbo = 0 first */
	if (on) {
		mutex_lock(&j3_dvs_lock);
		ret = j3_buck1_get();
		if (!ret && (uv < j3_boot_uv - 50000 || uv > (int)max_uv))
			ret = -ERANGE;
		if (!ret && uv > j3_boot_uv)
			ret = j3_buck1_set(uv);
		if (!ret) {
			j3_base_uv = max(uv, j3_boot_uv);
			j3_top_khz = j3_stock_khz;
			stock_max = true;
		}
		mutex_unlock(&j3_dvs_lock);
		if (!ret)
			cpufreq_update_policy(0);
	} else {
		mutex_lock(&j3_dvs_lock);
		j3_top_khz = j3_boot_khz;
		mutex_unlock(&j3_dvs_lock);
		cpufreq_update_policy(0);	/* brings the clock down */
		mutex_lock(&j3_dvs_lock);
		khz = (unsigned int)cal_dfs_get_rate(dvfs_cpucl0);
		if (khz > j3_boot_khz)
			ret = cal_dfs_set_rate(dvfs_cpucl0, j3_boot_khz) < 0 ? -EIO : 0;
		if (!ret) {
			j3_base_uv = j3_boot_uv;
			if (!dvs)
				ret = j3_buck1_set(j3_boot_uv);
			stock_max = false;
		} else {
			j3_top_khz = j3_stock_khz;
		}
		mutex_unlock(&j3_dvs_lock);
	}
	pr_info("j3-cpufreq: stock_max %d: up to %u kHz, now %u kHz at %d uV (%d)\n", stock_max, j3_top_khz,
		(unsigned int)cal_dfs_get_rate(dvfs_cpucl0), j3_cur_uv, ret);
	return ret;
}
static const struct kernel_param_ops j3_stock_max_ops = { .set = j3_stock_max_set, .get = param_get_bool };
module_param_cb(stock_max, &j3_stock_max_ops, &stock_max, 0644);
MODULE_PARM_DESC(stock_max, "allow Samsung's highest CPU step (1430 MHz) at this chip's own table voltage");

/*
 * Turbo: 1586 MHz as long as the chip is below warm_mc, 1690 MHz only while there is burst time left and the chip is below burst_mc.
 * Burst time is used up at 1690 MHz and comes back at a quarter of that speed below it. The work is deferrable: an idle phone isn't woken.
 */
#define J3_TURBO_KHZ	1586000
#define J3_BURST_KHZ	1690000
#define J3_TICK_MS	100
static uint burst_ms = 2000, burst_mc = 60000, warm_mc = 68000, j3_left_ms, n_burst, n_warm, turbo_top = J3_BURST_KHZ;
module_param(burst_ms, uint, 0644);
module_param(burst_mc, uint, 0644);
module_param(warm_mc, uint, 0644);
module_param(turbo_top, uint, 0644);	/* 1586000 = no bursts */
module_param(n_burst, uint, 0444);
module_param(n_warm, uint, 0444);
static bool j3_warm;
static void j3_turbo_fn(struct work_struct *w);
static DECLARE_DEFERRABLE_WORK(j3_turbo_work, j3_turbo_fn);

static void j3_turbo_fn(struct work_struct *w)
{
	struct thermal_zone_device *z = thermal_zone_get_zone_by_name("soc");
	unsigned int top, was, khz, wmax = min(warm_mc, 75000U);
	int t;

	if (IS_ERR(z) || thermal_zone_get_temp(z, &t))
		t = 999000;		/* unknown = warm */
	mutex_lock(&j3_dvs_lock);
	if (!j3_turbo || !stock_max) {
		mutex_unlock(&j3_dvs_lock);
		return;
	}
	khz = (unsigned int)cal_dfs_get_rate(dvfs_cpucl0);
	if (khz >= J3_BURST_KHZ) {
		j3_left_ms -= min_t(uint, j3_left_ms, J3_TICK_MS);
		n_burst++;
	} else {
		j3_left_ms = min(j3_left_ms + J3_TICK_MS / 4, min(burst_ms, 10000U));
	}
	was = j3_top_khz;
	if (t >= (int)wmax && !j3_warm) {
		j3_warm = true;
		n_warm++;
	} else if (t < (int)wmax - 4000) {
		j3_warm = false;
	}
	if (j3_warm)
		top = j3_stock_khz;
	else if (turbo_top < J3_BURST_KHZ || t >= (int)burst_mc || !j3_left_ms || (was < J3_BURST_KHZ && j3_left_ms < min(burst_ms, 10000U) / 4))
		top = J3_TURBO_KHZ;
	else
		top = J3_BURST_KHZ;
	j3_top_khz = top;
	mutex_unlock(&j3_dvs_lock);
	if (top != was)
		cpufreq_update_policy(0);
	schedule_delayed_work(&j3_turbo_work, msecs_to_jiffies(J3_TICK_MS));
}

static int j3_turbo_set(const char *val, const struct kernel_param *kp)
{
	int i, found = 0, ret;
	bool on;

	ret = kstrtobool(val, &on);
	if (ret)
		return ret;
	if (on == j3_turbo)
		return 0;
	if (on) {
		if (!stock_max || !j3_rdev || dvs)
			return -EPERM;
		for (i = 0; j3_freq_table[i].frequency != CPUFREQ_TABLE_END; i++)
			if ((j3_freq_table[i].frequency == J3_TURBO_KHZ || j3_freq_table[i].frequency == J3_BURST_KHZ) &&
			    j3_turbo_uv(j3_freq_table[i].driver_data) > 0)
				found++;
		if (found != 2)
			return -ERANGE;		/* this chip needs more than 1050 mV */
		j3_left_ms = 0;
		j3_warm = false;
		j3_turbo = true;
		schedule_delayed_work(&j3_turbo_work, 0);
	} else {
		mutex_lock(&j3_dvs_lock);
		j3_turbo = false;
		j3_top_khz = j3_stock_khz;
		mutex_unlock(&j3_dvs_lock);
		cancel_delayed_work_sync(&j3_turbo_work);
		cpufreq_update_policy(0);	/* clock down, the voltage follows */
	}
	pr_info("j3-cpufreq: turbo %d\n", on);
	return 0;
}
static const struct kernel_param_ops j3_turbo_ops = { .set = j3_turbo_set, .get = param_get_bool };
module_param_cb(turbo, &j3_turbo_ops, &j3_turbo, 0644);
static int j3_volt_get(char *b, const struct kernel_param *kp)
{
	return scnprintf(b, PAGE_SIZE, "%d uV, top %u, now %lu, burst left %u ms\n", j3_cur_uv, j3_top_khz, cal_dfs_get_rate(dvfs_cpucl0), j3_left_ms);
}
static const struct kernel_param_ops j3_volt_ops = { .get = j3_volt_get };
module_param_cb(turbo_state, &j3_volt_ops, NULL, 0444);

static int j3_cpufreq_init(struct cpufreq_policy *policy)
{
	policy->clk = NULL;
	cpumask_setall(policy->cpus);
	return cpufreq_generic_init(policy, j3_freq_table, 100000);	/* 100 us */
}

/* before sleep: down to the start clock, which is fine at the start voltage too */
static int j3_cpufreq_suspend(struct cpufreq_policy *policy)
{
	int ret = 0;

	mutex_lock(&j3_dvs_lock);
	if ((unsigned int)cal_dfs_get_rate(dvfs_cpucl0) > j3_boot_khz)
		ret = cal_dfs_set_rate(dvfs_cpucl0, j3_boot_khz) < 0 ? -EIO : 0;
	if (!ret && !dvs && j3_rdev && j3_base_uv && j3_cur_uv > j3_base_uv)
		j3_buck1_set(j3_base_uv);
	mutex_unlock(&j3_dvs_lock);
	return ret;
}

/* after sleep: does BUCK1 still have the voltage we set? If not, set it again; if that fails, stay at the start clock */
static int j3_cpufreq_resume(struct cpufreq_policy *policy)
{
	const struct regulator_desc *d;
	int sel, uv, ret = 0;

	mutex_lock(&j3_dvs_lock);
	if (j3_rdev) {
		d = j3_rdev->desc;
		sel = d->ops->get_voltage_sel(j3_rdev);
		uv = sel < 0 ? -1 : (int)(d->min_uV + sel * d->uV_step);
		if (uv != j3_cur_uv) {
			int want = j3_cur_uv;

			pr_warn("j3-cpufreq: BUCK1 at %d uV after sleep, expected %d\n", uv, want);
			j3_cur_uv = uv < 0 ? 0 : uv;
			ret = j3_buck1_set(want);
			if (ret) {
				pr_err("j3-cpufreq: BUCK1 not restored (%d), staying at %u kHz\n", ret, j3_boot_khz);
				j3_top_khz = j3_boot_khz;
			}
		}
	}
	mutex_unlock(&j3_dvs_lock);
	return 0;
}

static struct cpufreq_driver j3_cpufreq_driver = {
	.name = "j3-cpufreq",
	.flags = CPUFREQ_STICKY | CPUFREQ_NEED_INITIAL_FREQ_CHECK,
	.verify = j3_cpufreq_verify,
	.target_index = j3_cpufreq_target_index,
	.get = j3_cpufreq_get,
	.init = j3_cpufreq_init,
	.suspend = j3_cpufreq_suspend,
	.resume = j3_cpufreq_resume,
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

	j3_freq_table = kcalloc(J3_CL0_MIN_IDX - J3_CL0_MAX_IDX + 4, sizeof(*j3_freq_table), GFP_KERNEL);
	if (!j3_freq_table)
		return -ENOMEM;
	/* pwrcal lists the fastest level first; cpufreq tables may be in any order */
	for (i = J3_CL0_MAX_IDX - 2; i <= J3_CL0_MIN_IDX; i++) {
		if (rates[i] > j3_boot_khz && i >= J3_CL0_MAX_IDX && (i != J3_CL0_MAX_IDX || cal_dfs_get_max_freq(dvfs_cpucl0) < rates[i]))
			continue;
		j3_freq_table[k].driver_data = i;
		j3_freq_table[k++].frequency = rates[i];
		pr_info("j3-cpufreq: level %d: %lu kHz\n", i, rates[i]);
	}
	j3_freq_table[k].frequency = CPUFREQ_TABLE_END;
	pr_info("j3-cpufreq: %d levels, boot %u kHz (voltage fixed at boot level)\n", k, j3_boot_khz);
	pr_info("j3-clock: cpu %u mem %lu bus %lu kHz\n", j3_boot_khz, cal_dfs_get_rate(dvfs_mif), cal_dfs_get_rate(dvfs_int));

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
	if (rates[J3_CL0_MAX_IDX] > j3_boot_khz && j3_asv_n > J3_CL0_MAX_IDX &&
	    cal_dfs_get_max_freq(dvfs_cpucl0) >= rates[J3_CL0_MAX_IDX])
		j3_stock_khz = rates[J3_CL0_MAX_IDX];
	j3_top_khz = j3_boot_khz;
	pr_info("j3-cpufreq: stock maximum %u kHz needs %u uV, off (stock_max)\n", j3_stock_khz, j3_asv_uv[J3_CL0_MAX_IDX]);
	return cpufreq_register_driver(&j3_cpufreq_driver);
}
late_initcall(j3_cpufreq_register);

MODULE_DESCRIPTION("Galaxy J3 2017 CPU frequency scaling (pwrcal)");
MODULE_LICENSE("GPL v2");
