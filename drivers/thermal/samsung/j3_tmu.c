// SPDX-License-Identifier: GPL-2.0
/*
 * Galaxy J3 2017 (Exynos 7570) SoC temperature sensor (TMU, TEM1455X at 0x10130000) and clock limits.
 *
 * Start sequence and temperature formula: stock 3.18 exynos_tmu.c for the 7570. Trips: stock ECT table
 * (76/81/86/91/96/101 C, hotplug at 106, hardware reset at 115). Here software polls the sensor and only lowers
 * the highest allowed CPU and GPU clock; there is no interrupt, no hardware reset and no power off, so a wrong
 * reading can slow the phone down but never switch it off.
 * The sensor's clock (peri_tmu_cpucl0) is on before the first register access: a gated block would hang the bus.
 */
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>
#include <linux/j3_tmu.h>

#define TRIMINFO	0x00
#define TRIMINFO1	0x04
#define CONTROL		0x20
#define CONTROL1	0x24
#define STATUS		0x28
#define CUR_TEMP	0x40
#define INTEN		0x110

#define CORE_EN		BIT(0)
#define TRIP_EN		BIT(12)

static const unsigned int cpu_cap[] = { UINT_MAX, 1248000, 1144000, 1014000, 902000, 757000, 546000 };
static const unsigned int gpu_cap[] = { 0, 0, 666000, 666000, 553000, 415000, 415000 };	/* kHz, 0 = no cap */
#define MAX_LEVEL	((int)ARRAY_SIZE(cpu_cap) - 1)

static int start = 76;
module_param(start, int, 0644);
MODULE_PARM_DESC(start, "temperature of the first limit (C); one more level every 5 C");
static int level;
module_param(level, int, 0444);
static int emul;
module_param(emul, int, 0644);
MODULE_PARM_DESC(emul, "test: pretend this temperature (C), 0 = sensor");

unsigned int j3_tmu_gpu_max_khz;	/* read by panfrost_devfreq_target() */
EXPORT_SYMBOL_GPL(j3_tmu_gpu_max_khz);

static struct {
	void __iomem *base;
	struct clk *clk;
	struct thermal_zone_device *tz;
	struct delayed_work work;
	struct mutex lock;
	int trim, ptat;
	bool on, ready;
} t = { .lock = __MUTEX_INITIALIZER(t.lock) };

static void j3_tmu_start_hw(void)
{
	u32 con, trim = readl(t.base + TRIMINFO), buf = (readl(t.base + TRIMINFO1) >> 18) & 0xf;
	int i;

	t.trim = trim & 0x1ff;
	if (!t.trim)
		t.trim = 50;			/* no e-fuse: stock default */
	t.ptat = (trim >> 18) & 7;
	if (!t.ptat)
		t.ptat = 1;			/* stock default_ptat_cont */

	con = readl(t.base + CONTROL) & ~TRIP_EN;
	writel(con, t.base + CONTROL);
	for (i = 0; i < 10 && !(readl(t.base + STATUS) & 1); i++)
		udelay(5);
	writel(0, t.base + INTEN);
	con &= ~((5 << 20) | (7 << 13));
	con |= (4 << 13) | CORE_EN;		/* noise cancel mode 4, sensor mux 0 */
	writel(readl(t.base + CONTROL1) | (t.ptat << 20) | (buf << 12), t.base + CONTROL1);
	writel(con, t.base + CONTROL);
	for (i = 0; i < 10 && !(readl(t.base + STATUS) & 1); i++)
		udelay(5);
	usleep_range(1000, 2000);
}

static int j3_tmu_read(void)			/* C, or -1 while the sensor has no valid sample */
{
	if (!(readl(t.base + CONTROL) & CORE_EN))	/* lost in a power-down state */
		j3_tmu_start_hw();
	if (!(readl(t.base + STATUS) & BIT(12)))
		return -1;
	return clamp((int)(readl(t.base + CUR_TEMP) & 0x1ff) - t.trim + 25, 10, 125);
}

static int j3_tmu_get_temp(struct thermal_zone_device *tz, int *temp)
{
	int c = -1;

	mutex_lock(&t.lock);
	if (t.on)
		c = emul ? emul : j3_tmu_read();
	mutex_unlock(&t.lock);
	if (c < 0)
		return -EAGAIN;
	*temp = c * 1000;
	return 0;
}
static struct thermal_zone_device_ops j3_tmu_tz_ops = { .get_temp = j3_tmu_get_temp };

static int j3_tmu_policy(struct notifier_block *nb, unsigned long event, void *data)
{
	struct cpufreq_policy *policy = data;

	if (event == CPUFREQ_ADJUST && level > 0)
		cpufreq_verify_within_limits(policy, 0, cpu_cap[level]);
	return NOTIFY_OK;
}
static struct notifier_block j3_tmu_nb = { .notifier_call = j3_tmu_policy };

static void j3_tmu_apply(int new)
{
	if (new == level)
		return;
	pr_info("j3-tmu: limit level %d -> %d\n", level, new);
	level = new;
	WRITE_ONCE(j3_tmu_gpu_max_khz, gpu_cap[new]);
	cpufreq_update_policy(0);
}

static void j3_tmu_poll(struct work_struct *w)
{
	int c, up, new = level;

	mutex_lock(&t.lock);
	if (!t.on) {
		mutex_unlock(&t.lock);
		return;
	}
	c = emul ? emul : j3_tmu_read();
	mutex_unlock(&t.lock);

	if (c >= 0) {
		up = c < start ? 0 : min((c - start) / 5 + 1, MAX_LEVEL);
		if (up > level)
			new = up;
		else if (c < start + 5 * (level - 1) - 3)	/* 3 C below the trip of this level */
			new = max(level - 1, up);
		j3_tmu_apply(new);
	}
	queue_delayed_work(system_power_efficient_wq, &t.work,
			   msecs_to_jiffies(c >= start - 10 ? 250 : 1000));
}

static int j3_tmu_enable(void)
{
	struct device_node *np;
	struct of_phandle_args a;
	int ret;

	if (!t.ready) {
		/* clock 372 of the pwrcal controller, the one every other block uses */
		np = of_find_compatible_node(NULL, NULL, "samsung,exynos7570-clock");
		if (!np)
			return -ENODEV;
		a.np = np;
		a.args_count = 1;
		a.args[0] = 372;		/* peri_tmu_cpucl0 */
		t.clk = of_clk_get_from_provider(&a);
		of_node_put(np);
		if (IS_ERR(t.clk))
			return PTR_ERR(t.clk);
		pr_info("j3-tmu: clock %s\n", __clk_get_name(t.clk));
		t.base = ioremap(0x10130000, 0x200);
		if (!t.base)
			return -ENOMEM;
		INIT_DEFERRABLE_WORK(&t.work, j3_tmu_poll);
		cpufreq_register_notifier(&j3_tmu_nb, CPUFREQ_POLICY_NOTIFIER);
		t.ready = true;
	}
	ret = clk_prepare_enable(t.clk);
	if (ret)
		return ret;
	mutex_lock(&t.lock);
	j3_tmu_start_hw();
	t.on = true;
	pr_info("j3-tmu: control %08x status %08x trim %d ptat %d code %u -> %d C\n", readl(t.base + CONTROL),
		readl(t.base + STATUS), t.trim, t.ptat, readl(t.base + CUR_TEMP) & 0x1ff, j3_tmu_read());
	mutex_unlock(&t.lock);
	if (!t.tz) {
		t.tz = thermal_zone_device_register("soc", 0, 0, NULL, &j3_tmu_tz_ops, NULL, 0, 0);
		if (IS_ERR(t.tz))
			t.tz = NULL;
	}
	queue_delayed_work(system_power_efficient_wq, &t.work, HZ);
	return 0;
}

static bool on = J3_TMU_DEFAULT_ON;
static bool booted;

static int j3_tmu_on_set(const char *val, const struct kernel_param *kp)
{
	bool v;
	int ret = kstrtobool(val, &v);

	if (ret)
		return ret;
	if (!booted || v == t.on) {		/* command line: applied by the initcall */
		on = v;
		return 0;
	}
	if (v) {
		ret = j3_tmu_enable();
	} else {
		mutex_lock(&t.lock);
		t.on = false;
		mutex_unlock(&t.lock);
		cancel_delayed_work_sync(&t.work);
		j3_tmu_apply(0);
		clk_disable_unprepare(t.clk);
	}
	if (!ret)
		on = v;
	return ret;
}
static const struct kernel_param_ops j3_tmu_on_ops = { .set = j3_tmu_on_set, .get = param_get_bool };
module_param_cb(on, &j3_tmu_on_ops, &on, 0644);

static int __init j3_tmu_init(void)
{
	int ret = 0;

	booted = true;
	if (!of_machine_is_compatible("samsung,exynos7570"))
		return 0;
	if (on)
		ret = j3_tmu_enable();
	if (ret) {
		on = false;
		pr_err("j3-tmu: not started (%d)\n", ret);
	}
	return 0;
}
late_initcall_sync(j3_tmu_init);
