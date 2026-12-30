// SPDX-License-Identifier: GPL-2.0
/*
 * Galaxy J3 2017 (Exynos 7570) system sleep, after the stock 3.18 drivers/soc/samsung/exynos-pm.c +
 * exynos-powermode.c + arch/arm64/kernel/psci.c (PSCI_SYSTEM_SLEEP):
 *   syscore suspend: PMU wakeup masks (stock DT SYS_SLEEP column) + pmucal SYS_SLEEP sequence (cal_pm_enter)
 *   enter:           cpu_suspend() -> PSCI 0.1 CPU_SUSPEND with affinity level 3 (Samsung EL3 = system sleep)
 *   syscore resume:  cal_pm_exit / cal_pm_earlywakeup, wakeup reason.
 * The firmware is PSCI 0.1 (no SYSTEM_SUSPEND), so without this the kernel only offers s2idle.
 *
 * Off by default: "mem" stays s2idle until `echo 1 > /sys/module/j3_pm/parameters/deep` registers the suspend
 * ops (then /sys/power/mem_sleep shows [deep]; `echo s2idle > /sys/power/mem_sleep` goes back).
 */
#include <linux/cpu_pm.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/psci.h>
#include <linux/sizes.h>
#include <linux/suspend.h>
#include <linux/syscore_ops.h>
#include <asm/smp.h>
#include <asm/suspend.h>
#include <soc/samsung/exynos-pmu.h>
#include <soc/samsung/cal-if.h>

#define PMU_EINT_WAKEUP_MASK	0x60C
#define PMU_WAKEUP_MASK		0x610
#define PMU_WAKEUP_MASK2	0x614
#define PMU_WAKEUP_MASK3	0x618
#define PMU_WAKEUP_STAT		0x600
#define PMU_WAKEUP_STAT2	0x604

/* stock exynos7570-rev01.dtsi exynos-powermode, SYS_SLEEP column */
#define J3_WAKEUP_MASK_SLEEP	0x400FFFFE
#define J3_WAKEUP_MASK2_SLEEP	0xFFFF00FF
#define J3_WAKEUP_MASK3_SLEEP	0xFFFF00FF
/* same node, SYS_SICD column (system idle clock down: stock cpuidle; only wakeup_mask is set) */
#define J3_WAKEUP_MASK_SICD	0x400F91E1

/* stock psci_suspend_customized_finisher(PSCI_SYSTEM_SLEEP): id 0, type 0, affinity level 3 */
#define J3_PSCI_SYSTEM_SLEEP	(3U << 24)

extern u64 exynos_get_eint_wake_mask(void);

/* PMU_ALIVE (S5E7570-sfrbase.h). Direct MMIO: exynos_pmu_read/write go through the Exynos 850 PMU
 * driver's regmap, which never probes on the 7570 (NULL regmap oops). */
#define J3_PMU_ALIVE_PA		0x11C80000
static void __iomem *j3_pmu;
#define j3_pmu_wr(off, v)	writel(v, j3_pmu + (off))
#define j3_pmu_rd(off)		readl(j3_pmu + (off))

static bool j3_in_deep;		/* syscore hooks run only for a deep suspend, not s2idle */
static bool j3_early_wakeup;
/* debug: bit 0 = PMU wakeup masks, bit 1 = pmucal SYS_SLEEP sequence (both needed for real sleep) */
static unsigned int j3_stage = 3;
module_param_named(stage, j3_stage, uint, 0644);
static unsigned int j3_deep_count, j3_early_count;
/* debug: PSCI 0.1 power_state for the sleep call (stock: 0x03000000 system sleep, 0x00000001 system idle) */
static unsigned int j3_psci_state = J3_PSCI_SYSTEM_SLEEP;
module_param_named(psci_state, j3_psci_state, uint, 0644);
/* debug: raise an SGI on this CPU right before the call -> firmware should return at once (stock test_early_wakeup) */
static bool j3_early_test;
module_param_named(early, j3_early_test, bool, 0644);
static int j3_last_ret;
module_param_named(last_ret, j3_last_ret, int, 0444);
/* system power mode: 0 = SYS_SLEEP (deep sleep), 1 = SYS_SICD (system idle clock down; use psci_state=1) */
static unsigned int j3_mode;
module_param_named(mode, j3_mode, uint, 0644);
#define J3_SYSMODE		(j3_mode ? SYS_SICD : SYS_SLEEP)

/*
 * Breadcrumbs in a reserved no-map page (DT j3_pm_crumbs@45010000), written uncached: DRAM survives the
 * Power+VolDown forced restart, so the next boot shows how far a sleep/wake got (prev_step, prev_stat).
 *   0x11 masks set  0x12 cal_pm_enter done  0x13 calling PSCI
 *   0x21 back from PSCI  0x22 cpu_pm exit done  0x23 syscore resume  0x24 cal_pm_exit done  0x25 resume done
 */
#define J3_CRUMB_PA		0x45010000
#define J3_CRUMB_MAGIC		0x4A33504D	/* "J3PM" */
static u32 __iomem *j3_crumb;
static unsigned int j3_prev_step, j3_prev_stat, j3_prev_count;
module_param_named(prev_step, j3_prev_step, uint, 0444);
module_param_named(prev_stat, j3_prev_stat, uint, 0444);
module_param_named(prev_count, j3_prev_count, uint, 0444);

/* see oneui9/src/kernel-pm-keep.py */
static unsigned int j3_keep = 2;	/* bit 2 proven on the phone 2026-12-26: without it the Wi-Fi/Bluetooth chip is dead after one sleep */
module_param_named(keep, j3_keep, uint, 0644);
static void __iomem *j3_mif;			/* CMU_MIF 0x10460000 */
static const u16 j3_qch[] = { 0x201C, 0x202C, 0x2028 };	/* ASYNCM_LH WFBT, GNSS, CP */
static u32 j3_qch_was[ARRAY_SIZE(j3_qch)];
#define PMU_MIF_CONFIG		0x240	/* CENTRAL_SEQ_MIF_CONFIGURATION, bit 16 = 0: memory interface goes down */
#define PMU_WIFI_CTRL_NS	0x140
#define PMU_WIFI_CTRL_S		0x144

static void j3_qch_put(const char *when)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(j3_qch); i++) {
		pr_info("j3-pm: bridge 0x%x: 0x%08x, before sleep 0x%08x (%s)\n", j3_qch[i], readl(j3_mif + j3_qch[i]), j3_qch_was[i], when);
		if (j3_keep & 3)
			writel(j3_qch_was[i], j3_mif + j3_qch[i]);
	}
}

static inline void j3_step(u32 step)
{
	if (j3_crumb) {
		writel(step, j3_crumb + 1);
		dsb(sy);
	}
}

static int j3_pm_syscore_suspend(void)
{
	if (!j3_in_deep)
		return 0;
	pr_emerg("j3-pm: syscore suspend, stage 0x%x\n", j3_stage);
	if (j3_stage & 1) {
		j3_pmu_wr(PMU_EINT_WAKEUP_MASK, (u32)exynos_get_eint_wake_mask());
		j3_pmu_wr(PMU_WAKEUP_MASK, j3_mode ? J3_WAKEUP_MASK_SICD : J3_WAKEUP_MASK_SLEEP);
		j3_pmu_wr(PMU_WAKEUP_MASK2, j3_mode ? 0 : J3_WAKEUP_MASK2_SLEEP);
		j3_pmu_wr(PMU_WAKEUP_MASK3, j3_mode ? 0 : J3_WAKEUP_MASK3_SLEEP);
		pr_emerg("j3-pm: wakeup masks set (eint 0x%08x)\n", (u32)exynos_get_eint_wake_mask());
	}
	j3_step(0x11);
	if (j3_stage & 2) {
		int i, ret;

		for (i = 0; i < ARRAY_SIZE(j3_qch); i++)
			j3_qch_was[i] = readl(j3_mif + j3_qch[i]);
		pr_info("j3-pm: keep %u, MIF config 0x%x, option 0x%x, wifi 0x%x 0x%x\n", j3_keep, j3_pmu_rd(PMU_MIF_CONFIG), j3_pmu_rd(0x248), j3_pmu_rd(PMU_WIFI_CTRL_NS), j3_pmu_rd(PMU_WIFI_CTRL_S));
		ret = cal_pm_enter(J3_SYSMODE);
		if (j3_keep & 2)
			j3_qch_put("entry");
		if (j3_keep & 4)
			j3_pmu_wr(PMU_MIF_CONFIG, j3_pmu_rd(PMU_MIF_CONFIG) | BIT(16));

		pr_emerg("j3-pm: cal_pm_enter(%s) = %d\n", j3_mode ? "SYS_SICD" : "SYS_SLEEP", ret);
	}
	j3_step(0x12);
	return 0;
}

static void j3_pm_syscore_resume(void)
{
	unsigned int stat, eint;

	if (!j3_in_deep)
		return;
	j3_step(0x23);
	stat = j3_pmu_rd(PMU_WAKEUP_STAT);
	eint = j3_pmu_rd(PMU_WAKEUP_STAT2);
	if (j3_crumb)
		writel(stat, j3_crumb + 3);
	pr_emerg("j3-pm: syscore resume\n");
	if (j3_stage & 2) {
		if (j3_early_wakeup)
			cal_pm_earlywakeup(J3_SYSMODE);
		else
			cal_pm_exit(J3_SYSMODE);
		j3_qch_put("resume");
		pr_info("j3-pm: after: MIF config 0x%x, wifi 0x%x 0x%x\n", j3_pmu_rd(PMU_MIF_CONFIG), j3_pmu_rd(PMU_WIFI_CTRL_NS), j3_pmu_rd(PMU_WIFI_CTRL_S));
	}
	j3_step(0x24);
	pr_info("j3-pm: %s, WAKEUP_STAT 0x%08x WAKEUP_STAT2 0x%08x\n",
		j3_early_wakeup ? "early wakeup (sleep aborted)" : "woke from deep sleep", stat, eint);
	j3_step(0x25);
}

static struct syscore_ops j3_pm_syscore_ops = {
	.suspend = j3_pm_syscore_suspend,
	.resume = j3_pm_syscore_resume,
};

/*
 * Resume entry given to the firmware: runs with the MMU off at the physical address, stores breadcrumb 0x20
 * straight to DRAM (step word of the crumb page), then continues into the kernel's cpu_resume.
 */
extern char j3_resume_stub[];
asm(".pushsection .idmap.text, \"awx\"\n"
    ".align 3\n"
    ".global j3_resume_stub\n"
    "j3_resume_stub:\n"
    "	ldr	x1, 1f\n"
    "	mov	w2, #0x20\n"
    "	str	w2, [x1]\n"
    "	dsb	sy\n"
    "	b	cpu_resume\n"
    "	.align 3\n"
    "1:	.quad	0x45010004\n"
    ".popsection\n");
static bool j3_use_stub = true;
module_param_named(resume_stub, j3_use_stub, bool, 0644);
/* program CPU0's PMU local power off before the PSCI call (stock enter_c2 cal_cpu_disable) */
static bool j3_cpu_off_cfg = true;
module_param_named(cpu_off_cfg, j3_cpu_off_cfg, bool, 0644);

static int j3_pm_finisher(unsigned long arg)
{
	unsigned long entry = j3_use_stub ? __pa_symbol(j3_resume_stub) : __pa_symbol(cpu_resume);

	if (j3_early_test)
		arch_send_call_function_single_ipi(smp_processor_id());
	return psci_ops.cpu_suspend(j3_psci_state, entry);
}

static int j3_pm_begin(suspend_state_t state)
{
	j3_in_deep = state == PM_SUSPEND_MEM;
	return 0;
}

static void j3_pm_end(void)
{
	j3_in_deep = false;
}

static int j3_pm_enter(suspend_state_t state)
{
	int ret;

	if (state != PM_SUSPEND_MEM)
		return -EINVAL;
	pr_emerg("j3-pm: enter, PSCI system sleep\n");
	/* GIC distributor / CPU interface state across the power-down */
	cpu_pm_enter();
	cpu_cluster_pm_enter();
	if (j3_crumb) {
		writel(readl(j3_crumb + 2) + 1, j3_crumb + 2);
		writel(0, j3_crumb + 3);
	}
	/*
	 * Stock enter_c2(): the kernel (not EL3) sets CPUCL0_CPU0_CONFIGURATION local power to 0 before the
	 * PSCI suspend, so the core really powers off at the firmware's WFI (otherwise EL3 parks in wfi forever).
	 */
	if (j3_cpu_off_cfg)
		cal_cpu_disable(0);
	j3_step(0x13);
	ret = cpu_suspend(0, j3_pm_finisher);
	j3_step(0x21);
	if (j3_cpu_off_cfg)
		cal_cpu_enable(0);	/* stock does it only on early wakeup; harmless (already on) after a real one */
	cpu_cluster_pm_exit();
	cpu_pm_exit();
	j3_step(0x22);
	j3_last_ret = ret;
	pr_emerg("j3-pm: back from PSCI (state 0x%08x), ret %d\n", j3_psci_state, ret);

	j3_early_wakeup = ret != 0;
	j3_deep_count++;
	if (j3_early_wakeup)
		j3_early_count++;
	return 0;
}

static const struct platform_suspend_ops j3_pm_ops = {
	.valid = suspend_valid_only_mem,
	.begin = j3_pm_begin,
	.enter = j3_pm_enter,
	.end = j3_pm_end,
};

static bool deep;
static int j3_pm_set_deep(const char *val, const struct kernel_param *kp)
{
	bool on;
	int ret = kstrtobool(val, &on);

	if (ret)
		return ret;
	if (on && !deep) {
		if (!psci_ops.cpu_suspend)
			return -ENODEV;
		j3_pmu = ioremap(J3_PMU_ALIVE_PA, SZ_64K);
		j3_mif = ioremap(0x10460000, SZ_16K);
		if (!j3_pmu || !j3_mif)
			return -ENOMEM;
		register_syscore_ops(&j3_pm_syscore_ops);
		suspend_set_ops(&j3_pm_ops);
		deep = true;
		pr_info("j3-pm: deep sleep (PSCI system sleep) available\n");
	} else if (!on && deep) {
		return -EBUSY;	/* switch back with: echo s2idle > /sys/power/mem_sleep */
	}
	return 0;
}

static const struct kernel_param_ops j3_pm_deep_ops = {
	.set = j3_pm_set_deep,
	.get = param_get_bool,
};
module_param_cb(deep, &j3_pm_deep_ops, &deep, 0644);
MODULE_PARM_DESC(deep, "1 = offer deep sleep (stock Exynos SYS_SLEEP) for mem suspend");
module_param_named(deep_count, j3_deep_count, uint, 0444);
module_param_named(early_count, j3_early_count, uint, 0444);

static int __init j3_pm_crumb_init(void)
{
	j3_crumb = ioremap(J3_CRUMB_PA, SZ_4K);
	if (!j3_crumb)
		return 0;
	if (readl(j3_crumb) == J3_CRUMB_MAGIC) {
		j3_prev_step = readl(j3_crumb + 1);
		j3_prev_count = readl(j3_crumb + 2);
		j3_prev_stat = readl(j3_crumb + 3);
		pr_info("j3-pm: previous boot: last step 0x%x, %u sleep calls, wake stat 0x%08x\n",
			j3_prev_step, j3_prev_count, j3_prev_stat);
	} else {
		writel(J3_CRUMB_MAGIC, j3_crumb);
		writel(0, j3_crumb + 2);
	}
	writel(0, j3_crumb + 1);	/* this boot: no sleep step yet */
	return 0;
}
late_initcall(j3_pm_crumb_init);

MODULE_DESCRIPTION("Galaxy J3 2017 deep sleep");
MODULE_LICENSE("GPL v2");
