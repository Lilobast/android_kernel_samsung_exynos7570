// SPDX-License-Identifier: GPL-2.0
/*
 * Galaxy J3 2017 (Exynos 7570) bring-up helper for the 4.19 port.
 *
 * There is no UART on this phone, so while the 4.19 kernel is brought up:
 *  - the kernel log is copied into the Samsung "exynos-snapshot" log_kernel ring
 *    (layout taken from the 3.18 exynos-ss driver), which the 3.18 kernel of TWRP
 *    shows as /proc/last_kmsg after the next reboot;
 *  - the reboot reason is set to "recovery" as early as possible, so a panic, a
 *    restart or a watchdog reset lands in TWRP instead of boot-looping;
 *  - a restart handler (PMU SWRESET) and a power-off handler (PS_HOLD low) are
 *    provided until the real exynos reboot driver is ported.
 *
 * Addresses come from the bootloader command line (ess_setup=0x46600000) and the
 * 3.18 driver: header at ess_setup, log_kernel ring at ess_setup + 2 MiB (2 MiB),
 * u32 physical write pointer at header + 0x200, magic at the ring end on wrap.
 */
#include <linux/console.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/notifier.h>
#include <linux/pm.h>
#include <linux/reboot.h>
#include <linux/spinlock.h>
#include <linux/string.h>

#define ESS_HDR_PADDR		0x46600000UL
#define ESS_HDR_SIZE		0x1000
#define ESS_OFF_LAST_LOGBUF	0x200
#define LOG_PADDR		0x46800000UL
#define LOG_SIZE		0x200000UL
#define LKMSG_MAGIC		0x0000000a6c6c7546ULL

#define PMU_PADDR		0x11C80000UL
#define PMU_SIZE		0x4000
#define PMU_SWRESET		0x0400
#define PMU_INFORM2		0x0808
#define PMU_INFORM3		0x080C
#define PMU_PS_HOLD_CONTROL	0x330C

#define SEC_POWER_RESET			0x12345678
#define SEC_RESET_REASON_PREFIX		0x12345670
#define SEC_RESET_REASON_UNKNOWN	(SEC_RESET_REASON_PREFIX | 0x0)
#define SEC_RESET_REASON_DOWNLOAD	(SEC_RESET_REASON_PREFIX | 0x1)
#define SEC_RESET_REASON_RECOVERY	(SEC_RESET_REASON_PREFIX | 0x4)
#define SEC_RESET_REASON_BOOTLOADER	(SEC_RESET_REASON_PREFIX | 0xd)

static void __iomem *ess_hdr;
static u8 __iomem *log_buf;
static size_t log_pos;
static void __iomem *pmu;
static DEFINE_RAW_SPINLOCK(j3_log_lock);

/* While bringing up, every reset should end in TWRP. */
static bool j3_reset_to_recovery = true;

static void j3_log_write(struct console *con, const char *s, unsigned int n)
{
	unsigned long flags;

	if (!log_buf)
		return;
	raw_spin_lock_irqsave(&j3_log_lock, flags);
	while (n) {
		size_t room = LOG_SIZE - 8 - log_pos;	/* keep the magic slot free */
		size_t chunk = min_t(size_t, n, room);

		memcpy_toio(log_buf + log_pos, s, chunk);
		log_pos += chunk;
		s += chunk;
		n -= chunk;
		if (log_pos >= LOG_SIZE - 8) {
			writeq_relaxed(LKMSG_MAGIC, log_buf + LOG_SIZE - 8);
			log_pos = 0;
		}
	}
	writel_relaxed((u32)(LOG_PADDR + log_pos), ess_hdr + ESS_OFF_LAST_LOGBUF);
	wmb();
	raw_spin_unlock_irqrestore(&j3_log_lock, flags);
}

static struct console j3_log_console = {
	.name	= "j3log",
	.write	= j3_log_write,
	.flags	= CON_PRINTBUFFER | CON_ENABLED | CON_ANYTIME,
	.index	= -1,
};

static void j3_set_reason(u32 reason)
{
	if (!pmu)
		return;
	writel(SEC_POWER_RESET, pmu + PMU_INFORM2);
	writel(reason, pmu + PMU_INFORM3);
}

static int j3_restart(struct notifier_block *nb, unsigned long mode, void *cmd)
{
	u32 reason = SEC_RESET_REASON_UNKNOWN;

	if (cmd && !strcmp(cmd, "recovery"))
		reason = SEC_RESET_REASON_RECOVERY;
	else if (cmd && !strcmp(cmd, "download"))
		reason = SEC_RESET_REASON_DOWNLOAD;
	else if (cmd && !strcmp(cmd, "bootloader"))
		reason = SEC_RESET_REASON_BOOTLOADER;
	if (j3_reset_to_recovery && reason == SEC_RESET_REASON_UNKNOWN)
		reason = SEC_RESET_REASON_RECOVERY;

	pr_emerg("j3-bringup: restart (%s), reason 0x%x\n", cmd ? (char *)cmd : "none", reason);
	j3_set_reason(reason);
	wmb();
	writel(0x1, pmu + PMU_SWRESET);
	return NOTIFY_DONE;
}

static struct notifier_block j3_restart_nb = {
	.notifier_call	= j3_restart,
	.priority	= 192,	/* above PSCI (v0.1 here has no SYSTEM_RESET anyway) */
};

/*
 * Runs before every other panic notifier (Samsung sec_debug / debug-snapshot would pick
 * upload mode). printk has already copied the panic message into the ring by now.
 */
static int j3_panic(struct notifier_block *nb, unsigned long ev, void *msg)
{
	pr_emerg("j3-bringup: panic -> reset into recovery\n");
	mdelay(200);
	j3_restart(NULL, 0, "recovery");
	return NOTIFY_DONE;
}

static struct notifier_block j3_panic_nb = {
	.notifier_call	= j3_panic,
	.priority	= INT_MAX,
};

static void j3_power_off(void)
{
	pr_emerg("j3-bringup: power off (PS_HOLD low)\n");
	writel(readl(pmu + PMU_PS_HOLD_CONTROL) & 0xFFFFFEFF, pmu + PMU_PS_HOLD_CONTROL);
}

static int __init j3_bringup_init(void)
{
	ess_hdr = ioremap(ESS_HDR_PADDR, ESS_HDR_SIZE);
	log_buf = (u8 __iomem *)ioremap_wc(LOG_PADDR, LOG_SIZE);
	if (ess_hdr && log_buf) {
		/* start a fresh last_kmsg: no wrap magic, write pointer at the start */
		writeq_relaxed(0, log_buf + LOG_SIZE - 8);
		log_pos = 0;
		register_console(&j3_log_console);
	}

	pmu = ioremap(PMU_PADDR, PMU_SIZE);
	if (pmu) {
		j3_set_reason(SEC_RESET_REASON_RECOVERY);
		register_restart_handler(&j3_restart_nb);
		atomic_notifier_chain_register(&panic_notifier_list, &j3_panic_nb);
		if (!pm_power_off)
			pm_power_off = j3_power_off;
	}
	pr_info("j3-bringup: last_kmsg ring %s, PMU %s, resets go to recovery\n",
		log_buf ? "on" : "FAILED", pmu ? "on" : "FAILED");
	return 0;
}
early_initcall(j3_bringup_init);
