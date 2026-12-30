// SPDX-License-Identifier: GPL-2.0
/*
 * Galaxy J3 2017 (Exynos 7570) bring-up helper for the 4.19 port.
 *
 * There is no UART on this phone, so while the 4.19 kernel is brought up:
 *  - the kernel log is copied into the Samsung "exynos-snapshot" log_kernel ring
 *    (layout taken from the 3.18 exynos-ss driver), which the 3.18 kernel of TWRP
 *    shows as /proc/last_kmsg after the next reboot:
 *      head.S       writes "J3:head\n" with the MMU off (first instructions),
 *      earlycon     "earlycon=j3ram" logs from setup_arch on (first 256 KiB of the ring),
 *      j3log        the full 2 MiB ring from early_initcall on;
 *  - the reboot reason is set to "recovery" as early as possible, so a panic, a
 *    restart or a watchdog reset lands in TWRP instead of boot-looping;
 *  - a restart handler (PMU SWRESET) and a power-off handler (PS_HOLD low) are
 *    provided until the real exynos reboot driver is ported.
 *
 * Addresses come from the bootloader command line (ess_setup=0x46600000) and the
 * 3.18 driver: header at ess_setup, log_kernel ring at ess_setup + 2 MiB (2 MiB),
 * u32 physical write pointer at header + 0x200, magic at the ring end on wrap.
 */
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/console.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/notifier.h>
#include <linux/pm.h>
#include <linux/reboot.h>
#include <linux/serial_core.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/timer.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/workqueue.h>
#include <linux/moduleparam.h>
#include <asm/cacheflush.h>
#include <asm/early_ioremap.h>

#define ESS_HDR_PADDR		0x46600000UL
#define ESS_HDR_SIZE		0x1000
#define ESS_OFF_LAST_LOGBUF	0x200
#define LOG_PADDR		0x46800000UL
#define LOG_SIZE		0x200000UL
#define EARLY_LOG_SIZE		SZ_256K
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

static void __init j3_usbpll_enable(void);

static void __iomem *ess_hdr;
static u8 __iomem *log_buf;
static size_t log_pos;		/* shared by earlycon and j3log: one continuous text */
static void __iomem *pmu;
static DEFINE_RAW_SPINLOCK(j3_log_lock);

/* While bringing up, every reset should end in TWRP. */
static bool j3_reset_to_recovery = true;

/*
 * Progress marker with the MMU on, before the fixmap exists: head.S identity-maps the ring
 * (cacheable), so write through VA == PA and clean the lines to DRAM. Only valid until
 * cpu_uninstall_idmap() in setup_arch().
 */
void __init j3_phys_mark(const char *s)
{
	volatile u32 *ptr = (volatile u32 *)(ESS_HDR_PADDR + ESS_OFF_LAST_LOGBUF);
	size_t n = strlen(s), i;
	u32 p = *ptr;
	u8 *dst;

	if (p < LOG_PADDR || p + n + 1 > LOG_PADDR + SZ_4K)
		return;
	dst = (u8 *)(unsigned long)p;
	for (i = 0; i < n; i++)
		dst[i] = s[i];
	dst[n] = '\n';
	*ptr = p + n + 1;
	__flush_dcache_area(dst, n + 1);
	__flush_dcache_area((void *)ptr, sizeof(*ptr));
	dsb(sy);
}

/*
 * Progress marker for setup_arch() before any console exists (needs early_ioremap_init()).
 * Appends "<s>\n" at the ring write pointer left by head.S.
 */
void __init j3_early_mark(const char *s)
{
	void __iomem *hdr;
	u8 __iomem *pg;
	size_t n = strlen(s), off, i;
	u32 p;

	hdr = early_ioremap(ESS_HDR_PADDR, ESS_HDR_SIZE);
	if (!hdr)
		return;
	p = readl_relaxed(hdr + ESS_OFF_LAST_LOGBUF);
	if (p >= LOG_PADDR && p + n + 1 <= LOG_PADDR + SZ_4K) {
		pg = early_ioremap(p & PAGE_MASK, 2 * PAGE_SIZE);
		if (pg) {
			off = p & ~PAGE_MASK;
			for (i = 0; i < n; i++)
				writeb_relaxed(s[i], pg + off + i);
			writeb_relaxed('\n', pg + off + n);
			writel_relaxed(p + n + 1, hdr + ESS_OFF_LAST_LOGBUF);
			dsb(sy);
			early_iounmap(pg, 2 * PAGE_SIZE);
		}
	}
	early_iounmap(hdr, ESS_HDR_SIZE);
}

/* ---- earlycon: from setup_arch (parse_early_param) until early_initcall ---- */
static void __iomem *early_hdr;
static u8 __iomem *early_log;
static struct console *early_con;

static void j3_early_write(struct console *con, const char *s, unsigned int n)
{
	while (n-- && log_pos < EARLY_LOG_SIZE)
		writeb_relaxed(*s++, early_log + log_pos++);
	writel_relaxed((u32)(LOG_PADDR + log_pos), early_hdr + ESS_OFF_LAST_LOGBUF);
	dsb(sy);
}

static int __init j3_early_setup(struct earlycon_device *dev, const char *opt)
{
	u32 p;

	early_hdr = early_ioremap(ESS_HDR_PADDR, ESS_HDR_SIZE);
	early_log = early_ioremap(LOG_PADDR, EARLY_LOG_SIZE);
	if (!early_hdr || !early_log)
		return -ENOMEM;
	/* continue after the head.S marker (or start the ring fresh) */
	p = readl_relaxed(early_hdr + ESS_OFF_LAST_LOGBUF);
	log_pos = (p >= LOG_PADDR && p < LOG_PADDR + SZ_4K) ? p - LOG_PADDR : 0;
	dev->con->write = j3_early_write;
	early_con = dev->con;
	return 0;
}
EARLYCON_DECLARE(j3ram, j3_early_setup);

/* ---- j3log: the full ring, from early_initcall on ---- */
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
	.flags	= CON_ENABLED | CON_ANYTIME,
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
	/* bring-up: every restart (also init's reboot,bootloader on fatal errors) goes to TWRP */
	if (j3_reset_to_recovery)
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
	/* the oops may still sit in the printk buffer (console lock held by a stopped CPU) */
	printk_safe_flush_on_panic();
	console_flush_on_panic();
	mdelay(200);
	j3_restart(NULL, 0, "recovery");
	return NOTIFY_DONE;
}

static struct notifier_block j3_panic_nb = {
	.notifier_call	= j3_panic,
	.priority	= INT_MAX,
};

/*
 * Bring-up timeout: userspace may come up and stay up with no way to reach it (no USB yet).
 * After j3_timeout seconds (0 = off), reset into recovery so the log can be collected.
 */
static int j3_timeout = 120;
core_param(j3_timeout, j3_timeout, int, 0644);
static struct timer_list j3_timeout_timer;

static void j3_timeout_restart(struct work_struct *w)
{
	kernel_restart("recovery");
}
static DECLARE_WORK(j3_timeout_work, j3_timeout_restart);

static void j3_timeout_fn(struct timer_list *t)
{
	pr_emerg("j3-bringup: %d s bring-up timeout, resetting into recovery\n", j3_timeout);
	/* through machine_restart: exercises the exynos-reboot 7570 driver (j3_restart is the fallback) */
	schedule_work(&j3_timeout_work);
}

/* /sys/module/j3_bringup/parameters/timer: write N = recovery in N seconds from now, 0 = never; read = seconds left */
static int j3_timer_set(const char *val, const struct kernel_param *kp)
{
	unsigned int n;
	int ret = kstrtouint(val, 0, &n);

	if (ret)
		return ret;
	if (!j3_timeout_timer.function || n > 86400)
		return -EINVAL;
	if (!n) {
		del_timer_sync(&j3_timeout_timer);
	} else {
		j3_timeout = n;
		mod_timer(&j3_timeout_timer, jiffies + n * HZ);
	}
	pr_info("j3-bringup: recovery timer %u s\n", n);
	return 0;
}

static int j3_timer_get(char *buf, const struct kernel_param *kp)
{
	if (!timer_pending(&j3_timeout_timer))
		return sprintf(buf, "0\n");
	return sprintf(buf, "%lu\n", (j3_timeout_timer.expires - jiffies) / HZ);
}

static const struct kernel_param_ops j3_timer_ops = {
	.set = j3_timer_set,
	.get = j3_timer_get,
};
module_param_cb(timer, &j3_timer_ops, NULL, 0644);

static void j3_power_off(void)
{
	pr_emerg("j3-bringup: power off (PS_HOLD low)\n");
	writel(readl(pmu + PMU_PS_HOLD_CONTROL) & 0xFFFFFEFF, pmu + PMU_PS_HOLD_CONTROL);
}

static int __init j3_bringup_init(void)
{
	pmu = ioremap(PMU_PADDR, PMU_SIZE);
	if (pmu) {
		j3_set_reason(SEC_RESET_REASON_RECOVERY);
		register_restart_handler(&j3_restart_nb);
		atomic_notifier_chain_register(&panic_notifier_list, &j3_panic_nb);
		if (!pm_power_off)
			pm_power_off = j3_power_off;
		if (j3_timeout > 0) {
			timer_setup(&j3_timeout_timer, j3_timeout_fn, 0);
			mod_timer(&j3_timeout_timer, jiffies + j3_timeout * HZ);
		}
	}

	ess_hdr = ioremap(ESS_HDR_PADDR, ESS_HDR_SIZE);
	log_buf = (u8 __iomem *)ioremap_wc(LOG_PADDR, LOG_SIZE);
	if (ess_hdr && log_buf) {
		console_lock();		/* no printk may land between the two consoles */
		if (early_con) {
			early_con->flags &= ~CON_ENABLED;	/* log_pos continues in the full ring */
		} else {
			/* no earlycon: start after the head.S marker, replay the whole log */
			u32 p = readl_relaxed(ess_hdr + ESS_OFF_LAST_LOGBUF);

			log_pos = (p >= LOG_PADDR && p < LOG_PADDR + SZ_4K) ? p - LOG_PADDR : 0;
			j3_log_console.flags |= CON_PRINTBUFFER;
		}
		writeq_relaxed(0, log_buf + LOG_SIZE - 8);
		console_unlock();
		register_console(&j3_log_console);
		if (early_con) {
			unregister_console(early_con);
			early_iounmap(early_log, EARLY_LOG_SIZE);
			early_iounmap(early_hdr, ESS_HDR_SIZE);
		}
	}
	j3_usbpll_enable();
	pr_info("j3-bringup: last_kmsg ring %s (earlycon %s), PMU %s, resets go to recovery\n",
		log_buf ? "on" : "FAILED", early_con ? "was on" : "off", pmu ? "on" : "FAILED");
	return 0;
}
/*
 * Bring-up USB reference clock. The USB PHY runs from WPLL_USB_PLL (20 MHz), a PLL inside the WLBT
 * block controlled through CMU_FSYS USBPLL_CON0 (3.18 pwrcal S5E7570-pll.c). With SEL=0 the AP must
 * ask the WLBT firmware (mx140 clk20mhz service, not ported yet); with SEL=1 the AP drives the PLL
 * itself: FREF_SEL (0 = 26 MHz TCXO), EN, then AFC_START. Take AP control until the SCSC/pwrcal
 * drivers do this properly.
 */
#define USBPLL_CON0_PADDR	0x13731000UL	/* CMU_FSYS_BASE 0x13730000 + 0x1000 */
#define USBPLL_WPLL_SEL		BIT(0)
#define USBPLL_WPLL_EN		BIT(1)
#define USBPLL_WPLL_AFC_START	BIT(2)
#define USBPLL_WPLL_FREF_SEL	BIT(3)

static void __init j3_usbpll_enable(void)
{
	void __iomem *con = ioremap(USBPLL_CON0_PADDR, 8);

	if (!con)
		return;
	/*
	 * CON1 is the WPLL handle (pwrcal AP2WLBT_USBPLL_*): S-Boot leaves 0x7 = WPLL_SEL (AP owns
	 * it) | WPLL_EN | AFC_START, i.e. the 20 MHz USB PHY reference runs. pwrcal's AP branch sees
	 * WPLL_EN and keeps it. Nothing to do until the SCSC mx140 driver claims it for WLBT.
	 */
	pr_info("j3-bringup: USBPLL_CON0=0x%08x CON1=0x%08x (S-Boot, left as is)\n",
		readl(con), readl(con + 4));
	iounmap(con);
}

/*
 * Bring-up USB: the SM5504 MUIC driver that reports VBUS on the J3 is not ported yet, so tell the
 * DWC3 glue that a cable is present (the phone is always tested on USB).
 */
int dwc3_exynos_vbus_event(struct device *dev, bool vbus_active);

/* J3 vbus-follow: see work/phase5/vbus-follow.py */
#include <linux/muic/common/muic.h>
#include <linux/muic/common/muic_notifier.h>
static bool j3_vbus_follow = true;
module_param_named(vbus_follow, j3_vbus_follow, bool, 0644);
static int j3_cable = -1;	/* -1 unknown, 0 detached, 1 attached (last MUIC state) */
module_param_named(cable, j3_cable, int, 0444);
static struct notifier_block j3_muic_nb;

static void j3_vbus_set(bool on)
{
	struct device_node *np = of_find_compatible_node(NULL, NULL, "samsung,exynos-dwusb");
	struct platform_device *pdev = np ? of_find_device_by_node(np) : NULL;

	if (pdev)
		dwc3_exynos_vbus_event(&pdev->dev, on);
	pr_info("j3-bringup: vbus-follow: VBUS %s\n", on ? "on" : "off");
	of_node_put(np);
}

/* The controller sometimes fails to start on attach ("failed to enable ep0out", run/stop -110, seen 2026-12-26): USB then stayed dead until the next replug */
extern int j3_dwc3_start_err;
static int j3_usb_test_err;	/* test: number of starts to treat as failed */
module_param_named(usb_test_err, j3_usb_test_err, int, 0644);
static int j3_usb_retries;	/* retries done since the start of the kernel */
module_param_named(usb_retries, j3_usb_retries, int, 0444);
static int j3_usb_try;
static void j3_usb_check_fn(struct work_struct *w);
static DECLARE_DELAYED_WORK(j3_usb_check, j3_usb_check_fn);

static void j3_usb_check_fn(struct work_struct *w)
{
	int err = j3_dwc3_start_err;

	if (j3_usb_test_err > 0) {
		j3_usb_test_err--;
		err = -1;
	}
	if (!err || !j3_vbus_follow || j3_cable != 1)
		return;
	if (++j3_usb_try > 5) {
		pr_err("j3-bringup: USB start failed %d, giving up\n", err);
		return;
	}
	j3_usb_retries++;
	pr_warn("j3-bringup: USB start failed %d, retry %d\n", err, j3_usb_try);
	j3_vbus_set(false);
	msleep(700);
	if (j3_cable == 1)
		j3_vbus_set(true);
	schedule_delayed_work(&j3_usb_check, 2 * HZ);
}

static void j3_vbus_work_fn(struct work_struct *w)
{
	if (!j3_vbus_follow || j3_cable < 0)
		return;
	j3_vbus_set(j3_cable == 1);
	if (j3_cable == 1) {
		j3_usb_try = 0;
		mod_delayed_work(system_wq, &j3_usb_check, 2 * HZ);
	}
}
static DECLARE_DELAYED_WORK(j3_vbus_work, j3_vbus_work_fn);

static int j3_muic_notify(struct notifier_block *nb, unsigned long cmd, void *data)
{
	muic_attached_dev_t dev = data ? *(muic_attached_dev_t *)data : ATTACHED_DEV_NONE_MUIC;

	if (cmd == MUIC_NOTIFY_CMD_ATTACH || cmd == MUIC_NOTIFY_CMD_LOGICALLY_ATTACH) {
		j3_cable = 1;
		mod_delayed_work(system_wq, &j3_vbus_work, 0);
	} else if (cmd == MUIC_NOTIFY_CMD_DETACH || cmd == MUIC_NOTIFY_CMD_LOGICALLY_DETACH) {
		j3_cable = 0;
		/* debounce: a re-attach within 1 s cancels the off */
		mod_delayed_work(system_wq, &j3_vbus_work, HZ);
	}
	pr_info("j3-bringup: vbus-follow: muic cmd %lu dev %d\n", cmd, (int)dev);
	return 0;
}

/* 20 s after boot: if no cable, undo the boot kick (it holds the dwc3-otg wakelock = no suspend) */
static void j3_vbus_boot_fn(struct work_struct *w)
{
	pr_info("j3-bringup: vbus-follow: boot check, cable %d\n", j3_cable);
	if (j3_vbus_follow && j3_cable == 0)
		mod_delayed_work(system_wq, &j3_vbus_work, 0);
}
static DECLARE_DELAYED_WORK(j3_vbus_boot, j3_vbus_boot_fn);

static void j3_usb_kick_fn(struct work_struct *w)
{
	struct device_node *np = of_find_compatible_node(NULL, NULL, "samsung,exynos-dwusb");
	struct platform_device *pdev = np ? of_find_device_by_node(np) : NULL;
	int ret = -ENODEV;

	if (pdev)
		ret = dwc3_exynos_vbus_event(&pdev->dev, true);
	pr_info("j3-bringup: USB VBUS kick on %s: %d\n", np ? np->full_name : "(no dwusb node)", ret);
	of_node_put(np);
}
static DECLARE_DELAYED_WORK(j3_usb_kick, j3_usb_kick_fn);

/* Software cable re-plug of the gadget, after the USB PHY reference moved between AP and WLBT (SCSC mx140_clk) */
static void j3_usb_replug_fn(struct work_struct *w)
{
	struct device_node *np = of_find_compatible_node(NULL, NULL, "samsung,exynos-dwusb");
	struct platform_device *pdev = np ? of_find_device_by_node(np) : NULL;

	if (pdev && !(j3_vbus_follow && j3_cable == 0)) {
		dwc3_exynos_vbus_event(&pdev->dev, false);
		msleep(500);
		dwc3_exynos_vbus_event(&pdev->dev, true);
	}
	pr_info("j3-bringup: USB re-plug after the 20 MHz reference change\n");
	of_node_put(np);
}
static DECLARE_WORK(j3_usb_replug_work, j3_usb_replug_fn);

void j3_usb_replug(void)
{
	schedule_work(&j3_usb_replug_work);
}
EXPORT_SYMBOL(j3_usb_replug);

static int j3_replug_set(const char *val, const struct kernel_param *kp)
{
	pr_err("j3-bringup: re-plug from sysfs\n");
	j3_usb_replug();
	return 0;
}
static const struct kernel_param_ops j3_replug_ops = { .set = j3_replug_set };
module_param_cb(replug, &j3_replug_ops, NULL, 0200);

/* Bring-up: what the 7570 clock driver (pwrcal) reports for the clocks being moved off stand-ins */
static void j3_dump_clocks(void)
{
	static const char * const names[] = {
		"fin_pll", "gate_fsys_mmc0", "gate_fsys_sclk_mmc0", "gate_mif_mmc0", "sclk_mmc0",
		"gate_fsys_mmc2", "sclk_mmc2", "gate_fsys_usb20drd", "p1_wpll_usb_pll",
		"umux_fsys_clkphy_fsys_usb20drd_phyclock_user", "sclk_usb20drd_refclk",
		"gate_peri_uart_debug", "sclk_uart_debug", "gate_peri_mct",
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		struct clk *c = __clk_lookup(names[i]);

		if (!c) {
			pr_info("j3-bringup: clk %-46s (not registered)\n", names[i]);
			continue;
		}
		pr_info("j3-bringup: clk %-46s rate %lu en %d\n", names[i], clk_get_rate(c),
			__clk_is_enabled(c));
	}
}

static int __init j3_usb_kick_init(void)
{
	j3_dump_clocks();
	if (IS_ENABLED(CONFIG_USB_DWC3_EXYNOS)) {
		schedule_delayed_work(&j3_usb_kick, 2 * HZ);
		muic_notifier_register(&j3_muic_nb, j3_muic_notify, MUIC_NOTIFY_DEV_USB);
		schedule_delayed_work(&j3_vbus_boot, 20 * HZ);
	}
	return 0;
}
late_initcall_sync(j3_usb_kick_init);

/* console_initcall: runs in console_init(), before every early_initcall (ioremap works by then) */
console_initcall(j3_bringup_init);
