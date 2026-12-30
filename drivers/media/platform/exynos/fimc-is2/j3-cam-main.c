// SPDX-License-Identifier: GPL-2.0
/*
 * Switch of the fimc-is2 port: without j3_camera=1 on the kernel command line no driver of this folder is registered,
 * and the camera nodes of the device tree (marked "j3,camera", status "disabled") stay disabled, so no power domain,
 * clock, regulator, pin or i2c controller of the camera is touched.
 */
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/spinlock.h>

bool j3_camera_enabled __ro_after_init;

/*
 * J3 guard: a register access to the camera block without power or clock never ends and takes the CPU with it. The
 * power controller and the MIF clock unit are always on, so they are asked first.
 */
#define J3_PMU			0x11C80000
#define PMU_ISP_STATUS		0x4044
#define PMU_MFCMSCL_STATUS	0x4064		/* parent domain */
#define J3_CMU_MIF		0x10460000
#define MIF_MUX_ISP_VRA		0x022C
#define MIF_MUX_ISP_CAM		0x0230
#define MIF_MUX_ISP_SENSOR0	0x0280
#define MIF_ENABLE_ISP_CAM	0x0838
#define MIF_MUXGATE		BIT(21)
#define MIF_MUX_SEL		BIT(12)
#define MIF_PLL_CON0(n)		(0x0100 + (n) * 0x20)	/* SHARED0, SHARED1 */
#define MIF_PLL_MUX(n)		(0x0200 + (n) * 4)	/* 0: oscillator, 1: PLL */
#define PLL_ON			(BIT(31) | BIT(29))	/* enabled, stable */

static void __iomem *j3_pmu, *j3_mif;
static DEFINE_SPINLOCK(j3_mif_lock);

static bool j3is_power_state(const char *who, bool show)
{
	u32 isp, up, mux, gate, pll;
	bool ok;

	if (!j3_pmu || !j3_mif)
		return false;
	isp = readl(j3_pmu + PMU_ISP_STATUS);
	up = readl(j3_pmu + PMU_MFCMSCL_STATUS);
	mux = readl(j3_mif + MIF_MUX_ISP_CAM);
	gate = readl(j3_mif + MIF_ENABLE_ISP_CAM);
	/* the PLL behind the clock: another driver could have stopped it */
	pll = readl(j3_mif + MIF_PLL_CON0(!!(mux & MIF_MUX_SEL)));
	if (!(readl(j3_mif + MIF_PLL_MUX(!!(mux & MIF_MUX_SEL))) & MIF_MUX_SEL))
		pll |= PLL_ON;
	ok = (isp & 0xF) == 0xF && (up & 0xF) == 0xF && (mux & MIF_MUXGATE) && (gate & 1) && (pll & PLL_ON) == PLL_ON;
	if (show || !ok)
		pr_info("j3cam: %s: isp %x, mfcmscl %x, mif mux %08x, gate %x, pll %08x: %s\n", who, isp, up, mux, gate, pll,
			ok ? "ok" : "NOT READY");
	return ok;
}

bool j3is_power_ok(const char *who)
{
	return j3is_power_state(who, false);
}

/* before the first access of an open; the domain is on (runtime PM), its clock gates may not be */
int j3is_power_prepare(void)
{
	static const u16 mux[] = { MIF_MUX_ISP_VRA, MIF_MUX_ISP_CAM, MIF_MUX_ISP_SENSOR0 };
	unsigned long flags;
	int i;

	if (!j3_pmu)
		j3_pmu = ioremap(J3_PMU, SZ_32K);
	if (!j3_mif)
		j3_mif = ioremap(J3_CMU_MIF, SZ_4K);
	if (!j3_pmu || !j3_mif)
		return -ENOMEM;
	/*
	 * The power-on sequence of the domain opens these gates. The boot loader left the domain on, so the sequence has
	 * not run on this kernel: do that part of it here.
	 */
	spin_lock_irqsave(&j3_mif_lock, flags);
	for (i = 0; i < ARRAY_SIZE(mux); i++) {
		u32 val = readl(j3_mif + mux[i]);

		if (!(val & MIF_MUXGATE)) {
			pr_info("j3cam: clock gate %03x was closed (%08x)\n", mux[i], val);
			writel(val | MIF_MUXGATE, j3_mif + mux[i]);
			val = readl(j3_mif + mux[i]);
		}
	}
	spin_unlock_irqrestore(&j3_mif_lock, flags);
	return j3is_power_state("prepare", true) ? 0 : -EIO;
}

static int __init j3_camera_setup(char *str)
{
	if (str && kstrtobool(str, &j3_camera_enabled))
		pr_warn("j3_camera: bad value %s\n", str);
	return 0;
}
early_param("j3_camera", j3_camera_setup);

static int __init j3_camera_enable_nodes(void)
{
	struct device_node *np;
	int n = 0;

	if (!j3_camera_enabled)
		return 0;

	for_each_node_with_property(np, "j3,camera") {
		struct property *prop = kzalloc(sizeof(*prop), GFP_KERNEL);

		if (!prop)
			return -ENOMEM;
		prop->name = kstrdup("status", GFP_KERNEL);
		prop->value = kstrdup("okay", GFP_KERNEL);
		prop->length = sizeof("okay");
		if (!prop->name || !prop->value || of_update_property(np, prop))
			pr_err("j3_camera: cannot enable %pOF\n", np);
		else
			n++;
	}
	pr_info("j3_camera: on, %d device tree nodes enabled\n", n);
	return 0;
}
/* before the power domains (core/postcore) and of_platform_populate (arch_initcall_sync) */
core_initcall(j3_camera_enable_nodes);
