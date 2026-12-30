// SPDX-License-Identifier: GPL-2.0
/*
 * Galaxy J3 2017: give the 92 MB that are set aside for the modem to Linux when the modem is not used in this boot.
 * The device tree reserves the area without "no-map" (compatible "j3,modem-ram"), so it has page structs but nobody gets its pages.
 * They are released only when all of this is true: no j3_modem=1 on the command line, the firmware says the modem has no power
 * (same read as the stock pmu-cp.c), and a write/read test of every page passes. Otherwise the area stays reserved.
 */
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/sched.h>
#include <linux/smc.h>
#include <linux/string.h>
#include <asm/cacheflush.h>
#include <asm/setup.h>
#include <soc/samsung/exynos-pmu.h>

#define J3_SMC_CP	0x82000700
#define J3_SMC_READ	0x3
#define J3_CP_CTRL_NS	1
#define J3_CP_PWRON	BIT(1)

/* 0 and the register, or an error; the firmware returns 16 bits per call, with 0 in the low half when it worked */
static int j3_cp_ctrl(u32 *v)
{
	u32 lo = exynos_smc(J3_SMC_CP, J3_SMC_READ, 0, J3_CP_CTRL_NS);
	u32 hi = exynos_smc(J3_SMC_CP, J3_SMC_READ, 1, J3_CP_CTRL_NS);

	if ((lo & 0xffff) || (hi & 0xffff)) {
		pr_err("j3-modemram: firmware answers %#x %#x\n", lo, hi);
		return -EIO;
	}
	*v = (hi & 0xffff0000) | (lo >> 16);
	return 0;
}

static bool __init j3_ram_ok(unsigned long va, unsigned long end)
{
	unsigned long p, i;

	for (p = va; p < end; p += PAGE_SIZE) {
		for (i = 0; i < PAGE_SIZE; i += 64)
			*(volatile u64 *)(p + i) = ~(u64)(p + i);
		if (!(p & (SZ_4M - 1)))
			cond_resched();
	}
	__flush_dcache_area((void *)va, end - va);	/* read back from the memory, not from the cache */
	for (p = va; p < end; p += PAGE_SIZE) {
		for (i = 0; i < PAGE_SIZE; i += 64)
			if (*(volatile u64 *)(p + i) != ~(u64)(p + i))
				return false;
		clear_page((void *)p);
		if (!(p & (SZ_4M - 1)))
			cond_resched();
	}
	return true;
}

static int __init j3_modemram_init(void)
{
	struct device_node *n = of_find_compatible_node(NULL, NULL, "j3,modem-ram");
	struct resource r;
	unsigned long pfn, a, b;
	u32 ctrl = 0;
	int ret;

	if (!n)
		return 0;
	ret = of_address_to_resource(n, 0, &r);
	of_node_put(n);
	if (ret)
		return 0;
	if (strstr(boot_command_line, "j3_modem=1") || strstr(saved_command_line, "j3_modem=1")) {
		pr_notice("j3-modemram: modem in use, area stays reserved\n");
		return 0;
	}
	ret = j3_cp_ctrl(&ctrl);
	if (ret || (ctrl & J3_CP_PWRON)) {
		pr_err("j3-modemram: modem state %d, control %#x: area stays reserved\n", ret, ctrl);
		return 0;
	}
	a = PFN_UP(r.start);
	b = PFN_DOWN(r.end + 1);
	for (pfn = a; pfn < b; pfn++)
		if (!pfn_valid(pfn) || !PageReserved(pfn_to_page(pfn)) || page_count(pfn_to_page(pfn)) != 1) {
			pr_err("j3-modemram: page %#lx is not ours, area stays reserved\n", pfn);
			return 0;
		}
	pr_err("j3-modemram: modem off (control %#x), testing %lu MB at %pa\n", ctrl, (b - a) >> (20 - PAGE_SHIFT), &r.start);
	if (!j3_ram_ok((unsigned long)pfn_to_kaddr(a), (unsigned long)pfn_to_kaddr(b))) {
		pr_err("j3-modemram: memory test failed, area stays reserved\n");
		return 0;
	}
	for (pfn = a; pfn < b; pfn++)
		free_reserved_page(pfn_to_page(pfn));
	pr_err("j3-modemram: %lu MB more for Android\n", (b - a) >> (20 - PAGE_SHIFT));
	return 0;
}
late_initcall(j3_modemram_init);
