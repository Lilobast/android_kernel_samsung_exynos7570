// SPDX-License-Identifier: GPL-2.0
/*
 * cal-if API entry points that 4.19 drivers call but the 3.18 pwrcal (Exynos 7570) does not
 * provide. Filled in as the J3 4.19 port needs them.
 */
#include <linux/kernel.h>
#include <soc/samsung/cal-if.h>

/* dw_mmc-exynos: MMC PLL spread-spectrum (Exynos 850); the 7570 has no such PLL control */
int cal_pll_mmc_check(void)
{
	return 0;
}

int cal_pll_mmc_set_ssc(unsigned int mfr, unsigned int mrr, unsigned int ssc_on)
{
	return 0;
}

/* sec_debug: Exynos 850 chip-id fields (ASB version, product line), not on the 7570 */
int id_get_asb_ver(void)
{
	return 0;
}

int id_get_product_line(void)
{
	return 0;
}
