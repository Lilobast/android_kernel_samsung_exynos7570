/* SPDX-License-Identifier: GPL-2.0 */
/*
 * 3.18 exynos-snapshot (linux/exynos-ss.h) and trace/events/exynos.h hooks used by pwrcal.
 * 4.19 has debug-snapshot instead; for the 7570 port these logging hooks are no-ops.
 */
#ifndef __PWRCAL_SS_COMPAT_H__
#define __PWRCAL_SS_COMPAT_H__

#define ESS_FLAG_IN	1
#define ESS_FLAG_ON	2
#define ESS_FLAG_OUT	3

#define exynos_ss_clk(clk, name, flag)		do { } while (0)
#define exynos_ss_printk(fmt, ...)		do { } while (0)
#define trace_exynos_clk_in(vclk, func)		do { } while (0)
#define trace_exynos_clk_on(vclk, func)		do { } while (0)
#define trace_exynos_clk_out(vclk, func)	do { } while (0)

#endif
