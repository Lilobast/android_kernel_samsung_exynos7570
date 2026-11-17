/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Linux 4.19 shim for the Exynos 7570 DSIM CAL (dsim_reg_7570.c, imported
 * unchanged from the Samsung 3.18 decon_7570 fbdev driver): provides what the
 * CAL used from the old dsim.h (register accessors, log macros). The DRM
 * driver (exynos7570_drm_dsim.c) owns the device and sets the base address.
 */
#ifndef __EXYNOS7570_DSIM_SHIM_H__
#define __EXYNOS7570_DSIM_SHIM_H__

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/types.h>
#include <video/mipi_display.h>

#include "regs-dsim.h"
#include "dsim_common.h"

#define dsim_err(fmt, ...)	pr_err("dsim7570: " fmt, ##__VA_ARGS__)
#define dsim_info(fmt, ...)	pr_info("dsim7570: " fmt, ##__VA_ARGS__)
#define dsim_dbg(fmt, ...)	pr_debug("dsim7570: " fmt, ##__VA_ARGS__)

/* one DSIM on the 7570; the CAL addresses it as id 0 */
extern void __iomem *exynos7570_dsim_regs[1];

static inline u32 dsim_read(u32 id, u32 reg_id)
{
	return readl(exynos7570_dsim_regs[id] + reg_id);
}

static inline u32 dsim_read_mask(u32 id, u32 reg_id, u32 mask)
{
	return dsim_read(id, reg_id) & mask;
}

static inline void dsim_write(u32 id, u32 reg_id, u32 val)
{
	writel(val, exynos7570_dsim_regs[id] + reg_id);
}

static inline void dsim_write_mask(u32 id, u32 reg_id, u32 val, u32 mask)
{
	u32 old = dsim_read(id, reg_id);

	writel((val & mask) | (old & ~mask), exynos7570_dsim_regs[id] + reg_id);
}

/* CAL functions not declared in dsim_common.h */
void dsim_reg_start(u32 id, struct dsim_clks *clks, u32 lanes);
void dsim_reg_stop(u32 id, u32 lanes);
void dsim_reg_wr_tx_header(u32 id, u32 data_id, u32 data0, u32 data1);
void dsim_reg_wr_tx_payload(u32 id, u32 payload);
void dsim_reg_set_fifo_ctrl(u32 id, u32 cfg);
void dsim_reg_set_standby(u32 id, u32 en);

#endif
