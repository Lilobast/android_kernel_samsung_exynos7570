// SPDX-License-Identifier: GPL-2.0
/*
 * Exynos 7570 MIPI-DSI master (DSIM) for Exynos DRM.
 *
 * Stage D2 of the j3y17lte display port: DSI host + encoder/connector, with
 * the register-level CAL imported unchanged from the Samsung 3.18 fbdev
 * driver (exynos7570-dsim/dsim_reg_7570.c). The panel is a drm_panel on this
 * host (panel-samsung-td4100-j3y17.c).
 *
 * Boot: S-Boot leaves DSIM + panel running in video mode; the link is adopted
 * as it is (no re-init) and the first DRM enable is a no-op.
 * Power sequences follow 3.18 decon_core/dsim_drv (video mode):
 *   off: panel display-off/sleep-in -> DECON per-frame stop -> DSIM stop,
 *        D-PHY reset + isolation -> panel rails off
 *   on:  panel rails + ISL98611 -> D-PHY, PLL, lanes LP-11, DSIM init ->
 *        panel reset + init table (the first command starts the HS clock)
 *        -> sleep-out -> DECON start, 40 ms -> display-on -> brightness
 *
 * Bring-up knobs (kernel command line):
 *   j3_dsim_full_off=0   screen off = panel sleep only, link and DECON stay up
 *   j3_dsim_selftest=N   N automatic fbdev blank/unblank cycles 5 s after
 *                        boot (alternating sleep-only / full power-off), with
 *                        register dumps in the kernel log
 */
#include <drm/drmP.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_crtc_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_panel.h>

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/console.h>
#include <linux/fb.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#include "exynos_drm_drv.h"
#include "exynos_drm_crtc.h"
#include "exynos7570-dsim/dsim.h"

#define DSIM7570_CMD_TIMEOUT_US		50000	/* 3 frames: video-mode commands go in blanking */
#define DSIM7570_PHY_ISO_BYPASS		BIT(0)

void __iomem *exynos7570_dsim_regs[1];

static bool dsim7570_full_off = true;
static int dsim7570_selftest;

static int __init dsim7570_setup_full_off(char *s)
{
	return kstrtobool(s, &dsim7570_full_off) ? 0 : 1;
}
__setup("j3_dsim_full_off=", dsim7570_setup_full_off);

static int __init dsim7570_setup_selftest(char *s)
{
	return kstrtoint(s, 0, &dsim7570_selftest) ? 0 : 1;
}
__setup("j3_dsim_selftest=", dsim7570_setup_selftest);

struct dsim7570 {
	struct device			*dev;
	struct drm_device		*drm;
	struct drm_encoder		encoder;
	struct drm_connector		connector;
	struct mipi_dsi_host		host;
	struct drm_panel		*panel;
	struct mutex			lock;	/* link state vs. transfers */

	void __iomem			*regs;
	void __iomem			*phy_con;	/* SYSREG_DISPAUD MIPI_PHY_CON */
	struct regmap			*pmu;
	u32				phy_iso;	/* PMU MIPI_PHY isolation offset */
	u32				phy_rst_bit;
	struct clk			*clk[3];

	struct decon_lcd		lcd;
	struct dsim_clks		dclks;
	u32				lanes_cnt;
	u32				lanes;		/* DSIM_LANE_DATA* mask */
	struct drm_display_mode		mode;

	bool				link_on;	/* PLL + lanes up (LP-11 or HS) */
	bool				hs_on;		/* HS clock + video stream */
	bool				decon_on;	/* DECON feeding pixels */
	bool				enabled;
	bool				sleep_only;	/* last off was panel sleep only */

	struct delayed_work		selftest_work;
};

static const char * const dsim7570_clk_names[] = {
	"dsim_pclk", "dphy_escclk", "dphy_byteclk",
};

static inline struct dsim7570 *host_to_dsim(struct mipi_dsi_host *h)
{
	return container_of(h, struct dsim7570, host);
}

static inline struct dsim7570 *encoder_to_dsim(struct drm_encoder *e)
{
	return container_of(e, struct dsim7570, encoder);
}

static inline struct dsim7570 *connector_to_dsim(struct drm_connector *c)
{
	return container_of(c, struct dsim7570, connector);
}

static void dsim7570_dump(struct dsim7570 *ctx, const char *what)
{
	dev_info(ctx->dev,
		 "%s: STATUS %08x DPHY %08x CLKCTRL %08x INTSRC %08x INTMSK %08x FIFOCTRL %08x ESCMODE %08x link %d hs %d\n",
		 what, readl(ctx->regs + 0x4), readl(ctx->regs + DSIM_DPHY_STATUS),
		 readl(ctx->regs + DSIM_CLKCTRL), readl(ctx->regs + DSIM_INTSRC),
		 readl(ctx->regs + DSIM_INTSRC + 4), readl(ctx->regs + DSIM_FIFOCTRL),
		 readl(ctx->regs + DSIM_ESCMODE), ctx->link_on, ctx->hs_on);
}

/* full DSIM register file (0x00-0xfc), for comparing S-Boot's setup with ours */
static void dsim7570_regdump(struct dsim7570 *ctx, const char *what)
{
	int i;

	for (i = 0; i < 0x100; i += 0x20)
		dev_info(ctx->dev, "regs %s %02x: %08x %08x %08x %08x %08x %08x %08x %08x\n",
			 what, i, readl(ctx->regs + i), readl(ctx->regs + i + 4),
			 readl(ctx->regs + i + 8), readl(ctx->regs + i + 12),
			 readl(ctx->regs + i + 16), readl(ctx->regs + i + 20),
			 readl(ctx->regs + i + 24), readl(ctx->regs + i + 28));
	if (ctx->phy_con)
		dev_info(ctx->dev, "regs %s phy_con %08x\n", what, readl(ctx->phy_con));
}

/* D-PHY (M4S4) power, as phy-exynos-mipi.c in 3.18: isolation in the PMU, reset in SYSREG */
static void dsim7570_phy_power(struct dsim7570 *ctx, bool on)
{
	u32 v;

	if (!ctx->pmu || !ctx->phy_con)
		return;

	if (on) {
		regmap_update_bits(ctx->pmu, ctx->phy_iso, DSIM7570_PHY_ISO_BYPASS,
				   DSIM7570_PHY_ISO_BYPASS);
		v = readl(ctx->phy_con) & ~BIT(ctx->phy_rst_bit);
		writel(v, ctx->phy_con);
		writel(v | BIT(ctx->phy_rst_bit), ctx->phy_con);	/* release reset */
	} else {
		v = readl(ctx->phy_con) & ~BIT(ctx->phy_rst_bit);
		writel(v, ctx->phy_con);				/* hold reset */
		regmap_update_bits(ctx->pmu, ctx->phy_iso, DSIM7570_PHY_ISO_BYPASS, 0);
	}
}

/* HS clock + video mode on, DECON not started yet (called with ctx->lock held) */
static void dsim7570_start_hs(struct dsim7570 *ctx)
{
	dsim_reg_start(0, &ctx->dclks, DSIM_LANE_CLOCK | ctx->lanes);
	ctx->hs_on = true;
}

/*
 * DECON output on. As in 3.18 (decon_enable: DSIM enable incl. the panel
 * init + sleep-out, then decon_reg_start, then td4100_displayon_late: 40 ms,
 * DISPLAY_ON): the panel must not see pixels while it comes out of reset and
 * takes its init table, or it does not lock to the stream (random noise).
 */
static void dsim7570_start_video(struct dsim7570 *ctx)
{
	exynos7570_decon_set_output(true);
	ctx->decon_on = true;
}

/* power the link up to LP-11 (3.18 dsim_enable without the panel parts) */
static int dsim7570_link_up(struct dsim7570 *ctx)
{
	int ret;

	dsim7570_phy_power(ctx, true);

	ctx->dclks.hs_clk = ctx->lcd.hs_clk;
	ctx->dclks.esc_clk = ctx->lcd.esc_clk;
	ret = dsim_reg_set_clocks(0, &ctx->dclks, &ctx->lcd.dphy_pms, 1);
	if (ret && ret != -EBUSY) {
		dev_err(ctx->dev, "D-PHY PLL did not lock (%d)\n", ret);
		dsim7570_dump(ctx, "pll");
		return ret;
	}
	ret = dsim_reg_set_lanes(0, DSIM_LANE_CLOCK | ctx->lanes, 1);
	if (ret) {
		dev_err(ctx->dev, "lanes did not reach stop state (%d)\n", ret);
		dsim7570_dump(ctx, "lanes");
		return ret;
	}
	dsim_reg_init(0, &ctx->lcd, ctx->lanes_cnt, &ctx->dclks);
	ctx->link_on = true;
	dev_info(ctx->dev, "link up: hs %u MHz, byte %u MHz, esc %u MHz\n",
		 ctx->dclks.hs_clk, ctx->dclks.byte_clk, ctx->dclks.esc_clk);
	return 0;
}

static void dsim7570_link_down(struct dsim7570 *ctx)
{
	dsim_reg_stop(0, DSIM_LANE_CLOCK | ctx->lanes);
	dsim7570_phy_power(ctx, false);
	ctx->hs_on = false;
	ctx->link_on = false;
}

/* ---- MIPI DSI host ---- */

static int dsim7570_wait_int(struct dsim7570 *ctx, u32 bit)
{
	u32 v;
	int ret;

	ret = readl_poll_timeout(ctx->regs + DSIM_INTSRC, v, v & bit, 20,
				 DSIM7570_CMD_TIMEOUT_US);
	dsim_reg_clear_int(0, bit);
	return ret;
}

static ssize_t dsim7570_host_transfer(struct mipi_dsi_host *host,
				      const struct mipi_dsi_msg *msg)
{
	struct dsim7570 *ctx = host_to_dsim(host);
	struct mipi_dsi_packet pkt;
	size_t i, j;
	int ret;

	if (msg->rx_len)
		return -EOPNOTSUPP;	/* DCS reads: not needed by the panel yet */

	ret = mipi_dsi_create_packet(&pkt, msg);
	if (ret)
		return ret;

	mutex_lock(&ctx->lock);
	if (!ctx->link_on) {
		ret = -EIO;
		goto out;
	}
	if (!ctx->hs_on)
		dsim7570_start_hs(ctx);
	if (!ctx->decon_on && msg->tx_len &&
	    ((const u8 *)msg->tx_buf)[0] == MIPI_DCS_SET_DISPLAY_ON) {
		dsim7570_start_video(ctx);
		msleep(40);
	}

	dsim_reg_clear_int(0, DSIM_INTSRC_SFR_PH_FIFO_EMPTY |
			      DSIM_INTSRC_SFR_PL_FIFO_EMPTY);
	for (i = 0; i < pkt.payload_length; i += 4) {
		u32 word = 0;

		for (j = 0; j < 4 && i + j < pkt.payload_length; j++)
			word |= pkt.payload[i + j] << (8 * j);
		dsim_reg_wr_tx_payload(0, word);
	}
	/* header[3] (ECC) is generated by the DSIM */
	dsim_reg_wr_tx_header(0, pkt.header[0], pkt.header[1], pkt.header[2]);

	if (pkt.payload_length) {
		ret = dsim7570_wait_int(ctx, DSIM_INTSRC_SFR_PL_FIFO_EMPTY);
		if (ret)
			goto timeout;
	}
	ret = dsim7570_wait_int(ctx, DSIM_INTSRC_SFR_PH_FIFO_EMPTY);
	if (ret)
		goto timeout;

	ret = msg->tx_len;
	goto out;

timeout:
	dev_err(ctx->dev, "write timeout: type %02x cmd %02x len %zu\n",
		msg->type, msg->tx_len ? ((const u8 *)msg->tx_buf)[0] : 0,
		msg->tx_len);
	dsim7570_dump(ctx, "timeout");
	dsim_reg_set_fifo_ctrl(0, DSIM_FIFOCTRL_INIT_SFR);
	ret = -ETIMEDOUT;
out:
	mutex_unlock(&ctx->lock);
	return ret;
}

static int dsim7570_host_attach(struct mipi_dsi_host *host,
				struct mipi_dsi_device *device)
{
	struct dsim7570 *ctx = host_to_dsim(host);
	struct drm_panel *panel = of_drm_find_panel(device->dev.of_node);

	if (IS_ERR(panel))
		return PTR_ERR(panel);

	ctx->panel = panel;
	if (ctx->drm)
		drm_panel_attach(panel, &ctx->connector);
	dev_info(ctx->dev, "panel %s attached (%u lanes)\n",
		 dev_name(&device->dev), device->lanes);
	return 0;
}

static int dsim7570_host_detach(struct mipi_dsi_host *host,
				struct mipi_dsi_device *device)
{
	struct dsim7570 *ctx = host_to_dsim(host);

	if (ctx->panel && ctx->drm)
		drm_panel_detach(ctx->panel);
	ctx->panel = NULL;
	return 0;
}

static const struct mipi_dsi_host_ops dsim7570_host_ops = {
	.attach		= dsim7570_host_attach,
	.detach		= dsim7570_host_detach,
	.transfer	= dsim7570_host_transfer,
};

/* ---- encoder ---- */

static void dsim7570_enable(struct drm_encoder *encoder)
{
	struct dsim7570 *ctx = encoder_to_dsim(encoder);
	int ret;

	if (ctx->enabled)
		return;

	if (ctx->sleep_only) {
		/* panel only slept: link, video and DECON are still running */
		if (ctx->panel)
			drm_panel_enable(ctx->panel);
		ctx->sleep_only = false;
		ctx->enabled = true;
		dsim7570_dump(ctx, "on (wake)");
		return;
	}

	if (ctx->panel)
		drm_panel_prepare(ctx->panel);		/* rails, ISL98611 */

	mutex_lock(&ctx->lock);
	ret = dsim7570_link_up(ctx);
	mutex_unlock(&ctx->lock);
	if (ret)
		return;

	if (ctx->panel)
		drm_panel_enable(ctx->panel);	/* reset, init table, display on */

	mutex_lock(&ctx->lock);
	if (!ctx->hs_on)
		dsim7570_start_hs(ctx);
	if (!ctx->decon_on)
		dsim7570_start_video(ctx);	/* no panel / no DISPLAY_ON sent */
	mutex_unlock(&ctx->lock);

	ctx->enabled = true;
	dsim7570_dump(ctx, "on");
	dsim7570_regdump(ctx, "reinit");
}

static void dsim7570_disable(struct drm_encoder *encoder)
{
	struct dsim7570 *ctx = encoder_to_dsim(encoder);

	if (!ctx->enabled)
		return;

	if (ctx->panel)
		drm_panel_disable(ctx->panel);		/* display off, sleep in */
	ctx->enabled = false;

	if (!dsim7570_full_off || !ctx->panel || !ctx->pmu) {
		ctx->sleep_only = true;
		dsim7570_dump(ctx, "off (sleep only)");
		return;
	}

	exynos7570_decon_set_output(false);
	ctx->decon_on = false;

	mutex_lock(&ctx->lock);
	dsim7570_link_down(ctx);
	mutex_unlock(&ctx->lock);

	if (ctx->panel)
		drm_panel_unprepare(ctx->panel);	/* rails off */
	dsim7570_dump(ctx, "off");
}

static const struct drm_encoder_helper_funcs dsim7570_encoder_helper_funcs = {
	.enable		= dsim7570_enable,
	.disable	= dsim7570_disable,
};

static const struct drm_encoder_funcs dsim7570_encoder_funcs = {
	.destroy	= drm_encoder_cleanup,
};

/* ---- connector: fixed panel mode from the lcd_info timings ---- */

static int dsim7570_get_modes(struct drm_connector *connector)
{
	struct dsim7570 *ctx = connector_to_dsim(connector);
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &ctx->mode);
	if (!mode)
		return 0;

	connector->display_info.width_mm = ctx->lcd.width;
	connector->display_info.height_mm = ctx->lcd.height;
	drm_mode_probed_add(connector, mode);
	return 1;
}

static const struct drm_connector_helper_funcs dsim7570_connector_helper_funcs = {
	.get_modes	= dsim7570_get_modes,
};

static const struct drm_connector_funcs dsim7570_connector_funcs = {
	.fill_modes		= drm_helper_probe_single_connector_modes,
	.destroy		= drm_connector_cleanup,
	.reset			= drm_atomic_helper_connector_reset,
	.atomic_duplicate_state	= drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_connector_destroy_state,
};

/* ---- self-test: fbdev blank/unblank from the kernel (no adb on the bring-up kernel) ---- */

static void dsim7570_selftest_blank(struct dsim7570 *ctx, int blank)
{
	struct fb_info *info = registered_fb[0];
	int ret;

	if (!info) {
		dev_err(ctx->dev, "selftest: no fb0\n");
		return;
	}
	console_lock();
	lock_fb_info(info);
	info->flags |= FBINFO_MISC_USEREVENT;
	ret = fb_blank(info, blank);
	info->flags &= ~FBINFO_MISC_USEREVENT;
	unlock_fb_info(info);
	console_unlock();
	if (ret)
		dev_err(ctx->dev, "selftest: fb_blank(%d) = %d\n", blank, ret);
}

/* in the DECON driver with the j3_decon_diag code (bring-up only) */
void __weak exynos7570_decon_debug_dump(const char *what)
{
}

/*
 * After a wake: how much of fb0 is non-black (sampled), then fill it with a
 * per-cycle colour so a watcher can tell which wake showed a picture.
 */
static void dsim7570_selftest_mark(struct dsim7570 *ctx, int cycle, bool fill)
{
	static const u32 colour[] = { 0x00ff0000, 0x0000ff00, 0x000000ff, 0x00ffffff };
	static const char * const name[] = { "red", "green", "blue", "white" };
	struct fb_info *info = registered_fb[0];
	u32 *p, n, nonzero = 0, i;

	if (!info || !info->screen_base)
		return;
	p = (u32 *)info->screen_base;
	n = info->fix.smem_len / 4;
	for (i = 0; i < n; i += 97)
		if (p[i] & 0x00ffffff)
			nonzero++;
	dev_info(ctx->dev, "selftest %d: fb0 %u%% non-black%s%s\n",
		 cycle + 1, nonzero * 100 / (n / 97 + 1),
		 fill ? ", filling " : "", fill ? name[cycle & 3] : "");
	if (fill) {
		memset32(p, colour[cycle & 3], n);
		wmb();
	}
	exynos7570_decon_debug_dump(fill ? "selftest wake" : "selftest start");
}

static void dsim7570_selftest_fn(struct work_struct *work)
{
	struct dsim7570 *ctx = container_of(to_delayed_work(work),
					    struct dsim7570, selftest_work);
	bool full_saved = dsim7570_full_off;
	u32 l[3];
	int i, k;

	/*
	 * Phases a watcher can follow: red baseline (no blanking), then per
	 * cycle dark 3 s -> colour (green = sleep-only wake, blue = full wake,
	 * repeating), white at the end.
	 */
	dsim7570_selftest_mark(ctx, -1, false);
	dev_info(ctx->dev, "selftest: baseline red\n");
	dsim7570_selftest_mark(ctx, 0, true);
	msleep(10000);

	for (i = 0; i < dsim7570_selftest; i++) {
		dsim7570_full_off = i & 1;
		dev_info(ctx->dev, "selftest %d/%d: %s off\n", i + 1,
			 dsim7570_selftest, dsim7570_full_off ? "full" : "sleep-only");
		dsim7570_selftest_blank(ctx, FB_BLANK_POWERDOWN);
		msleep(3000);
		dev_info(ctx->dev, "selftest %d/%d: on\n", i + 1, dsim7570_selftest);
		dsim7570_selftest_blank(ctx, FB_BLANK_UNBLANK);
		msleep(200);
		dsim7570_selftest_mark(ctx, 1 + (i & 1), true);	/* green / blue */
		for (k = 0; k < 3; k++) {
			l[k] = exynos7570_decon_read_linecnt();
			usleep_range(3000, 4000);
		}
		dev_info(ctx->dev, "selftest %d/%d: DECON line %u %u %u (%s)\n",
			 i + 1, dsim7570_selftest, l[0], l[1], l[2],
			 (l[0] != l[1] || l[1] != l[2]) ? "streaming" : "STALLED");
		dsim7570_dump(ctx, "selftest");
		msleep(10000);
	}
	dsim7570_selftest_mark(ctx, 3, true);	/* white: done */
	dsim7570_full_off = full_saved;
	dev_info(ctx->dev, "selftest done\n");
}

/* ---- DT ---- */

static int dsim7570_parse_dt(struct dsim7570 *ctx)
{
	struct device_node *np;
	struct decon_lcd *lcd = &ctx->lcd;
	struct drm_display_mode *m = &ctx->mode;
	u32 r[3];

	np = of_parse_phandle(ctx->dev->of_node, "lcd_info", 0);
	if (!np) {
		dev_err(ctx->dev, "no lcd_info\n");
		return -EINVAL;
	}

	of_property_read_u32(np, "mode", (u32 *)&lcd->mode);
	if (of_property_read_u32_array(np, "resolution", r, 2))
		goto bad;
	lcd->xres = r[0];
	lcd->yres = r[1];
	if (!of_property_read_u32_array(np, "dispif_resol", r, 2)) {
		lcd->dispif_w = r[0];
		lcd->dispif_h = r[1];
	}
	if (!of_property_read_u32_array(np, "size", r, 2)) {
		lcd->width = r[0];
		lcd->height = r[1];
	}
	of_property_read_u32(np, "timing,refresh", &lcd->fps);
	if (of_property_read_u32_array(np, "timing,dsim_h-porch", r, 3))
		goto bad;
	lcd->dsim_hbp = r[0];
	lcd->dsim_hfp = r[1];
	lcd->dsim_hsa = r[2];
	if (of_property_read_u32_array(np, "timing,dsim_v-porch", r, 3))
		goto bad;
	lcd->dsim_vbp = r[0];
	lcd->dsim_vfp = r[1];
	lcd->dsim_vsa = r[2];
	if (of_property_read_u32_array(np, "timing,decon_h-porch", r, 3))
		goto bad;
	lcd->decon_hbp = r[0];
	lcd->decon_hfp = r[1];
	lcd->decon_hsa = r[2];
	if (of_property_read_u32_array(np, "timing,decon_v-porch", r, 3))
		goto bad;
	lcd->decon_vbp = r[0];
	lcd->decon_vfp = r[1];
	lcd->decon_vsa = r[2];
	of_property_read_u32(np, "timing,dsi-hs-clk", &lcd->hs_clk);
	if (of_property_read_u32_array(np, "timing,pms", r, 3))
		goto bad;
	lcd->dphy_pms.p = r[0];
	lcd->dphy_pms.m = r[1];
	lcd->dphy_pms.s = r[2];
	of_property_read_u32(np, "timing,dsi-escape-clk", &lcd->esc_clk);
	of_property_read_u32(np, "mic_en", &lcd->mic_enabled);
	of_property_read_u32(np, "mic_ratio", (u32 *)&lcd->mic_ratio);
	of_property_read_u32(np, "type_of_ddi", (u32 *)&lcd->ddi_type);
	of_property_read_u32(np, "clklane_onoff", &lcd->clklane_onoff);
	of_property_read_u32(np, "rev", &lcd->rev);
	of_node_put(np);

	if (lcd->mode != DECON_VIDEO_MODE || !lcd->fps || !lcd->hs_clk ||
	    !lcd->esc_clk) {
		dev_err(ctx->dev, "unsupported lcd_info (mode %d fps %u hs %u esc %u)\n",
			lcd->mode, lcd->fps, lcd->hs_clk, lcd->esc_clk);
		return -EINVAL;
	}

	m->hdisplay = lcd->xres;
	m->hsync_start = m->hdisplay + lcd->decon_hfp;
	m->hsync_end = m->hsync_start + lcd->decon_hsa;
	m->htotal = m->hsync_end + lcd->decon_hbp;
	m->vdisplay = lcd->yres;
	m->vsync_start = m->vdisplay + lcd->decon_vfp;
	m->vsync_end = m->vsync_start + lcd->decon_vsa;
	m->vtotal = m->vsync_end + lcd->decon_vbp;
	m->vrefresh = lcd->fps;
	m->clock = m->htotal * m->vtotal * lcd->fps / 1000;
	m->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_set_name(m);

	of_property_read_u32(ctx->dev->of_node, "data_lane_cnt", &ctx->lanes_cnt);
	if (ctx->lanes_cnt < 1 || ctx->lanes_cnt > 4) {
		dev_err(ctx->dev, "bad data_lane_cnt %u\n", ctx->lanes_cnt);
		return -EINVAL;
	}
	ctx->lanes = GENMASK(ctx->lanes_cnt, 1);	/* DSIM_LANE_DATA0.. */
	return 0;

bad:
	of_node_put(np);
	dev_err(ctx->dev, "incomplete lcd_info\n");
	return -EINVAL;
}

/* ---- component ---- */

static int dsim7570_bind(struct device *dev, struct device *master, void *data)
{
	struct dsim7570 *ctx = dev_get_drvdata(dev);
	struct drm_device *drm = data;
	int ret;

	drm_encoder_init(drm, &ctx->encoder, &dsim7570_encoder_funcs,
			 DRM_MODE_ENCODER_DSI, NULL);
	drm_encoder_helper_add(&ctx->encoder, &dsim7570_encoder_helper_funcs);

	ret = exynos_drm_set_possible_crtcs(&ctx->encoder, EXYNOS_DISPLAY_TYPE_LCD);
	if (ret)
		return ret;

	ctx->connector.polled = 0;
	ret = drm_connector_init(drm, &ctx->connector, &dsim7570_connector_funcs,
				 DRM_MODE_CONNECTOR_DSI);
	if (ret)
		return ret;
	drm_connector_helper_add(&ctx->connector, &dsim7570_connector_helper_funcs);
	drm_connector_attach_encoder(&ctx->connector, &ctx->encoder);

	ctx->drm = drm;
	if (ctx->panel)
		drm_panel_attach(ctx->panel, &ctx->connector);

	if (dsim7570_selftest > 0)
		schedule_delayed_work(&ctx->selftest_work, 5 * HZ);
	return 0;
}

static void dsim7570_unbind(struct device *dev, struct device *master, void *data)
{
	struct dsim7570 *ctx = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&ctx->selftest_work);
	dsim7570_disable(&ctx->encoder);
	if (ctx->panel)
		drm_panel_detach(ctx->panel);
	ctx->drm = NULL;
}

static const struct component_ops dsim7570_component_ops = {
	.bind	= dsim7570_bind,
	.unbind	= dsim7570_unbind,
};

static int dsim7570_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dsim7570 *ctx;
	struct resource *res;
	int i, ret;

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->dev = dev;
	mutex_init(&ctx->lock);
	INIT_DELAYED_WORK(&ctx->selftest_work, dsim7570_selftest_fn);

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "dsim");
	ctx->regs = devm_ioremap_resource(dev, res);
	if (IS_ERR(ctx->regs))
		return PTR_ERR(ctx->regs);
	exynos7570_dsim_regs[0] = ctx->regs;

	ret = dsim7570_parse_dt(ctx);
	if (ret)
		return ret;

	/*
	 * Bring-up robustness: a missing PHY/PMU handle or clock only disables
	 * full power-off; the bootloader link keeps working either way.
	 */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "phy");
	if (res)
		ctx->phy_con = devm_ioremap(dev, res->start, resource_size(res));
	ctx->pmu = syscon_regmap_lookup_by_phandle(dev->of_node, "samsung,pmu-syscon");
	if (IS_ERR(ctx->pmu))
		ctx->pmu = NULL;
	if (of_property_read_u32(dev->of_node, "samsung,phy-isolation", &ctx->phy_iso))
		ctx->pmu = NULL;
	of_property_read_u32(dev->of_node, "samsung,phy-reset-bit", &ctx->phy_rst_bit);
	if (!ctx->pmu || !ctx->phy_con)
		dev_warn(dev, "no D-PHY control: screen off will be panel sleep only\n");

	for (i = 0; i < ARRAY_SIZE(dsim7570_clk_names); i++) {
		ctx->clk[i] = devm_clk_get(dev, dsim7570_clk_names[i]);
		if (IS_ERR(ctx->clk[i])) {
			dev_warn(dev, "no %s clock\n", dsim7570_clk_names[i]);
			ctx->clk[i] = NULL;
			continue;
		}
		clk_prepare_enable(ctx->clk[i]);	/* already on (S-Boot); keep them on */
	}

	if (dsim_read_mask(0, DSIM_CLKCTRL, DSIM_CLKCTRL_TX_REQUEST_HSCLK)) {
		/* S-Boot pipeline: adopt it, the first DRM enable is a no-op */
		ctx->link_on = ctx->hs_on = ctx->decon_on = ctx->enabled = true;
		dsim7570_dump(ctx, "boot (adopted)");
		dsim7570_regdump(ctx, "sboot");
	} else {
		dsim7570_dump(ctx, "boot (link off)");
	}

	platform_set_drvdata(pdev, ctx);

	ctx->host.ops = &dsim7570_host_ops;
	ctx->host.dev = dev;
	ret = mipi_dsi_host_register(&ctx->host);
	if (ret)
		return ret;

	ret = component_add(dev, &dsim7570_component_ops);
	if (ret) {
		mipi_dsi_host_unregister(&ctx->host);
		return ret;
	}

	dev_info(dev, "%ux%u@%u, %u lanes, hs %u MHz (pms %u/%u/%u), esc %u MHz%s%s\n",
		 ctx->lcd.xres, ctx->lcd.yres, ctx->lcd.fps, ctx->lanes_cnt,
		 ctx->lcd.hs_clk, ctx->lcd.dphy_pms.p, ctx->lcd.dphy_pms.m,
		 ctx->lcd.dphy_pms.s, ctx->lcd.esc_clk,
		 dsim7570_full_off ? "" : ", sleep-only off",
		 dsim7570_selftest ? ", selftest" : "");
	return 0;
}

static int dsim7570_remove(struct platform_device *pdev)
{
	struct dsim7570 *ctx = platform_get_drvdata(pdev);

	component_del(&pdev->dev, &dsim7570_component_ops);
	mipi_dsi_host_unregister(&ctx->host);
	return 0;
}

static const struct of_device_id dsim7570_of_match[] = {
	{ .compatible = "samsung,exynos7570-dsim" },
	{ }
};
MODULE_DEVICE_TABLE(of, dsim7570_of_match);

struct platform_driver exynos7570_dsim_driver = {
	.probe		= dsim7570_probe,
	.remove		= dsim7570_remove,
	.driver		= {
		.name	= "exynos7570-dsim",
		.of_match_table = dsim7570_of_match,
	},
};
