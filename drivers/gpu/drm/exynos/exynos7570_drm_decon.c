// SPDX-License-Identifier: GPL-2.0
/*
 * Exynos 7570 DECON (DECON-INT) for Exynos DRM.
 *
 * Register programming from the 3.18 decon_7570 fbdev driver (decon_reg_7570.c),
 * CRTC/plane structure from exynos7_drm_decon.c.
 *
 * S-Boot leaves DECON, DSIM and the panel running in MIPI video mode. This
 * driver keeps the bootloader timings (the VCLK and VIDTCON setup are never
 * reprogrammed) and re-points the windows at DRM framebuffers.
 *
 * Stage D2: the 7570 DSIM driver (exynos7570_drm_dsim.c) is the encoder and
 * starts/stops the video output through exynos7570_decon_set_output(), in the
 * 3.18 order (DSIM HS before DECON on, DECON stopped before DSIM off).
 * Stage D1 fallback (DT "samsung,d1-fixed-output"): a built-in fixed-mode
 * encoder/connector, the output never stops.
 */
#include <drm/drmP.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_crtc_helper.h>
#include <drm/exynos_drm.h>

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/dma-mapping.h>
#include <linux/fb.h>
#include <linux/mm.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#include "exynos_drm_crtc.h"
#include "exynos_drm_plane.h"
#include "exynos_drm_drv.h"
#include "exynos_drm_fb.h"
#include "regs-decon7570.h"

#define WINDOWS_NR	3

struct decon7570_context {
	struct device			*dev;
	struct drm_device		*drm_dev;
	struct exynos_drm_crtc		*crtc;
	struct exynos_drm_plane		planes[WINDOWS_NR];
	struct exynos_drm_plane_config	configs[WINDOWS_NR];
	struct clk			*core_clk;
	void __iomem			*regs;
	int				irq;
	unsigned long			irq_flags;
	bool				suspended;
	bool				bootloader_on;
	wait_queue_head_t		wait_vsync_queue;
	atomic_t			wait_vsync_event;
	/* J3: flip event waiting for the shadow update (event_lock) */
	struct drm_pending_vblank_event	*flip_event;
	struct delayed_work		flip_timeout;	/* J3: never leave a flip pending */

	/* stage D1 fallback: fixed panel mode taken over from the bootloader */
	bool				fixed_output;
	struct drm_display_mode		boot_mode;
	struct drm_encoder		encoder;
	struct drm_connector		connector;
	u32				width_mm, height_mm;
};

static struct decon7570_context *decon7570_the_ctx;

static const uint32_t decon7570_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_RGBX8888,
	DRM_FORMAT_RGBA8888,
	DRM_FORMAT_BGRX8888,
	DRM_FORMAT_BGRA8888,
	DRM_FORMAT_RGB565,
};

static const enum drm_plane_type decon7570_win_types[WINDOWS_NR] = {
	DRM_PLANE_TYPE_PRIMARY,
	DRM_PLANE_TYPE_OVERLAY,
	DRM_PLANE_TYPE_OVERLAY,	/* J3: a plain overlay for drm_hwcomposer (no cursor on a phone) */
};

static inline u32 dc_read(struct decon7570_context *ctx, u32 reg)
{
	return readl(ctx->regs + reg);
}

static inline void dc_write(struct decon7570_context *ctx, u32 reg, u32 val)
{
	writel(val, ctx->regs + reg);
}

static inline void dc_write_mask(struct decon7570_context *ctx, u32 reg,
				 u32 val, u32 mask)
{
	u32 old = dc_read(ctx, reg);

	dc_write(ctx, reg, (val & mask) | (old & ~mask));
}

static void decon7570_update(struct decon7570_context *ctx)
{
	dc_write_mask(ctx, DECON_UPDATE, ~0, DECON_UPDATE_STANDALONE_F);
}

static void decon7570_shadow_protect_win(struct decon7570_context *ctx,
					 unsigned int win, bool protect)
{
	dc_write_mask(ctx, SHADOWCON, protect ? ~0 : 0,
		      SHADOWCON_WIN_PROTECT(win));
}

static void decon7570_wait_for_vblank(struct exynos_drm_crtc *crtc)
{
	struct decon7570_context *ctx = crtc->ctx;

	if (ctx->suspended)
		return;

	atomic_set(&ctx->wait_vsync_event, 1);
	if (!wait_event_timeout(ctx->wait_vsync_queue,
				!atomic_read(&ctx->wait_vsync_event), HZ / 20))
		DRM_DEBUG_KMS("vblank wait timed out.\n");
}

/* video mode: frame (vsync) interrupt, as decon_reg_set_int() in 3.18 */
static void decon7570_write_vblank(struct decon7570_context *ctx, bool on)
{
	if (on) {
		dc_write_mask(ctx, VIDINTCON1, VIDINTCON1_INT_FRAME,
			      VIDINTCON1_INT_FRAME);	/* clear stale pending */
		dc_write_mask(ctx, VIDINTCON0,
			      VIDINTCON0_INT_ENABLE | VIDINTCON0_INT_FRAME |
			      VIDINTCON0_FRAMESEL0_VSYNC,
			      VIDINTCON0_INT_ENABLE | VIDINTCON0_INT_FRAME |
			      (0x3 << 15));
	} else {
		dc_write_mask(ctx, VIDINTCON0, 0,
			      VIDINTCON0_INT_ENABLE | VIDINTCON0_INT_FRAME);
	}
}

/* J3: irq_flags bit 0 = DRM wants vblank irqs; the registers follow it while the DECON is up */
static int decon7570_enable_vblank(struct exynos_drm_crtc *crtc)
{
	struct decon7570_context *ctx = crtc->ctx;

	set_bit(0, &ctx->irq_flags);
	if (!ctx->suspended)
		decon7570_write_vblank(ctx, true);
	return 0;
}

static void decon7570_disable_vblank(struct exynos_drm_crtc *crtc)
{
	struct decon7570_context *ctx = crtc->ctx;

	clear_bit(0, &ctx->irq_flags);
	if (!ctx->suspended)
		decon7570_write_vblank(ctx, false);
}

/* WINCHMAP0 DMA selector per window: 1 = IDMA_G0, 2 = IDMA_G1, 0 = IDMA_VG0 (3.18 decon_reg_config_win_channel) */
static const u32 decon7570_win_dma[WINDOWS_NR] = { 1, 2, 0 };

/* J3: the alpha-less variant of a format, for opaque (blend mode None) layers */
static u32 decon7570_opaque_format(u32 format)
{
	switch (format) {
	case DRM_FORMAT_ARGB8888:
		return DRM_FORMAT_XRGB8888;
	case DRM_FORMAT_ABGR8888:
		return DRM_FORMAT_XBGR8888;
	case DRM_FORMAT_RGBA8888:
		return DRM_FORMAT_RGBX8888;
	case DRM_FORMAT_BGRA8888:
		return DRM_FORMAT_BGRX8888;
	default:
		return format;
	}
}

static u32 decon7570_bppmode(u32 format, bool *alpha)
{
	*alpha = false;

	switch (format) {
	case DRM_FORMAT_RGB565:
		return WINCON_BPPMODE_RGB565;
	case DRM_FORMAT_XRGB8888:
		return WINCON_BPPMODE_XRGB8888;
	case DRM_FORMAT_XBGR8888:
		return WINCON_BPPMODE_XBGR8888;
	case DRM_FORMAT_RGBX8888:
		return WINCON_BPPMODE_RGBX8888;
	case DRM_FORMAT_BGRX8888:
		return WINCON_BPPMODE_BGRX8888;
	case DRM_FORMAT_ARGB8888:
		*alpha = true;
		return WINCON_BPPMODE_ARGB8888;
	case DRM_FORMAT_ABGR8888:
		*alpha = true;
		return WINCON_BPPMODE_ABGR8888;
	case DRM_FORMAT_RGBA8888:
		*alpha = true;
		return WINCON_BPPMODE_RGBA8888;
	case DRM_FORMAT_BGRA8888:
	default:
		*alpha = true;
		return WINCON_BPPMODE_BGRA8888;
	}
}

static void decon7570_atomic_begin(struct exynos_drm_crtc *crtc)
{
	struct decon7570_context *ctx = crtc->ctx;
	int i;

	if (ctx->suspended)
		return;

	for (i = 0; i < WINDOWS_NR; i++)
		decon7570_shadow_protect_win(ctx, i, true);
}

static void decon7570_update_plane(struct exynos_drm_crtc *crtc,
				   struct exynos_drm_plane *plane)
{
	struct exynos_drm_plane_state *state =
				to_exynos_plane_state(plane->base.state);
	struct decon7570_context *ctx = crtc->ctx;
	struct drm_framebuffer *fb = state->base.fb;
	unsigned int win = plane->index;
	unsigned int cpp = fb->format->cpp[0];
	unsigned int plane_alpha = state->base.alpha >> 8;	/* J3: 16-bit DRM alpha -> 8-bit */
	unsigned int last_x, last_y;
	bool alpha;
	u32 val;

	if (ctx->suspended)
		return;

	/* DMA channel (decon7570_win_dma): every enabled window needs its own existing IDMA */
	dc_write_mask(ctx, WINCHMAP0, WINCHMAP_DMA(decon7570_win_dma[win], win),
		      WINCHMAP_MASK(win));
	dc_write(ctx, WIN_MAP(win), 0);
	dc_write(ctx, BLENDCON, BLENDCON_NEW_8BIT_ALPHA_VALUE);

	dc_write(ctx, VIDW_ADD0(win),
		 (u32)exynos_drm_fb_dma_addr(fb, 0));
	dc_write(ctx, VIDW_WHOLE_X(win), fb->pitches[0] / cpp);
	dc_write(ctx, VIDW_WHOLE_Y(win), fb->height);
	dc_write(ctx, VIDW_OFFSET_X(win), state->src.x);
	dc_write(ctx, VIDW_OFFSET_Y(win), state->src.y);

	dc_write(ctx, VIDOSD_A(win), VIDOSD_A_TOPLEFT_X(state->crtc.x) |
				     VIDOSD_A_TOPLEFT_Y(state->crtc.y));
	last_x = state->crtc.x + state->crtc.w;
	last_y = state->crtc.y + state->crtc.h;
	dc_write(ctx, VIDOSD_B(win),
		 VIDOSD_B_BOTRIGHT_X(last_x ? last_x - 1 : 0) |
		 VIDOSD_B_BOTRIGHT_Y(last_y ? last_y - 1 : 0));
	/* J3: plane alpha as 3.18 decon_set_alpha_blending: ALPHA0 = plane alpha, ALPHA1 = 0 */
	if (plane_alpha < 0xff) {
		dc_write(ctx, VIDOSD_C(win), (plane_alpha << 16) | (plane_alpha << 8) | plane_alpha);
		dc_write(ctx, VIDOSD_D(win), 0);
	} else {
		dc_write(ctx, VIDOSD_C(win), 0);
		dc_write(ctx, VIDOSD_D(win), VIDOSD_D_ALPHA1_R_F(0xff) |
					     VIDOSD_D_ALPHA1_G_F(0xff) |
					     VIDOSD_D_ALPHA1_B_F(0xff));
	}

	/* J3: blend mode None = opaque layer, its alpha channel is undefined: scan it out as the X format */
	val = decon7570_bppmode(state->blend == EXYNOS_BLEND_NONE ?
				decon7570_opaque_format(fb->format->format) :
				fb->format->format, &alpha);
	if (alpha)
		val |= WINCON_BLD_PIX | WINCON_ALPHA_SEL |
		       (plane_alpha < 0xff ? WINCON_ALPHA_MUL : 0);	/* pixel alpha x ALPHA0 */
	val |= WINCON_OUTSTAND_MAX_DEFAULT << WINCON_OUTSTAND_MAX_POS;
	val |= (fb->pitches[0] / cpp < 128) ? WINCON_BURSTLEN_8WORD :
					     WINCON_BURSTLEN_16WORD;
	val |= WINCON_ENWIN;
	dc_write(ctx, WINCON(win), val);

	/* premultiplied "src over" for the upper windows */
	if (win)
		dc_write(ctx, BLENDE(win - 1),
			 BLENDE_P_FUNC(BLENDE_COEF_ZERO) |
			 BLENDE_Q_FUNC(BLENDE_COEF_ZERO) |
			 BLENDE_A_FUNC((alpha && state->blend == EXYNOS_BLEND_COVERAGE) ?
					BLENDE_COEF_ALPHA_A :
					plane_alpha < 0xff ? BLENDE_COEF_ALPHA0 : BLENDE_COEF_ONE) |
			 BLENDE_B_FUNC((!alpha && plane_alpha == 0xff) ? BLENDE_COEF_ZERO :
					BLENDE_COEF_ONE_MINUS_ALPHA_A));
	/* stays shadow protected: atomic_flush releases all windows with one update */
}

static void decon7570_disable_plane(struct exynos_drm_crtc *crtc,
				    struct exynos_drm_plane *plane)
{
	struct decon7570_context *ctx = crtc->ctx;
	unsigned int win = plane->index;

	if (ctx->suspended)
		return;

	/* released by atomic_flush (or decon7570_disable) */
	decon7570_shadow_protect_win(ctx, win, true);
	dc_write_mask(ctx, WINCON(win), 0, WINCON_ENWIN);
}

/*
 * J3: page-flip completion. The event is sent from the frame interrupt once DECON has applied the shadow
 * registers (DECON_UPDATE.STANDALONE_F self-clears), not at the first frame interrupt after the flush.
 */
static void decon7570_complete_flip(struct decon7570_context *ctx, bool force);

static void decon7570_flip_timeout_fn(struct work_struct *work)
{
	struct decon7570_context *ctx = container_of(to_delayed_work(work),
						     struct decon7570_context, flip_timeout);

	if (READ_ONCE(ctx->flip_event)) {
		dev_warn_ratelimited(ctx->dev, "flip not latched in 100 ms (UPDATE %08x), completing\n",
				     dc_read(ctx, DECON_UPDATE));
		decon7570_complete_flip(ctx, true);
	}
}

static bool decon7570_any_window_on(struct decon7570_context *ctx)
{
	int i;

	for (i = 0; i < WINDOWS_NR; i++)
		if (dc_read(ctx, WINCON(i)) & WINCON_ENWIN)
			return true;
	return false;
}

static void decon7570_queue_flip(struct decon7570_context *ctx)
{
	struct drm_crtc *crtc = &ctx->crtc->base;
	struct drm_pending_vblank_event *event = crtc->state->event;
	unsigned long flags;

	if (!event)
		return;
	crtc->state->event = NULL;

	WARN_ON(drm_crtc_vblank_get(crtc) != 0);

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	if (ctx->flip_event) {
		/* previous flip still pending (should not happen): complete it now */
		drm_crtc_send_vblank_event(crtc, ctx->flip_event);
		drm_crtc_vblank_put(crtc);
	}
	ctx->flip_event = event;
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
}

static void decon7570_complete_flip(struct decon7570_context *ctx, bool force)
{
	struct drm_crtc *crtc;
	unsigned long flags;

	if (!ctx->crtc)
		return;
	crtc = &ctx->crtc->base;

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	if (ctx->flip_event &&
	    (force || !(dc_read(ctx, DECON_UPDATE) & DECON_UPDATE_STANDALONE_F))) {
		drm_crtc_send_vblank_event(crtc, ctx->flip_event);
		drm_crtc_vblank_put(crtc);
		ctx->flip_event = NULL;
	}
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
}

static void decon7570_atomic_flush(struct exynos_drm_crtc *crtc)
{
	struct decon7570_context *ctx = crtc->ctx;
	int i;

	if (ctx->suspended)
		return;

	for (i = 0; i < WINDOWS_NR; i++)
		decon7570_shadow_protect_win(ctx, i, false);
	decon7570_update(ctx);
	decon7570_queue_flip(ctx);
	if (ctx->flip_event) {
		if (!decon7570_any_window_on(ctx))
			decon7570_complete_flip(ctx, true);	/* nothing scanned out from buffers */
		else
			mod_delayed_work(system_wq, &ctx->flip_timeout, msecs_to_jiffies(100));
	}
}

static void decon7570_enable(struct exynos_drm_crtc *crtc)
{
	struct decon7570_context *ctx = crtc->ctx;

	if (!ctx->suspended)
		return;

	pm_runtime_get_sync(ctx->dev);

	/*
	 * The video-mode timings and VCLK divider are the ones S-Boot set up.
	 * With the DSIM driver the output is started by the DSIM once its HS
	 * clock runs; the D1 fallback (re)starts it here.
	 */
	if (ctx->fixed_output && !(dc_read(ctx, VIDCON0) & VIDCON0_ENVID_F)) {
		dc_write_mask(ctx, VIDCON0, ~0, VIDCON0_ENVID_F | VIDCON0_ENVID);
		decon7570_update(ctx);
	}

	ctx->suspended = false;

	decon7570_write_vblank(ctx, test_bit(0, &ctx->irq_flags));
}

static void decon7570_disable(struct exynos_drm_crtc *crtc)
{
	struct decon7570_context *ctx = crtc->ctx;
	int i;

	if (ctx->suspended)
		return;

	for (i = 0; i < WINDOWS_NR; i++)
		decon7570_disable_plane(crtc, &ctx->planes[i]);
	for (i = 0; i < WINDOWS_NR; i++)
		decon7570_shadow_protect_win(ctx, i, false);
	decon7570_update(ctx);

	/*
	 * D1 fallback: without DSIM/panel control the panel would show garbage if
	 * the video stream stopped, so DECON keeps running (windows off = black).
	 * D2: the DSIM already stopped the output before powering the link down.
	 */
	decon7570_complete_flip(ctx, true);
	pm_runtime_put_sync(ctx->dev);
	ctx->suspended = true;
}

static const struct exynos_drm_crtc_ops decon7570_crtc_ops = {
	.enable		= decon7570_enable,
	.disable	= decon7570_disable,
	.enable_vblank	= decon7570_enable_vblank,
	.disable_vblank	= decon7570_disable_vblank,
	.atomic_begin	= decon7570_atomic_begin,
	.update_plane	= decon7570_update_plane,
	.disable_plane	= decon7570_disable_plane,
	.atomic_flush	= decon7570_atomic_flush,
};

/*
 * Video output on/off for the DSIM driver (3.18 decon_reg_start/decon_reg_stop,
 * video mode): on = ENVID + ENVID_F; off = per-frame off, then wait until the
 * current frame finished (STOP_STATUS clear, 30 ms timeout as in 3.18).
 */
void exynos7570_decon_set_output(bool on)
{
	struct decon7570_context *ctx = decon7570_the_ctx;
	u32 val;
	int ret;

	if (!ctx)
		return;

	if (on) {
		if (dc_read(ctx, VIDCON0) & VIDCON0_ENVID_F)
			return;
		dc_write_mask(ctx, VIDCON0, ~0, VIDCON0_ENVID_F | VIDCON0_ENVID);
		decon7570_update(ctx);
		return;
	}

	dc_write_mask(ctx, VIDCON0, 0, VIDCON0_ENVID_F);
	decon7570_update(ctx);
	ret = readl_poll_timeout(ctx->regs + VIDCON0, val,
				 !(val & VIDCON0_DECON_STOP_STATUS), 10, 30000);
	if (ret)
		dev_err(ctx->dev, "output stop timeout: VIDCON0 %08x VIDCON1 %08x\n",
			val, dc_read(ctx, VIDCON1(0)));
}

u32 exynos7570_decon_read_linecnt(void)
{
	struct decon7570_context *ctx = decon7570_the_ctx;

	return ctx ? VIDCON1_LINECNT_GET(dc_read(ctx, VIDCON1(0))) : 0;
}

/*
 * Bring-up visual diagnostic (cmdline j3_decon_diag=1), for "noise on the
 * panel": 15 s after boot window 0 is shown, 8 s each, from
 *   1 the DRM fbdev buffer filled red by the CPU
 *   2 the S-Boot splash buffer at 0x67000000
 *   3 a page-allocator buffer filled green
 *   4 the same buffer with 8 vertical colour bars
 * then the DRM buffer again. Addresses and window registers are logged.
 */
static int decon7570_diag;

static int __init decon7570_setup_diag(char *s)
{
	return kstrtoint(s, 0, &decon7570_diag) ? 0 : 1;
}
__setup("j3_decon_diag=", decon7570_setup_diag);

static void decon7570_diag_dump(struct decon7570_context *ctx, const char *what)
{
	dev_info(ctx->dev,
		 "diag %s: VIDCON0 %08x WINCON0 %08x WINCHMAP0 %08x WIN_MAP0 %08x ADD0 %08x WHOLE %u x %u OFF %u,%u OSD_A %08x OSD_B %08x SHADOWCON %08x\n",
		 what, dc_read(ctx, VIDCON0), dc_read(ctx, WINCON(0)),
		 dc_read(ctx, WINCHMAP0), dc_read(ctx, WIN_MAP(0)),
		 dc_read(ctx, VIDW_ADD0(0)), dc_read(ctx, VIDW_WHOLE_X(0)),
		 dc_read(ctx, VIDW_WHOLE_Y(0)), dc_read(ctx, VIDW_OFFSET_X(0)),
		 dc_read(ctx, VIDW_OFFSET_Y(0)), dc_read(ctx, VIDOSD_A(0)),
		 dc_read(ctx, VIDOSD_B(0)), dc_read(ctx, SHADOWCON));
}

/* for the DSIM selftest */
void exynos7570_decon_debug_dump(const char *what)
{
	if (decon7570_the_ctx)
		decon7570_diag_dump(decon7570_the_ctx, what);
}

static void decon7570_diag_point(struct decon7570_context *ctx, u32 addr,
				 const char *what)
{
	decon7570_shadow_protect_win(ctx, 0, true);
	dc_write(ctx, VIDW_ADD0(0), addr);
	decon7570_shadow_protect_win(ctx, 0, false);
	decon7570_update(ctx);
	msleep(50);
	decon7570_diag_dump(ctx, what);
}

static void decon7570_diag_fn(struct work_struct *work)
{
	struct decon7570_context *ctx = decon7570_the_ctx;
	struct fb_info *info = registered_fb[0];
	const u32 bars[8] = { 0xffffff, 0xffff00, 0x00ffff, 0x00ff00,
			      0xff00ff, 0xff0000, 0x0000ff, 0x000000 };
	u32 drm_addr, w, h, x, y, *p;
	size_t size;
	void *buf;
	dma_addr_t dma;
	struct page *pg;

	if (!ctx || !info) {
		pr_err("decon7570 diag: no decon or fb0\n");
		return;
	}
	w = dc_read(ctx, VIDW_WHOLE_X(0));
	h = dc_read(ctx, VIDW_WHOLE_Y(0));
	if (!w || !h || w > 4096 || h > 4096) {
		w = 720;
		h = 1280;
	}
	size = (size_t)w * h * 4;
	drm_addr = dc_read(ctx, VIDW_ADD0(0));
	pg = is_vmalloc_addr(info->screen_base) ?
		vmalloc_to_page(info->screen_base) : virt_to_page(info->screen_base);
	dev_info(ctx->dev,
		 "diag: fb0 screen_base %px (phys of first page %pa) smem_start %lx len %u, fb %ux%u bpp %u line %u, DECON ADD0 %08x\n",
		 info->screen_base, &(phys_addr_t){ page_to_phys(pg) },
		 info->fix.smem_start, info->fix.smem_len, info->var.xres,
		 info->var.yres, info->var.bits_per_pixel, info->fix.line_length,
		 drm_addr);
	if (is_vmalloc_addr(info->screen_base)) {
		/* contiguous? compare the physical address of every page */
		unsigned long off, breaks = 0;
		phys_addr_t first = page_to_phys(pg);

		for (off = PAGE_SIZE; off < info->fix.smem_len; off += PAGE_SIZE)
			if (page_to_phys(vmalloc_to_page(info->screen_base + off)) !=
			    first + off)
				breaks++;
		dev_info(ctx->dev, "diag: fb0 pages %s (%lu discontinuities)\n",
			 breaks ? "NOT physically contiguous" : "contiguous", breaks);
	}
	decon7570_diag_dump(ctx, "start");

	dev_info(ctx->dev, "diag phase 1: fb0 red\n");
	memset32((u32 *)info->screen_base, 0x00ff0000,
		 min_t(size_t, info->fix.smem_len, size) / 4);
	wmb();
	decon7570_diag_dump(ctx, "phase1");
	msleep(8000);

	dev_info(ctx->dev, "diag phase 2: S-Boot splash 0x67000000\n");
	decon7570_diag_point(ctx, 0x67000000, "phase2");
	msleep(8000);

	buf = alloc_pages_exact(size, GFP_KERNEL | __GFP_ZERO);
	if (!buf) {
		dev_err(ctx->dev, "diag: no %zu byte buffer\n", size);
		goto restore;
	}
	memset32(buf, 0x0000ff00, size / 4);
	dma = dma_map_single(ctx->dev, buf, size, DMA_TO_DEVICE);
	dev_info(ctx->dev, "diag phase 3: green page buffer phys %pa dma %pad\n",
		 &(phys_addr_t){ virt_to_phys(buf) }, &dma);
	decon7570_diag_point(ctx, (u32)virt_to_phys(buf), "phase3");
	msleep(8000);

	dma_unmap_single(ctx->dev, dma, size, DMA_TO_DEVICE);
	p = buf;
	for (y = 0; y < h; y++)
		for (x = 0; x < w; x++)
			p[y * w + x] = bars[x * 8 / w];
	dma = dma_map_single(ctx->dev, buf, size, DMA_TO_DEVICE);
	dev_info(ctx->dev, "diag phase 4: colour bars\n");
	decon7570_diag_point(ctx, (u32)virt_to_phys(buf), "phase4");
	msleep(8000);
	dma_unmap_single(ctx->dev, dma, size, DMA_TO_DEVICE);

restore:
	decon7570_diag_point(ctx, drm_addr, "restored");
	if (buf)
		free_pages_exact(buf, size);
	dev_info(ctx->dev, "diag done\n");
}

static DECLARE_DELAYED_WORK(decon7570_diag_work, decon7570_diag_fn);

static irqreturn_t decon7570_irq_handler(int irq, void *dev_id)
{
	struct decon7570_context *ctx = dev_id;
	u32 val;

	val = dc_read(ctx, VIDINTCON1);
	if (val & (VIDINTCON1_INT_FRAME | VIDINTCON1_INT_FIFO))
		dc_write(ctx, VIDINTCON1, val & (VIDINTCON1_INT_FRAME |
						 VIDINTCON1_INT_FIFO));

	if (!(val & VIDINTCON1_INT_FRAME) || !ctx->drm_dev || !ctx->crtc)
		return IRQ_HANDLED;

	drm_crtc_handle_vblank(&ctx->crtc->base);
	decon7570_complete_flip(ctx, false);
	if (atomic_read(&ctx->wait_vsync_event)) {
		atomic_set(&ctx->wait_vsync_event, 0);
		wake_up(&ctx->wait_vsync_queue);
	}

	return IRQ_HANDLED;
}

/* ---- D1 fixed-mode encoder/connector (bootloader DSI + panel) ---- */

static int decon7570_read_boot_mode(struct decon7570_context *ctx)
{
	struct drm_display_mode *m = &ctx->boot_mode;
	u32 t0 = dc_read(ctx, VIDTCON0(0)), t1 = dc_read(ctx, VIDTCON1(0));
	u32 t2 = dc_read(ctx, VIDTCON2(0)), t3 = dc_read(ctx, VIDTCON3(0));
	u32 t4 = dc_read(ctx, VIDTCON4(0));
	u32 vbp = ((t0 >> 16) & 0xffff) + 1, vfp = (t0 & 0xffff) + 1;
	u32 vsa = ((t1 >> 16) & 0xffff) + 1;
	u32 hbp = ((t2 >> 16) & 0xffff) + 1, hfp = (t2 & 0xffff) + 1;
	u32 hsa = ((t3 >> 16) & 0xffff) + 1;
	u32 w = VIDTCONx_HOZVAL_GET(t4) + 1, h = VIDTCONx_LINEVAL_GET(t4) + 1;

	dev_info(ctx->dev,
		 "boot: VIDCON0 %08x VIDOUTCON0 %08x WINCON0 %08x ADD0 %08x VCLKCON1 %08x\n",
		 dc_read(ctx, VIDCON0), dc_read(ctx, VIDOUTCON0),
		 dc_read(ctx, WINCON(0)), dc_read(ctx, VIDW_ADD0(0)),
		 dc_read(ctx, VCLKCON1));
	dev_info(ctx->dev, "boot timings %ux%u hfp %u hsa %u hbp %u vfp %u vsa %u vbp %u\n",
		 w, h, hfp, hsa, hbp, vfp, vsa, vbp);

	if (w < 64 || h < 64 || w > 4096 || h > 4096)
		return -ENODEV;

	m->hdisplay = w;
	m->hsync_start = w + hfp;
	m->hsync_end = m->hsync_start + hsa;
	m->htotal = m->hsync_end + hbp;
	m->vdisplay = h;
	m->vsync_start = h + vfp;
	m->vsync_end = m->vsync_start + vsa;
	m->vtotal = m->vsync_end + vbp;
	m->vrefresh = 60;
	m->clock = m->htotal * m->vtotal * 60 / 1000;
	m->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_set_name(m);

	return 0;
}

static int decon7570_conn_get_modes(struct drm_connector *connector)
{
	struct decon7570_context *ctx =
		container_of(connector, struct decon7570_context, connector);
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &ctx->boot_mode);
	if (!mode)
		return 0;

	connector->display_info.width_mm = ctx->width_mm;
	connector->display_info.height_mm = ctx->height_mm;
	drm_mode_probed_add(connector, mode);

	return 1;
}

static const struct drm_connector_helper_funcs decon7570_conn_helper_funcs = {
	.get_modes = decon7570_conn_get_modes,
};

static const struct drm_connector_funcs decon7570_conn_funcs = {
	.fill_modes		= drm_helper_probe_single_connector_modes,
	.destroy		= drm_connector_cleanup,
	.reset			= drm_atomic_helper_connector_reset,
	.atomic_duplicate_state	= drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_connector_destroy_state,
};

static void decon7570_enc_nop(struct drm_encoder *encoder)
{
}

static const struct drm_encoder_helper_funcs decon7570_enc_helper_funcs = {
	.enable		= decon7570_enc_nop,
	.disable	= decon7570_enc_nop,
};

static const struct drm_encoder_funcs decon7570_enc_funcs = {
	.destroy = drm_encoder_cleanup,
};

static int decon7570_create_output(struct decon7570_context *ctx,
				   struct drm_device *drm)
{
	int ret;

	drm_encoder_init(drm, &ctx->encoder, &decon7570_enc_funcs,
			 DRM_MODE_ENCODER_DSI, NULL);
	drm_encoder_helper_add(&ctx->encoder, &decon7570_enc_helper_funcs);

	ret = exynos_drm_set_possible_crtcs(&ctx->encoder,
					    EXYNOS_DISPLAY_TYPE_LCD);
	if (ret)
		return ret;

	ctx->connector.polled = 0;
	ret = drm_connector_init(drm, &ctx->connector, &decon7570_conn_funcs,
				 DRM_MODE_CONNECTOR_DSI);
	if (ret)
		return ret;

	drm_connector_helper_add(&ctx->connector, &decon7570_conn_helper_funcs);
	drm_connector_attach_encoder(&ctx->connector, &ctx->encoder);

	return 0;
}

/* ---- component glue ---- */

static int decon7570_bind(struct device *dev, struct device *master, void *data)
{
	struct decon7570_context *ctx = dev_get_drvdata(dev);
	struct drm_device *drm_dev = data;
	struct exynos_drm_plane *exynos_plane;
	unsigned int i;
	int ret;

	ctx->drm_dev = drm_dev;

	for (i = 0; i < WINDOWS_NR; i++) {
		ctx->configs[i].pixel_formats = decon7570_formats;
		ctx->configs[i].num_pixel_formats =
					ARRAY_SIZE(decon7570_formats);
		ctx->configs[i].zpos = i;
		ctx->configs[i].type = decon7570_win_types[i];

		ret = exynos_plane_init(drm_dev, &ctx->planes[i], i,
					&ctx->configs[i]);
		if (ret)
			return ret;
	}

	exynos_plane = &ctx->planes[0];
	ctx->crtc = exynos_drm_crtc_create(drm_dev, &exynos_plane->base,
			EXYNOS_DISPLAY_TYPE_LCD, &decon7570_crtc_ops, ctx);
	if (IS_ERR(ctx->crtc))
		return PTR_ERR(ctx->crtc);

	return ctx->fixed_output ? decon7570_create_output(ctx, drm_dev) : 0;
}

static void decon7570_unbind(struct device *dev, struct device *master,
			     void *data)
{
	struct decon7570_context *ctx = dev_get_drvdata(dev);

	decon7570_disable(ctx->crtc);
	ctx->drm_dev = NULL;
}

static const struct component_ops decon7570_component_ops = {
	.bind	= decon7570_bind,
	.unbind	= decon7570_unbind,
};

static int decon7570_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct decon7570_context *ctx;
	struct resource *res;
	int ret;

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = dev;
	ctx->suspended = true;
	init_waitqueue_head(&ctx->wait_vsync_queue);
	atomic_set(&ctx->wait_vsync_event, 0);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	ctx->regs = devm_ioremap_resource(dev, res);
	if (IS_ERR(ctx->regs))
		return PTR_ERR(ctx->regs);

	ctx->core_clk = devm_clk_get(dev, "decon_core");
	if (IS_ERR(ctx->core_clk)) {
		dev_err(dev, "no decon_core clock\n");
		return PTR_ERR(ctx->core_clk);
	}
	ret = clk_prepare_enable(ctx->core_clk);	/* no rate change: S-Boot's */
	if (ret)
		return ret;

	INIT_DELAYED_WORK(&ctx->flip_timeout, decon7570_flip_timeout_fn);
	ctx->fixed_output = of_property_read_bool(dev->of_node,
						  "samsung,d1-fixed-output");
	of_property_read_u32(dev->of_node, "samsung,width-mm", &ctx->width_mm);
	of_property_read_u32(dev->of_node, "samsung,height-mm", &ctx->height_mm);

	ctx->bootloader_on = !!(dc_read(ctx, VIDCON0) & VIDCON0_ENVID_F);
	ret = decon7570_read_boot_mode(ctx);
	if (ret || !ctx->bootloader_on) {
		dev_err(dev, "display not started by the bootloader (D1 needs it)\n");
		ret = -ENODEV;
		goto err_clk;
	}

	ctx->irq = platform_get_irq_byname(pdev, "vsync");
	if (ctx->irq < 0) {
		ret = ctx->irq;
		goto err_clk;
	}
	ret = devm_request_irq(dev, ctx->irq, decon7570_irq_handler, 0,
			       "drm_decon7570", ctx);
	if (ret)
		goto err_clk;

	platform_set_drvdata(pdev, ctx);
	pm_runtime_enable(dev);

	ret = component_add(dev, &decon7570_component_ops);
	if (ret)
		goto err_pm;

	decon7570_the_ctx = ctx;
	if (decon7570_diag)
		schedule_delayed_work(&decon7570_diag_work, 15 * HZ);
	dev_info(dev, "output: %s\n", ctx->fixed_output ?
		 "D1 fixed (bootloader DSI link)" : "7570 DSIM driver");
	return 0;

err_pm:
	pm_runtime_disable(dev);
err_clk:
	clk_disable_unprepare(ctx->core_clk);
	return ret;
}

static int decon7570_remove(struct platform_device *pdev)
{
	struct decon7570_context *ctx = platform_get_drvdata(pdev);

	decon7570_the_ctx = NULL;
	component_del(&pdev->dev, &decon7570_component_ops);
	pm_runtime_disable(&pdev->dev);
	clk_disable_unprepare(ctx->core_clk);

	return 0;
}

static const struct of_device_id decon7570_dt_match[] = {
	{ .compatible = "samsung,exynos7570-decon" },
	{ }
};
MODULE_DEVICE_TABLE(of, decon7570_dt_match);

struct platform_driver exynos7570_decon_driver = {
	.probe		= decon7570_probe,
	.remove		= decon7570_remove,
	.driver		= {
		.name	= "exynos7570-decon",
		.of_match_table = decon7570_dt_match,
	},
};
