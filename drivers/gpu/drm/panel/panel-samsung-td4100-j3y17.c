// SPDX-License-Identifier: GPL-2.0
/*
 * Galaxy J3 2017 (j3y17lte) LCD: Synaptics TD4100 TDDI (BOE LTPS, 720x1280,
 * MIPI-DSI video mode, 4 lanes) with an Intersil ISL98611 backlight/bias IC on
 * I2C. Brightness is the panel's DCS 0x51 through the Samsung table.
 *
 * Sequences from the Samsung 3.18 td4100_j3y17_lcd_ctrl.c (rev >= 2 panel)
 * and the j3y17lte decon_board power lists:
 *   prepare:   LCD_1P8, ISL98611 init, ENP, ENN, BLIC_ON
 *   enable:    reset (lanes in LP-11), init table, sleep-out, display-on,
 *              brightness  (after a sleep-only disable: sleep-out, display-on)
 *   disable:   display-off, sleep-in
 *   unprepare: ENN, ENP, reset, BLIC_ON low, LCD_1P8 off
 * If S-Boot already lit the panel (reset and ENP high at probe) the panel
 * starts in the enabled state.
 */
#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_panel.h>
#include <video/mipi_display.h>

#include "panel-samsung-td4100-j3y17.h"
#include "panel-samsung-td4100-j3y17-mdnie.h"

#ifndef MIPI_DCS_SET_DISPLAY_BRIGHTNESS
#define MIPI_DCS_SET_DISPLAY_BRIGHTNESS	0x51
#endif

struct td4100 {
	struct drm_panel	panel;
	struct mipi_dsi_device	*dsi;
	struct regulator	*vddi;
	struct gpio_desc	*reset, *enp, *enn, *blic;
	struct i2c_client	*isl;
	struct backlight_device	*bl;
	struct mutex		lock;
	bool			prepared;
	bool			enabled;
	bool			need_init;	/* full init after power-up */

	/* colour tables, /sys/class/mdnie/mdnie */
	struct device		*mdnie;
	int			mode, scenario, night, night_level;
	int			white[3];	/* white balance, 0..-250 */
	u8			sent[TD4100_MDNIE_CMDS][TD4100_MDNIE_MAXLEN];
};

static inline struct td4100 *to_td4100(struct drm_panel *p)
{
	return container_of(p, struct td4100, panel);
}

static int td4100_write(struct td4100 *td, const u8 *seq, size_t len)
{
	int ret;

	ret = mipi_dsi_dcs_write_buffer(td->dsi, seq, len);
	if (ret < 0)	/* 3.18 retried once */
		ret = mipi_dsi_dcs_write_buffer(td->dsi, seq, len);
	if (ret < 0)
		dev_err(&td->dsi->dev, "write %02x (%zu bytes) failed: %d\n",
			seq[0], len, ret);
	return ret < 0 ? ret : 0;
}

#define td4100_write_seq(td, s)	td4100_write(td, s, ARRAY_SIZE(s))

/* called with td->lock held */
static void td4100_set_brightness(struct td4100 *td)
{
	int b = clamp(td->bl->props.brightness, 0, TD4100_EXTEND_BRIGHTNESS);
	/* J3: never 0 (backlight off) from the slider; screen off is DISPLAY_OFF + backlight IC off */
	u8 cmd[2] = { MIPI_DCS_SET_DISPLAY_BRIGHTNESS, max_t(u8, td4100_brightness_table[b], 2) };

	td4100_write(td, cmd, sizeof(cmd));
}

/*
 * Blue light filter: strengths 0..10 are colour temperatures from about 5800 K down
 * to 2700 K, as green and blue gains (0xFC = unchanged, red stays unchanged).
 */
static const u8 td4100_night[][2] = {
	{ 0xEE, 0xDE }, { 0xEA, 0xD3 }, { 0xE5, 0xC8 }, { 0xDF, 0xBB },
	{ 0xD8, 0xAD }, { 0xD1, 0x9E }, { 0xC9, 0x8E }, { 0xC1, 0x7E },
	{ 0xB9, 0x6F }, { 0xB0, 0x61 }, { 0xA7, 0x54 },
};

static int td4100_mdnie_table(struct td4100 *td)
{
	bool automatic = td->mode >= 3;

	if (td->scenario == 9 || td->mode == 5)
		return MDNIE_AUTO_EBOOK;
	if (td->mode == 0)	/* today's framework: "Natural" */
		return MDNIE_NATURAL_UI;
	if (!automatic)
		return MDNIE_DYNAMIC_UI + td->mode;
	if (td->scenario == 1)
		return MDNIE_AUTO_VIDEO;
	if (td->scenario == 4)
		return MDNIE_AUTO_CAMERA;
	return MDNIE_AUTO_UI;
}

/* what the init table leaves in the panel */
static void td4100_mdnie_reset(struct td4100 *td)
{
	int i;

	for (i = 0; i < TD4100_MDNIE_CMDS; i++)
		memcpy(td->sent[i], td4100_mdnie[MDNIE_AUTO_UI][i].data,
		       td4100_mdnie[MDNIE_AUTO_UI][i].len);
}

/* only commands whose bytes changed are sent; called with td->lock held */
static void td4100_mdnie_apply(struct td4100 *td)
{
	const struct td4100_mdnie_cmd *t = td4100_mdnie[td4100_mdnie_table(td)];
	u8 buf[TD4100_MDNIE_MAXLEN];
	int i, k;

	if (!td->enabled)
		return;		/* td4100_enable() does it */

	for (i = 0; i < TD4100_MDNIE_CMDS; i++) {
		memcpy(buf, t[i].data, t[i].len);
		if (buf[0] == 0xC8 && (td->night || td->white[0] || td->white[1] ||
				       td->white[2])) {
			const u8 *g = td4100_night[td->night_level];
			int gain[3] = { 0xFC, 0xFC, 0xFC };

			if (td->night) {
				gain[1] = g[0];
				gain[2] = g[1];
			}
			buf[1] = 0x01;
			for (k = 0; k < 9; k++)		/* three sets of R, G, B */
				buf[6 + 6 * k] = gain[k % 3] *
					(0xFC + td->white[k % 3]) / 0xFC;
		}
		if (!memcmp(buf, td->sent[i], t[i].len))
			continue;
		if (!td4100_write(td, buf, t[i].len))
			memcpy(td->sent[i], buf, t[i].len);
	}
}

static ssize_t mode_show(struct device *dev, struct device_attribute *a, char *buf)
{
	struct td4100 *td = dev_get_drvdata(dev);

	return sprintf(buf, "%d\n", td->mode);
}

static ssize_t mode_store(struct device *dev, struct device_attribute *a,
			  const char *buf, size_t n)
{
	struct td4100 *td = dev_get_drvdata(dev);
	int v;

	if (kstrtoint(buf, 0, &v) || v < 0 || v > 5)
		return -EINVAL;
	mutex_lock(&td->lock);
	td->mode = v;
	td4100_mdnie_apply(td);
	mutex_unlock(&td->lock);
	return n;
}
static DEVICE_ATTR_RW(mode);

static ssize_t scenario_show(struct device *dev, struct device_attribute *a, char *buf)
{
	struct td4100 *td = dev_get_drvdata(dev);

	return sprintf(buf, "%d\n", td->scenario);
}

static ssize_t scenario_store(struct device *dev, struct device_attribute *a,
			      const char *buf, size_t n)
{
	struct td4100 *td = dev_get_drvdata(dev);
	int v;

	if (kstrtoint(buf, 0, &v) || v < 0)
		return -EINVAL;
	mutex_lock(&td->lock);
	td->scenario = v;
	td4100_mdnie_apply(td);
	mutex_unlock(&td->lock);
	return n;
}
static DEVICE_ATTR_RW(scenario);

static ssize_t night_mode_show(struct device *dev, struct device_attribute *a, char *buf)
{
	struct td4100 *td = dev_get_drvdata(dev);

	return sprintf(buf, "%d %d\n", td->night, td->night_level);
}

/* "<on> <strength>": 0..10 set by hand, 11..101 chosen by the adaptive mode */
static ssize_t night_mode_store(struct device *dev, struct device_attribute *a,
				const char *buf, size_t n)
{
	struct td4100 *td = dev_get_drvdata(dev);
	int on, level = 5;

	if (sscanf(buf, "%d %d", &on, &level) < 1)
		return -EINVAL;
	if (level > 10)
		level = (level - 11) / 9;
	mutex_lock(&td->lock);
	td->night = !!on;
	td->night_level = clamp(level, 0, 10);
	td4100_mdnie_apply(td);
	mutex_unlock(&td->lock);
	return n;
}
static DEVICE_ATTR_RW(night_mode);

static ssize_t whiteRGB_show(struct device *dev, struct device_attribute *a, char *buf)
{
	struct td4100 *td = dev_get_drvdata(dev);

	return sprintf(buf, "%d %d %d\n", td->white[0], td->white[1], td->white[2]);
}

/* "<red> <green> <blue>": how much less of each, 0..-250 */
static ssize_t whiteRGB_store(struct device *dev, struct device_attribute *a,
			      const char *buf, size_t n)
{
	struct td4100 *td = dev_get_drvdata(dev);
	int w[3], i;

	if (sscanf(buf, "%d %d %d", &w[0], &w[1], &w[2]) != 3)
		return -EINVAL;
	mutex_lock(&td->lock);
	for (i = 0; i < 3; i++)
		td->white[i] = clamp(w[i], -250, 0);
	td4100_mdnie_apply(td);
	mutex_unlock(&td->lock);
	return n;
}
static DEVICE_ATTR_RW(whiteRGB);

static struct attribute *td4100_mdnie_attrs[] = {
	&dev_attr_mode.attr,
	&dev_attr_scenario.attr,
	&dev_attr_night_mode.attr,
	&dev_attr_whiteRGB.attr,
	NULL,
};
ATTRIBUTE_GROUPS(td4100_mdnie);

/* missing colour controls are not worth losing the display for */
static void td4100_mdnie_register(struct td4100 *td)
{
	struct class *cls = class_create(THIS_MODULE, "mdnie");

	if (IS_ERR(cls))
		return;
	td->mdnie = device_create_with_groups(cls, &td->dsi->dev, 0, td,
					      td4100_mdnie_groups, "mdnie");
	if (IS_ERR(td->mdnie)) {
		td->mdnie = NULL;
		class_destroy(cls);
	}
}

/* J3: off = display off + backlight IC off, the panel (and its TDDI touch) stays out of sleep */
static bool td4100_sleep;
static int __init td4100_setup_sleep(char *s)
{
	return kstrtobool(s, &td4100_sleep) ? 0 : 1;
}
__setup("j3_td4100_sleep=", td4100_setup_sleep);

static void td4100_isl98611_init(struct td4100 *td)
{
	int i, ret, fails = 0;

	if (!td->isl)
		return;
	for (i = 0; i < ARRAY_SIZE(isl98611_init); i += 2) {
		ret = i2c_smbus_write_byte_data(td->isl, isl98611_init[i],
						isl98611_init[i + 1]);
		if (ret < 0)
			fails++;
	}
	if (fails)
		dev_err(&td->dsi->dev, "isl98611: %d of %zu writes failed\n",
			fails, ARRAY_SIZE(isl98611_init) / 2);
}

static int td4100_prepare(struct drm_panel *panel)
{
	struct td4100 *td = to_td4100(panel);
	int ret;

	mutex_lock(&td->lock);
	if (td->prepared)
		goto out;

	ret = regulator_enable(td->vddi);
	if (ret)
		dev_err(&td->dsi->dev, "LCD_1P8 on failed: %d\n", ret);
	usleep_range(1000, 2000);

	td4100_isl98611_init(td);

	gpiod_direction_output(td->enp, 1);
	usleep_range(1000, 2000);
	gpiod_direction_output(td->enn, 1);
	usleep_range(10000, 11000);
	gpiod_direction_output(td->blic, 1);
	usleep_range(1000, 2000);

	td->prepared = true;
	td->need_init = true;
out:
	mutex_unlock(&td->lock);
	return 0;
}

static int td4100_enable(struct drm_panel *panel)
{
	struct td4100 *td = to_td4100(panel);
	int i;

	mutex_lock(&td->lock);
	if (td->enabled)
		goto out;

	if (td->need_init) {
		/* reset while the host holds the lanes in LP-11 */
		gpiod_direction_output(td->reset, 1);
		usleep_range(1000, 1100);
		gpiod_set_value(td->reset, 0);
		usleep_range(1000, 1100);
		gpiod_set_value(td->reset, 1);
		msleep(130);

		for (i = 0; i < ARRAY_SIZE(td4100_rev2_init); i++)
			td4100_write(td, td4100_rev2_init[i].data,
				     td4100_rev2_init[i].len);
		td4100_write_seq(td, SEQ_SLEEP_OUT);
		msleep(100);
		td->need_init = false;
		td4100_mdnie_reset(td);
	} else if (!td4100_sleep) {
		/* J3: only the display and the backlight were off */
		gpiod_direction_output(td->blic, 1);
		usleep_range(1000, 2000);
		td4100_isl98611_init(td);
	} else {
		td4100_write_seq(td, SEQ_SLEEP_OUT);
		msleep(120);
	}

	msleep(40);	/* 3.18 td4100_displayon_late */
	td4100_write_seq(td, SEQ_DISPLAY_ON);
	td->enabled = true;
	td4100_mdnie_apply(td);
	td4100_set_brightness(td);
	dev_info(&td->dsi->dev, "display on, brightness %d\n",
		 td->bl->props.brightness);
out:
	mutex_unlock(&td->lock);
	return 0;
}

static int td4100_disable(struct drm_panel *panel)
{
	struct td4100 *td = to_td4100(panel);

	mutex_lock(&td->lock);
	if (!td->enabled)
		goto out;

	td4100_write_seq(td, SEQ_DISPLAY_OFF);
	msleep(20);
	if (td4100_sleep) {
		td4100_write_seq(td, SEQ_SLEEP_IN);
		msleep(90);
	} else {
		gpiod_direction_output(td->blic, 0);	/* J3: backlight off, panel awake */
	}
	td->enabled = false;
	dev_info(&td->dsi->dev, "display off\n");
out:
	mutex_unlock(&td->lock);
	return 0;
}

static int td4100_unprepare(struct drm_panel *panel)
{
	struct td4100 *td = to_td4100(panel);

	mutex_lock(&td->lock);
	if (!td->prepared)
		goto out;

	usleep_range(5000, 6000);
	gpiod_direction_output(td->enn, 0);
	usleep_range(5000, 6000);
	gpiod_direction_output(td->enp, 0);
	usleep_range(15000, 16000);
	gpiod_direction_output(td->reset, 0);
	usleep_range(5000, 6000);
	gpiod_direction_output(td->blic, 0);
	usleep_range(10000, 11000);
	regulator_disable(td->vddi);

	td->prepared = false;
	td->need_init = true;
	dev_info(&td->dsi->dev, "power off\n");
out:
	mutex_unlock(&td->lock);
	return 0;
}

static const struct drm_panel_funcs td4100_funcs = {
	.prepare	= td4100_prepare,
	.enable		= td4100_enable,
	.disable	= td4100_disable,
	.unprepare	= td4100_unprepare,
};

static int td4100_bl_update_status(struct backlight_device *bl)
{
	struct td4100 *td = bl_get_data(bl);

	mutex_lock(&td->lock);
	if (td->enabled)
		td4100_set_brightness(td);
	mutex_unlock(&td->lock);
	return 0;
}

static const struct backlight_ops td4100_bl_ops = {
	.update_status	= td4100_bl_update_status,
};

static int td4100_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct backlight_properties props = {
		.type		= BACKLIGHT_RAW,
		.max_brightness	= TD4100_UI_MAX_BRIGHTNESS,
		.brightness	= TD4100_UI_DEFAULT_BRIGHTNESS,
	};
	struct device_node *np;
	struct td4100 *td;
	u32 rev = 2;
	int ret;

	td = devm_kzalloc(dev, sizeof(*td), GFP_KERNEL);
	if (!td)
		return -ENOMEM;
	td->dsi = dsi;
	mutex_init(&td->lock);
	mipi_dsi_set_drvdata(dsi, td);
	td->mode = 4;
	td4100_mdnie_reset(td);

	of_property_read_u32(dev->of_node, "samsung,rev", &rev);
	if (rev < 2)
		dev_warn(dev, "panel rev %u: only the rev >= 2 init table is ported\n", rev);

	td->vddi = devm_regulator_get(dev, "vddi");
	if (IS_ERR(td->vddi))
		return PTR_ERR(td->vddi);
	td->reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(td->reset))
		return PTR_ERR(td->reset);
	td->enp = devm_gpiod_get(dev, "enp", GPIOD_ASIS);
	if (IS_ERR(td->enp))
		return PTR_ERR(td->enp);
	td->enn = devm_gpiod_get(dev, "enn", GPIOD_ASIS);
	if (IS_ERR(td->enn))
		return PTR_ERR(td->enn);
	td->blic = devm_gpiod_get(dev, "blic", GPIOD_ASIS);
	if (IS_ERR(td->blic))
		return PTR_ERR(td->blic);

	np = of_parse_phandle(dev->of_node, "samsung,blic", 0);
	if (np) {
		td->isl = of_find_i2c_device_by_node(np);
		of_node_put(np);
		if (!td->isl)
			return -EPROBE_DEFER;	/* I2C bus not probed yet */
	} else {
		dev_warn(dev, "no samsung,blic: ISL98611 left at its reset values\n");
	}

	/* S-Boot lit the panel: start enabled, hold a vddi reference to balance */
	if (gpiod_get_value(td->reset) && gpiod_get_value(td->enp)) {
		ret = regulator_enable(td->vddi);
		if (ret)
			return ret;
		td->prepared = td->enabled = true;
	}

	td->bl = devm_backlight_device_register(dev, "panel", dev, td,
						&td4100_bl_ops, &props);
	if (IS_ERR(td->bl)) {
		ret = PTR_ERR(td->bl);
		goto err_reg;
	}

	drm_panel_init(&td->panel);
	td->panel.dev = dev;
	td->panel.funcs = &td4100_funcs;
	ret = drm_panel_add(&td->panel);
	if (ret)
		goto err_reg;

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST;
	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&td->panel);
		goto err_reg;
	}

	td4100_mdnie_register(td);

	dev_info(dev, "TD4100 rev %u, %s, isl98611 %s\n", rev,
		 td->enabled ? "lit by the bootloader" : "off",
		 td->isl ? dev_name(&td->isl->dev) : "none");
	return 0;

err_reg:
	if (td->prepared)
		regulator_disable(td->vddi);
	if (td->isl)
		put_device(&td->isl->dev);
	return ret;
}

static int td4100_remove(struct mipi_dsi_device *dsi)
{
	struct td4100 *td = mipi_dsi_get_drvdata(dsi);

	if (td->mdnie) {
		struct class *cls = td->mdnie->class;

		device_unregister(td->mdnie);
		class_destroy(cls);
	}
	mipi_dsi_detach(dsi);
	drm_panel_remove(&td->panel);
	if (td->isl)
		put_device(&td->isl->dev);
	return 0;
}

static const struct of_device_id td4100_of_match[] = {
	{ .compatible = "samsung,td4100-j3y17" },
	{ }
};
MODULE_DEVICE_TABLE(of, td4100_of_match);

static struct mipi_dsi_driver td4100_driver = {
	.probe	= td4100_probe,
	.remove	= td4100_remove,
	.driver	= {
		.name		= "panel-samsung-td4100-j3y17",
		.of_match_table	= td4100_of_match,
	},
};
module_mipi_dsi_driver(td4100_driver);

MODULE_DESCRIPTION("Galaxy J3 2017 TD4100 LCD panel");
MODULE_LICENSE("GPL v2");
