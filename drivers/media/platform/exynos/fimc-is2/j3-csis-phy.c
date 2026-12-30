// SPDX-License-Identifier: GPL-2.0
/*
 * MIPI CSIS D-PHY switch of the Exynos 7570 (two receivers), after the stock 3.18 drivers/phy/phy-exynos-mipi.c.
 *
 * PMU isolation 0x070C belongs to the block that is shared with the display's DSI transmitter. The display driver of
 * this kernel owns that bit, so it is only ever set here, never cleared: clearing it would switch the panel link off.
 * The reset bits are in the ISP system registers and need the ISP power domain, which the sensor device holds while
 * its PHY is used.
 */
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>

#define J3_CSIS_PHYS		2
#define J3_ISO_BYPASS		BIT(0)
#define J3_ISO_SHARED_DSI	0x070C

struct j3_csis_phy {
	struct device *dev;
	void __iomem *reset;
	struct regmap *pmu;
	spinlock_t lock;
	struct j3_csis_phy_desc {
		struct j3_csis_phy *parent;
		struct phy *phy;
		u32 iso;
		u32 rst;
	} phys[J3_CSIS_PHYS];
};

static void j3_csis_phy_reset(struct j3_csis_phy *st, u32 bit, bool release)
{
	u32 val = readl(st->reset) & ~BIT(bit);

	writel(val, st->reset);
	if (release)
		writel(val | BIT(bit), st->reset);
}

static int j3_csis_phy_power_on(struct phy *phy)
{
	struct j3_csis_phy_desc *desc = phy_get_drvdata(phy);
	struct j3_csis_phy *st = desc->parent;
	unsigned long flags;
	u32 val;
	int ret;

	/* J3 guard */
	if (!j3is_power_ok("phy on"))
		return -EIO;
	ret = regmap_update_bits(st->pmu, desc->iso, J3_ISO_BYPASS, J3_ISO_BYPASS);
	if (ret)
		return ret;
	spin_lock_irqsave(&st->lock, flags);
	j3_csis_phy_reset(st, desc->rst, true);
	val = readl(st->reset);
	spin_unlock_irqrestore(&st->lock, flags);
	pr_info("j3cam: phy reset register %08x\n", val);
	return val & BIT(desc->rst) ? 0 : -EIO;
}

static int j3_csis_phy_power_off(struct phy *phy)
{
	struct j3_csis_phy_desc *desc = phy_get_drvdata(phy);
	struct j3_csis_phy *st = desc->parent;
	unsigned long flags;

	if (j3is_power_ok("phy off")) {
		spin_lock_irqsave(&st->lock, flags);
		j3_csis_phy_reset(st, desc->rst, false);
		spin_unlock_irqrestore(&st->lock, flags);
	}
	if (desc->iso == J3_ISO_SHARED_DSI)
		return 0;
	return regmap_update_bits(st->pmu, desc->iso, J3_ISO_BYPASS, 0);
}

static const struct phy_ops j3_csis_phy_ops = {
	.power_on	= j3_csis_phy_power_on,
	.power_off	= j3_csis_phy_power_off,
	.owner		= THIS_MODULE,
};

static struct phy *j3_csis_phy_xlate(struct device *dev, struct of_phandle_args *args)
{
	struct j3_csis_phy *st = dev_get_drvdata(dev);

	if (args->args_count < 1 || args->args[0] >= J3_CSIS_PHYS)
		return ERR_PTR(-ENODEV);
	return st->phys[args->args[0]].phy;
}

static int j3_csis_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	u32 iso[J3_CSIS_PHYS], rst[J3_CSIS_PHYS];
	struct phy_provider *provider;
	struct j3_csis_phy *st;
	struct resource *res;
	int i, ret;

	st = devm_kzalloc(dev, sizeof(*st), GFP_KERNEL);
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!st || !res)
		return st ? -EINVAL : -ENOMEM;
	st->dev = dev;
	spin_lock_init(&st->lock);
	st->reset = devm_ioremap(dev, res->start, resource_size(res));
	if (!st->reset)
		return -ENOMEM;
	st->pmu = syscon_regmap_lookup_by_phandle(dev->of_node, "samsung,pmu-syscon");
	if (IS_ERR(st->pmu))
		return PTR_ERR(st->pmu);
	ret = of_property_read_u32_array(dev->of_node, "isolation", iso, J3_CSIS_PHYS);
	if (!ret)
		ret = of_property_read_u32_array(dev->of_node, "reset", rst, J3_CSIS_PHYS);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, st);
	for (i = 0; i < J3_CSIS_PHYS; i++) {
		struct j3_csis_phy_desc *desc = &st->phys[i];

		desc->parent = st;
		desc->iso = iso[i];
		desc->rst = rst[i];
		desc->phy = devm_phy_create(dev, NULL, &j3_csis_phy_ops);
		if (IS_ERR(desc->phy))
			return PTR_ERR(desc->phy);
		phy_set_drvdata(desc->phy, desc);
	}
	provider = devm_of_phy_provider_register(dev, j3_csis_phy_xlate);
	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id j3_csis_phy_match[] = {
	{ .compatible = "samsung,exynos7570-mipi-phy-csis" },
	{},
};

static struct platform_driver j3_csis_phy_driver = {
	.probe	= j3_csis_phy_probe,
	.driver	= {
		.name			= "j3-csis-phy",
		.of_match_table		= j3_csis_phy_match,
		.suppress_bind_attrs	= true,
	},
};
module_platform_driver(j3_csis_phy_driver);
