// SPDX-License-Identifier: GPL-2.0-only
/* ArtInChip D213 USB1 host PHY shared by EHCI and OHCI */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset.h>

#define D213_USB1_REXT		0x4c
#define D213_REXT_ENABLE	BIT(8)
#define D213_REXT_VALUE		GENMASK(7, 0)
#define D213_REXT_DEFAULT	0x40
#define D213_ULPI_BYPASS	BIT(0)

struct d213_usb_phy {
	void __iomem *mode;
	struct regmap *syscfg;
	struct clk *clk;
	struct reset_control *rst;
};

static int d213_usb_phy_power_on(struct phy *phy)
{
	struct d213_usb_phy *priv = phy_get_drvdata(phy);
	int ret;

	/* USB1 is host-only. Leave the USB0 role switch and trim alone. */
	ret = regmap_update_bits(priv->syscfg, D213_USB1_REXT,
				 D213_REXT_ENABLE | D213_REXT_VALUE,
				 D213_REXT_ENABLE | D213_REXT_DEFAULT);
	if (ret)
		return ret;

	ret = clk_prepare_enable(priv->clk);
	if (ret)
		return ret;

	ret = reset_control_deassert(priv->rst);
	if (ret) {
		clk_disable_unprepare(priv->clk);
		return ret;
	}

	/* Select the integrated UTMI interface, retaining the tuning bits. */
	writel(readl(priv->mode) | D213_ULPI_BYPASS, priv->mode);

	return 0;
}

static int d213_usb_phy_power_off(struct phy *phy)
{
	struct d213_usb_phy *priv = phy_get_drvdata(phy);
	int ret;

	ret = reset_control_assert(priv->rst);
	if (ret)
		return ret;

	clk_disable_unprepare(priv->clk);
	return 0;
}

static const struct phy_ops d213_usb_phy_ops = {
	.power_on = d213_usb_phy_power_on,
	.power_off = d213_usb_phy_power_off,
	.owner = THIS_MODULE,
};

static int d213_usb_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	struct d213_usb_phy *priv;
	struct phy *phy;

	priv = devm_kzalloc_obj(dev, *priv);
	if (!priv)
		return -ENOMEM;

	priv->mode = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->mode))
		return PTR_ERR(priv->mode);

	priv->syscfg = syscon_regmap_lookup_by_phandle(dev->of_node, "artinchip,syscfg");
	if (IS_ERR(priv->syscfg))
		return dev_err_probe(dev, PTR_ERR(priv->syscfg), "cannot get SYSCFG\n");

	priv->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(priv->clk))
		return dev_err_probe(dev, PTR_ERR(priv->clk), "cannot get PHY clock\n");

	priv->rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(priv->rst))
		return dev_err_probe(dev, PTR_ERR(priv->rst), "cannot get PHY reset\n");

	phy = devm_phy_create(dev, NULL, &d213_usb_phy_ops);
	if (IS_ERR(phy))
		return PTR_ERR(phy);

	phy_set_drvdata(phy, priv);
	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);

	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id d213_usb_phy_of_match[] = {
	{ .compatible = "artinchip,d213-usb1-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, d213_usb_phy_of_match);

static struct platform_driver d213_usb_phy_driver = {
	.probe = d213_usb_phy_probe,
	.driver = {
		.name = "d213-usb1-phy",
		.of_match_table = d213_usb_phy_of_match,
	},
};
module_platform_driver(d213_usb_phy_driver);

MODULE_DESCRIPTION("ArtInChip D213 USB1 host PHY driver");
MODULE_LICENSE("GPL");
