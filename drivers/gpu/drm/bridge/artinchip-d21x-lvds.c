// SPDX-License-Identifier: GPL-2.0-only
/* ArtInChip D21x single-link LVDS serializer */

#include <linux/clk.h>
#include <linux/io.h>
#include <linux/media-bus-format.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_panel.h>
#include <drm/drm_print.h>

#define SYSCFG_LDO30_CFG	0x20
#define LVDS_IBIAS(link)	BIT(18 - (link))

#define LVDS_CTRL		0x00
#define LVDS_VESA_24		0
#define LVDS_JEIDA_24		BIT(8)
#define LVDS_JEIDA_18		BIT(9)
#define LVDS_LINK_1		BIT(4)
#define LVDS_SYNC		BIT(1)
#define LVDS_ENABLE		BIT(0)
#define LVDS_SWAP(link)		(0x20 + (link) * 4)
#define LVDS_SWAP_DEFAULT	0x43210 /* D0, D1, D2, clock, D3 */
#define LVDS_POL(link)		(0x28 + (link) * 4)
#define LVDS_PHY(link)		(0x30 + (link) * 4)
#define LVDS_PHY_BIAS		BIT(7)
#define LVDS_PHY_LDO		BIT(6)
#define LVDS_PHY_CMV_1430MV	(3 << 4)
#define LVDS_PHY_SLOPE_1200UA	(2 << 2)
#define LVDS_PHY_DIFF_350MV	2

struct d21x_lvds {
	struct drm_bridge bridge;
	struct drm_bridge *next;
	struct clk *clk;
	struct regmap *syscfg;
	struct reset_control *rst;
	void __iomem *regs;
	unsigned int link;
	bool enabled;
};

static inline struct d21x_lvds *to_d21x_lvds(struct drm_bridge *bridge)
{
	return container_of(bridge, struct d21x_lvds, bridge);
}

static int d21x_lvds_attach(struct drm_bridge *bridge, struct drm_encoder *encoder,
			    enum drm_bridge_attach_flags flags)
{
	return drm_bridge_attach(encoder, to_d21x_lvds(bridge)->next, bridge, flags);
}

static int d21x_lvds_mapping(u32 fmt)
{
	switch (fmt) {
	case MEDIA_BUS_FMT_RGB888_1X7X4_SPWG:
		return LVDS_VESA_24;
	case MEDIA_BUS_FMT_RGB888_1X7X4_JEIDA:
		return LVDS_JEIDA_24;
	case MEDIA_BUS_FMT_RGB666_1X7X3_SPWG:
		return LVDS_JEIDA_18;
	default:
		return -EINVAL;
	}
}

static int d21x_lvds_check(struct drm_bridge *bridge,
			   struct drm_bridge_state *state,
			   struct drm_crtc_state *crtc_state,
			   struct drm_connector_state *conn_state)
{
	const struct drm_display_info *info = &conn_state->connector->display_info;
	u32 format = state->output_bus_cfg.format;

	/* A panel bridge may leave negotiation to the connector. */
	if (format == MEDIA_BUS_FMT_FIXED && info->num_bus_formats)
		format = info->bus_formats[0];
	if (d21x_lvds_mapping(format) < 0)
		return -EINVAL;

	state->output_bus_cfg.format = format;
	state->input_bus_cfg.format = MEDIA_BUS_FMT_RGB888_1X24;
	return 0;
}

static void d21x_lvds_enable(struct drm_bridge *bridge,
			     struct drm_atomic_commit *commit)
{
	struct d21x_lvds *lvds = to_d21x_lvds(bridge);
	struct drm_bridge_state *state = drm_atomic_get_new_bridge_state(commit, bridge);
	u32 ctrl = d21x_lvds_mapping(state->output_bus_cfg.format) | LVDS_SYNC;
	int ret;

	/* Only change the bias for the connected link in the shared LDO. */
	ret = regmap_set_bits(lvds->syscfg, SYSCFG_LDO30_CFG, LVDS_IBIAS(lvds->link));
	if (ret) {
		drm_err(bridge->dev, "LVDS bias enable failed: %d\n", ret);
		return;
	}

	/* The CMU derives the serializer and pixel rates together. */
	ret = reset_control_deassert(lvds->rst);
	if (ret) {
		drm_err(bridge->dev, "LVDS reset deassert failed: %d\n", ret);
		return;
	}
	ret = clk_prepare_enable(lvds->clk);
	if (ret) {
		reset_control_assert(lvds->rst);
		drm_err(bridge->dev, "LVDS clock enable failed: %d\n", ret);
		return;
	}

	if (lvds->link)
		ctrl |= LVDS_LINK_1;
	writel(ctrl, lvds->regs + LVDS_CTRL);
	writel(LVDS_SWAP_DEFAULT, lvds->regs + LVDS_SWAP(lvds->link));
	writel(0, lvds->regs + LVDS_POL(lvds->link));
	writel(LVDS_PHY_BIAS | LVDS_PHY_LDO | LVDS_PHY_CMV_1430MV |
	       LVDS_PHY_SLOPE_1200UA | LVDS_PHY_DIFF_350MV,
	       lvds->regs + LVDS_PHY(lvds->link));
	writel(ctrl | LVDS_ENABLE, lvds->regs + LVDS_CTRL);
	lvds->enabled = true;
}

static void d21x_lvds_disable(struct drm_bridge *bridge,
			      struct drm_atomic_commit *commit)
{
	struct d21x_lvds *lvds = to_d21x_lvds(bridge);

	if (!lvds->enabled)
		return;

	writel(0, lvds->regs + LVDS_CTRL);
	writel(0, lvds->regs + LVDS_PHY(lvds->link));
	readl(lvds->regs + LVDS_CTRL);
	clk_disable_unprepare(lvds->clk);
	reset_control_assert(lvds->rst);
	lvds->enabled = false;
}

static const struct drm_bridge_funcs d21x_lvds_funcs = {
	.attach = d21x_lvds_attach,
	.atomic_create_state = drm_atomic_helper_bridge_create_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.atomic_check = d21x_lvds_check,
	.atomic_pre_enable = d21x_lvds_enable,
	.atomic_disable = d21x_lvds_disable,
};

static int d21x_lvds_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct d21x_lvds *lvds;
	unsigned int port = 0, i;

	for (i = 1; i <= 2; i++) {
		struct device_node *remote = of_graph_get_remote_node(dev->of_node, i, 0);

		if (!remote)
			continue;
		of_node_put(remote);
		if (port)
			return dev_err_probe(dev, -EOPNOTSUPP, "Only single-link LVDS supported\n");
		port = i;
	}
	if (!port)
		return dev_err_probe(dev, -ENODEV, "No LVDS output connected\n");

	lvds = devm_drm_bridge_alloc(dev, struct d21x_lvds, bridge, &d21x_lvds_funcs);
	if (IS_ERR(lvds))
		return PTR_ERR(lvds);

	lvds->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(lvds->regs))
		return PTR_ERR(lvds->regs);

	lvds->syscfg = syscon_regmap_lookup_by_phandle(dev->of_node, "artinchip,syscfg");
	if (IS_ERR(lvds->syscfg))
		return dev_err_probe(dev, PTR_ERR(lvds->syscfg), "Missing LVDS bias control\n");

	lvds->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(lvds->clk))
		return dev_err_probe(dev, PTR_ERR(lvds->clk), "Missing LVDS clock\n");

	lvds->rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(lvds->rst))
		return dev_err_probe(dev, PTR_ERR(lvds->rst), "Missing LVDS reset\n");

	lvds->link = port - 1;
	lvds->next = devm_drm_of_get_bridge(dev, dev->of_node, port, 0);
	if (IS_ERR(lvds->next))
		return dev_err_probe(dev, PTR_ERR(lvds->next), "Cannot find LVDS sink\n");

	lvds->bridge.of_node = dev->of_node;
	lvds->bridge.type = DRM_MODE_CONNECTOR_LVDS;
	return devm_drm_bridge_add(dev, &lvds->bridge);
}

static const struct of_device_id d21x_lvds_match[] = {
	{ .compatible = "artinchip,d213-lvds" },
	{ }
};
MODULE_DEVICE_TABLE(of, d21x_lvds_match);

static struct platform_driver d21x_lvds_driver = {
	.probe = d21x_lvds_probe,
	.driver = {
		.name = "artinchip-d21x-lvds",
		.of_match_table = d21x_lvds_match,
	},
};
module_platform_driver(d21x_lvds_driver);

MODULE_DESCRIPTION("ArtInChip D21x LVDS serializer");
MODULE_LICENSE("GPL");
