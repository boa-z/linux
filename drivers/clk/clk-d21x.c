// SPDX-License-Identifier: GPL-2.0-only
/* ArtInChip D21x peripheral clocks and resets */
#include <linux/bitfield.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/platform_device.h>
#include <linux/reset-controller.h>
#include <dt-bindings/clock/artinchip,d21x-cmu.h>

#define PLL_INT1	0x004
#define PLL_FRA0	0x020
#define FRA0_CFG	0x060
#define AHB0		0x110
#define APB0		0x120
#define RESET_N		BIT(13)

static const u16 d21x_regs[] = {
	[D21X_GPIO] = 0x83c,
	[D21X_UART0] = 0x840,
	[D21X_SPI0] = 0x460,
	[D21X_DMA] = 0x410,
	[D21X_SDMC1] = 0x474,
};

struct d21x_cmu {
	struct reset_controller_dev rc;
	void __iomem *base;
	spinlock_t lock;
};

static int d21x_reset_set(struct reset_controller_dev *rc, unsigned long id, bool assert)
{
	struct d21x_cmu *cmu = container_of(rc, struct d21x_cmu, rc);
	void __iomem *reg = cmu->base + d21x_regs[id];
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&cmu->lock, flags);
	val = readl(reg);
	writel(assert ? val & ~RESET_N : val | RESET_N, reg);
	spin_unlock_irqrestore(&cmu->lock, flags);
	return 0;
}

static int d21x_assert(struct reset_controller_dev *rc, unsigned long id)
{
	return d21x_reset_set(rc, id, true);
}

static int d21x_deassert(struct reset_controller_dev *rc, unsigned long id)
{
	return d21x_reset_set(rc, id, false);
}

static const struct reset_control_ops d21x_reset_ops = {
	.assert = d21x_assert,
	.deassert = d21x_deassert,
};

/* The shared PLLs and APB source are programmed once by the first stage. */
static struct clk_hw *d21x_pll(struct device *dev, const char *name, u32 gen, u32 frac)
{
	u32 mult = 1, div = 1;

	if (gen & BIT(20)) {
		mult = FIELD_GET(GENMASK(15, 8), gen) + 1;
		div = (FIELD_GET(GENMASK(5, 4), gen) + 1) * ((gen & BIT(0)) + 1);
		if (frac & BIT(20)) {
			mult = mult * GENMASK(16, 0) + FIELD_GET(GENMASK(16, 0), frac);
			div *= GENMASK(16, 0);
		}
	}
	return devm_clk_hw_register_fixed_factor_index(dev, name, 0, 0, mult, div);
}

static struct clk_hw *d21x_module(struct device *dev, struct d21x_cmu *cmu,
				  struct clk_hw *parent, unsigned int id,
				  const char *div, const char *bus, const char *name,
				  unsigned long flags)
{
	void __iomem *reg = cmu->base + d21x_regs[id];
	struct clk_hw *hw;

	hw = devm_clk_hw_register_divider_parent_hw(dev, div, parent, 0, reg, 0, 5,
						   0, &cmu->lock);
	if (IS_ERR(hw))
		return hw;
	hw = devm_clk_hw_register_gate_parent_hw(dev, bus, hw, flags | CLK_SET_RATE_PARENT,
						reg, 12, 0, &cmu->lock);
	if (IS_ERR(hw))
		return hw;
	return devm_clk_hw_register_gate_parent_hw(dev, name, hw, flags | CLK_SET_RATE_PARENT,
						   reg, 8, 0, &cmu->lock);
}

static int d21x_cmu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_hw *int1, *fra0, *apb, *ahb;
	struct clk_hw_onecell_data *data;
	struct d21x_cmu *cmu;
	unsigned int i;
	u32 val;
	int ret;

	cmu = devm_kzalloc(dev, sizeof(*cmu), GFP_KERNEL);
	data = devm_kzalloc(dev, struct_size(data, hws, ARRAY_SIZE(d21x_regs)), GFP_KERNEL);
	if (!cmu || !data)
		return -ENOMEM;
	spin_lock_init(&cmu->lock);
	cmu->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(cmu->base))
		return PTR_ERR(cmu->base);

	int1 = d21x_pll(dev, "pll-int1", readl(cmu->base + PLL_INT1), 0);
	if (IS_ERR(int1))
		return PTR_ERR(int1);
	fra0 = d21x_pll(dev, "pll-fra0", readl(cmu->base + PLL_FRA0),
			readl(cmu->base + FRA0_CFG));
	if (IS_ERR(fra0))
		return PTR_ERR(fra0);
	val = readl(cmu->base + APB0);
	if (val & BIT(8))
		apb = devm_clk_hw_register_fixed_factor_parent_hw(dev, "apb0", int1, 0,
								 1, (val & 31) + 1);
	else
		apb = devm_clk_hw_register_fixed_factor_index(dev, "apb0", 0, 0, 1, 1);
	if (IS_ERR(apb))
		return PTR_ERR(apb);

	val = readl(cmu->base + AHB0);
	if (val & BIT(8))
		ahb = devm_clk_hw_register_fixed_factor_parent_hw(dev, "ahb0", int1, 0,
								 1, (val & 31) + 1);
	else
		ahb = devm_clk_hw_register_fixed_factor_index(dev, "ahb0", 0, 0, 1, 1);
	if (IS_ERR(ahb))
		return PTR_ERR(ahb);

	data->num = ARRAY_SIZE(d21x_regs);
	data->hws[D21X_DMA] = devm_clk_hw_register_gate_parent_hw(dev, "dma", ahb, 0,
			cmu->base + d21x_regs[D21X_DMA], 12, 0, &cmu->lock);
	data->hws[D21X_SDMC1] = d21x_module(dev, cmu, fra0, D21X_SDMC1, "sdmc1-div",
					   "sdmc1-bus", "sdmc1", 0);
	data->hws[D21X_GPIO] = devm_clk_hw_register_gate_parent_hw(dev, "gpio", apb, 0,
			cmu->base + d21x_regs[D21X_GPIO], 12, 0, &cmu->lock);
	data->hws[D21X_UART0] = d21x_module(dev, cmu, int1, D21X_UART0, "uart0-div",
					   "uart0-bus", "uart0", CLK_IS_CRITICAL);
	data->hws[D21X_SPI0] = d21x_module(dev, cmu, fra0, D21X_SPI0, "spi0-div",
					  "spi0-bus", "spi0", CLK_IGNORE_UNUSED);
	for (i = 0; i < data->num; i++)
		if (IS_ERR(data->hws[i]))
			return PTR_ERR(data->hws[i]);

	cmu->rc.ops = &d21x_reset_ops;
	cmu->rc.of_node = dev->of_node;
	cmu->rc.nr_resets = data->num;
	ret = devm_reset_controller_register(dev, &cmu->rc);
	if (ret)
		return ret;
	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, data);
}

static const struct of_device_id d21x_cmu_match[] = {
	{ .compatible = "artinchip,d21x-cmu" },
	{ }
};

static struct platform_driver d21x_cmu_driver = {
	.probe = d21x_cmu_probe,
	.driver = {
		.name = "d21x-cmu",
		.of_match_table = d21x_cmu_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(d21x_cmu_driver);
