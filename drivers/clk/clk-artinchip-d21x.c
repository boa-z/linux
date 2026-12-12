// SPDX-License-Identifier: GPL-2.0-only
/* ArtInChip D21x peripheral clocks and resets */
#include <linux/bitfield.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/platform_device.h>
#include <linux/reset-controller.h>
#include <dt-bindings/clock/artinchip,d213-cmu.h>

#define PLL_INT1	0x004
#define PLL_FRA0	0x020
#define FRA0_CFG	0x060
#define AHB0		0x110
#define APB0		0x120
#define PLL_OUT		BIT(20)
#define PLL_M_ENABLE	BIT(19)
#define PLL_N		GENMASK(15, 8)
#define PLL_M		GENMASK(5, 4)
#define PLL_P		BIT(0)
#define PLL_FRAC_ENABLE	BIT(20)
#define PLL_FRAC	GENMASK(16, 0)
#define RESET_N		BIT(13)

static const u16 d21x_regs[] = {
	[D213_GPIO] = 0x83c,
	[D213_UART0] = 0x840,
	[D213_SPI0] = 0x460,
	[D213_DMA] = 0x410,
	[D213_SDMC1] = 0x474,
};

struct d21x_cmu {
	struct reset_controller_dev rc;
	void __iomem *base;
	spinlock_t lock;
};

static int d21x_reset_set(struct reset_controller_dev *rc, unsigned long id, bool assert)
{
	struct d21x_cmu *cmu = container_of(rc, struct d21x_cmu, rc);
	void __iomem *reg;
	unsigned long flags;
	u32 val;

	if (id >= ARRAY_SIZE(d21x_regs) || !d21x_regs[id])
		return -EINVAL;
	reg = cmu->base + d21x_regs[id];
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

static int d21x_reset_status(struct reset_controller_dev *rc, unsigned long id)
{
	struct d21x_cmu *cmu = container_of(rc, struct d21x_cmu, rc);

	if (id >= ARRAY_SIZE(d21x_regs) || !d21x_regs[id])
		return -EINVAL;
	return !(readl(cmu->base + d21x_regs[id]) & RESET_N);
}

static const struct reset_control_ops d21x_reset_ops = {
	.status = d21x_reset_status,
	.assert = d21x_assert,
	.deassert = d21x_deassert,
};

/* The PLLs and system bus clocks are shared with firmware and DDR. */
struct d21x_pll {
	struct clk_hw hw;
	void __iomem *gen;
	void __iomem *frac;
};

static unsigned long d21x_pll_recalc_rate(struct clk_hw *hw,
					  unsigned long parent_rate)
{
	struct d21x_pll *pll = container_of(hw, struct d21x_pll, hw);
	u32 gen = readl(pll->gen);
	u32 mult, div, frac;

	if (!(gen & PLL_OUT))
		return parent_rate;

	mult = FIELD_GET(PLL_N, gen) + 1;
	div = FIELD_GET(PLL_P, gen) + 1;
	if (gen & PLL_M_ENABLE)
		div *= FIELD_GET(PLL_M, gen) + 1;
	if (pll->frac) {
		frac = readl(pll->frac);
		if (frac & PLL_FRAC_ENABLE) {
			mult = mult * PLL_FRAC + FIELD_GET(PLL_FRAC, frac);
			div *= PLL_FRAC;
		}
	}

	return mul_u64_u32_div(parent_rate, mult, div);
}

static const struct clk_ops d21x_pll_ops = {
	.recalc_rate = d21x_pll_recalc_rate,
};

static struct clk_hw *d21x_pll(struct device *dev, const char *name,
			       void __iomem *gen, void __iomem *frac)
{
	const struct clk_parent_data osc = { .index = 0 };
	struct clk_init_data init = {
		.name = name,
		.ops = &d21x_pll_ops,
		.flags = CLK_GET_RATE_NOCACHE,
		.parent_data = &osc,
		.num_parents = 1,
	};
	struct d21x_pll *pll;
	int ret;

	pll = devm_kzalloc(dev, sizeof(*pll), GFP_KERNEL);
	if (!pll)
		return ERR_PTR(-ENOMEM);
	pll->gen = gen;
	pll->frac = frac;
	pll->hw.init = &init;
	ret = devm_clk_hw_register(dev, &pll->hw);
	if (ret)
		return ERR_PTR(ret);

	return &pll->hw;
}

static struct clk_hw *d21x_bus(struct device *dev, struct clk_hw *int1,
			       void __iomem *reg, const char *div, const char *name)
{
	struct clk_parent_data parents[2] = { { .index = 0 }, {} };
	struct clk_hw *hw;

	/* Only the PLL path goes through the five-bit divider. */
	hw = devm_clk_hw_register_divider_parent_hw(dev, div, int1, CLK_GET_RATE_NOCACHE,
						    reg, 0, 5, CLK_DIVIDER_READ_ONLY, NULL);
	if (IS_ERR(hw))
		return hw;
	parents[1].hw = hw;
	return devm_clk_hw_register_mux_parent_data_table(dev, name, parents,
			ARRAY_SIZE(parents), 0, reg, 8, 1, CLK_MUX_READ_ONLY, NULL, NULL);
}

static struct clk_hw *d21x_module(struct device *dev, struct d21x_cmu *cmu,
				  struct clk_hw *parent, unsigned int id,
				  const char *div, const char *bus, const char *name)
{
	void __iomem *reg = cmu->base + d21x_regs[id];
	struct clk_hw *hw;

	hw = devm_clk_hw_register_divider_parent_hw(dev, div, parent, 0, reg, 0, 5,
						   0, &cmu->lock);
	if (IS_ERR(hw))
		return hw;
	hw = devm_clk_hw_register_gate_parent_hw(dev, bus, hw, CLK_SET_RATE_PARENT,
						 reg, 12, 0, &cmu->lock);
	if (IS_ERR(hw))
		return hw;
	return devm_clk_hw_register_gate_parent_hw(dev, name, hw, CLK_SET_RATE_PARENT,
						   reg, 8, 0, &cmu->lock);
}

static int d21x_cmu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_hw *int1, *fra0, *apb, *ahb;
	struct clk_hw_onecell_data *data;
	struct d21x_cmu *cmu;
	unsigned int i;
	int ret;

	cmu = devm_kzalloc(dev, sizeof(*cmu), GFP_KERNEL);
	data = devm_kzalloc(dev, struct_size(data, hws, ARRAY_SIZE(d21x_regs)), GFP_KERNEL);
	if (!cmu || !data)
		return -ENOMEM;
	spin_lock_init(&cmu->lock);
	cmu->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(cmu->base))
		return PTR_ERR(cmu->base);

	int1 = d21x_pll(dev, "pll-int1", cmu->base + PLL_INT1, NULL);
	if (IS_ERR(int1))
		return PTR_ERR(int1);
	fra0 = d21x_pll(dev, "pll-fra0", cmu->base + PLL_FRA0, cmu->base + FRA0_CFG);
	if (IS_ERR(fra0))
		return PTR_ERR(fra0);
	apb = d21x_bus(dev, int1, cmu->base + APB0, "apb0-div", "apb0");
	if (IS_ERR(apb))
		return PTR_ERR(apb);
	ahb = d21x_bus(dev, int1, cmu->base + AHB0, "ahb0-div", "ahb0");
	if (IS_ERR(ahb))
		return PTR_ERR(ahb);

	data->num = ARRAY_SIZE(d21x_regs);
	data->hws[D213_DMA] = devm_clk_hw_register_gate_parent_hw(dev, "dma", ahb, 0,
			cmu->base + d21x_regs[D213_DMA], 12, 0, &cmu->lock);
	data->hws[D213_SDMC1] = d21x_module(dev, cmu, fra0, D213_SDMC1, "sdmc1-div",
					   "sdmc1-bus", "sdmc1");
	data->hws[D213_GPIO] = devm_clk_hw_register_gate_parent_hw(dev, "gpio", apb, 0,
			cmu->base + d21x_regs[D213_GPIO], 12, 0, &cmu->lock);
	data->hws[D213_UART0] = d21x_module(dev, cmu, int1, D213_UART0, "uart0-div",
					   "uart0-bus", "uart0");
	data->hws[D213_SPI0] = d21x_module(dev, cmu, fra0, D213_SPI0, "spi0-div",
					  "spi0-bus", "spi0");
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
	{ .compatible = "artinchip,d213-cmu" },
	{ }
};

static struct platform_driver d21x_cmu_driver = {
	.probe = d21x_cmu_probe,
	.driver = {
		.name = "artinchip-d21x-cmu",
		.of_match_table = d21x_cmu_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(d21x_cmu_driver);
