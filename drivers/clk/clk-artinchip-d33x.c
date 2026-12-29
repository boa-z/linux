// SPDX-License-Identifier: GPL-2.0-only
/* ArtInChip D33x application-domain clock and reset controller */
#include <linux/bitfield.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/platform_device.h>
#include <linux/reset-controller.h>

#include <dt-bindings/clock/artinchip,d33x-cmu.h>

#define AHB_CLK		0x110
#define WDT_CLK		0x20c
#define WRITE_CFG	0xfe8
#define WRITE_KEY	(0xa1cU << 20)
#define WRITE_GRANTED	BIT(16)
#define PLL_INT1	0xf10
#define PLL_FRA0	0xf80
#define PLL_N		GENMASK(15, 8)
#define PLL_M		GENMASK(5, 4)
#define PLL_P		BIT(0)
#define FRAC_ENABLE	BIT(20)
#define FRAC_VALUE	GENMASK(16, 0)

#define MOD_GATE	16
#define PRE_GATE	17
#define APB_GATE	20
#define AHB_GATE	21
#define RESET_N		BIT(24)

struct d33x_cmu {
	struct reset_controller_dev rc;
	struct clk_hw wdt;
	void __iomem *base;
	/* Gates, divider and reset share a register for each module. */
	spinlock_t lock;
};

struct d33x_module {
	const char *name;
	const char *div;
	const char *pre;
	const char *bus;
	u16 offset;
	u8 bus_gate;
};

#define D33X_MODULE(_name, _offset, _gate) \
	{ #_name, #_name "-div", #_name "-pre", #_name "-bus", _offset, _gate }

static const struct d33x_module d33x_modules[] = {
	[D33X_UART0] = D33X_MODULE(uart0, 0x840, APB_GATE),
	[D33X_UART1] = D33X_MODULE(uart1, 0x844, APB_GATE),
	[D33X_UART2] = D33X_MODULE(uart2, 0x848, APB_GATE),
	[D33X_UART3] = D33X_MODULE(uart3, 0x84c, APB_GATE),
	[D33X_UART4] = D33X_MODULE(uart4, 0x850, APB_GATE),
	[D33X_UART5] = D33X_MODULE(uart5, 0x854, APB_GATE),
	[D33X_UART6] = D33X_MODULE(uart6, 0x858, APB_GATE),
	[D33X_UART7] = D33X_MODULE(uart7, 0x85c, APB_GATE),
	[D33X_SPI0] = D33X_MODULE(spi0, 0x460, AHB_GATE),
	[D33X_SPI1] = D33X_MODULE(spi1, 0x464, AHB_GATE),
	[D33X_SPI2] = D33X_MODULE(spi2, 0x468, AHB_GATE),
	[D33X_SPI3] = D33X_MODULE(spi3, 0x46c, AHB_GATE),
	[D33X_SDMC0] = D33X_MODULE(sdmc0, 0x470, AHB_GATE),
	[D33X_SDMC1] = D33X_MODULE(sdmc1, 0x474, AHB_GATE),
	[D33X_SDMC2] = D33X_MODULE(sdmc2, 0x478, AHB_GATE),
	[D33X_GPIO] = { .name = "gpio", .offset = 0x83c, .bus_gate = AHB_GATE },
	[D33X_I2C0] = { .name = "i2c0", .offset = 0x960, .bus_gate = APB_GATE },
	[D33X_I2C1] = { .name = "i2c1", .offset = 0x964, .bus_gate = APB_GATE },
	[D33X_I2C2] = { .name = "i2c2", .offset = 0x968, .bus_gate = APB_GATE },
	[D33X_I2C3] = { .name = "i2c3", .offset = 0x96c, .bus_gate = APB_GATE },
	[D33X_WDT] = { .name = "wdt", .offset = WDT_CLK },
};

static int d33x_update(struct d33x_cmu *cmu, u16 offset, u32 mask, bool set)
{
	void __iomem *reg = cmu->base + offset;
	unsigned long flags;
	u32 old, val;
	int ret = 0;

	spin_lock_irqsave(&cmu->lock, flags);
	old = readl(reg);
	val = set ? old | mask : old & ~mask;
	if (val == old)
		goto out;

	/* A grant covers only the next CMU write, including reset changes. */
	if (offset == WDT_CLK) {
		writel(WRITE_KEY | offset, cmu->base + WRITE_CFG);
		if (!(readl(cmu->base + WRITE_CFG) & WRITE_GRANTED)) {
			ret = -EACCES;
			goto out;
		}
	}
	writel(val, reg);
	/* Firmware can permanently lock the watchdog clock register. */
	if (offset == WDT_CLK && ((readl(reg) ^ val) & mask))
		ret = -EACCES;
out:
	spin_unlock_irqrestore(&cmu->lock, flags);
	return ret;
}

#define WDT_GATES	(BIT(APB_GATE) | BIT(MOD_GATE))

static int d33x_wdt_enable(struct clk_hw *hw)
{
	return d33x_update(container_of(hw, struct d33x_cmu, wdt), WDT_CLK, WDT_GATES, true);
}

static void d33x_wdt_disable(struct clk_hw *hw)
{
	d33x_update(container_of(hw, struct d33x_cmu, wdt), WDT_CLK, WDT_GATES, false);
}

static int d33x_wdt_is_enabled(struct clk_hw *hw)
{
	struct d33x_cmu *cmu = container_of(hw, struct d33x_cmu, wdt);

	return (readl(cmu->base + WDT_CLK) & WDT_GATES) == WDT_GATES;
}

static const struct clk_ops d33x_wdt_ops = {
	.enable = d33x_wdt_enable,
	.disable = d33x_wdt_disable,
	.is_enabled = d33x_wdt_is_enabled,
};

static int d33x_reset_set(struct reset_controller_dev *rc, unsigned long id, bool assert)
{
	struct d33x_cmu *cmu = container_of(rc, struct d33x_cmu, rc);

	return d33x_update(cmu, d33x_modules[id].offset, RESET_N, !assert);
}

static int d33x_assert(struct reset_controller_dev *rc, unsigned long id)
{
	return d33x_reset_set(rc, id, true);
}

static int d33x_deassert(struct reset_controller_dev *rc, unsigned long id)
{
	return d33x_reset_set(rc, id, false);
}

static int d33x_reset_status(struct reset_controller_dev *rc, unsigned long id)
{
	struct d33x_cmu *cmu = container_of(rc, struct d33x_cmu, rc);

	return !(readl(cmu->base + d33x_modules[id].offset) & RESET_N);
}

static const struct reset_control_ops d33x_reset_ops = {
	.assert = d33x_assert,
	.deassert = d33x_deassert,
	.status = d33x_reset_status,
};

/* Firmware sets the shared PLLs before handing off DDR and the console. */
static struct clk_hw *d33x_pll(struct device *dev, const char *name,
			       void __iomem *reg, bool fractional)
{
	u32 val = readl(reg);
	u32 mult = FIELD_GET(PLL_N, val) + 1;
	u32 div = (FIELD_GET(PLL_M, val) + 1) * (FIELD_GET(PLL_P, val) + 1);
	u32 frac;

	if (fractional) {
		frac = readl(reg + 4);
		if (frac & FRAC_ENABLE) {
			mult = mult * FRAC_VALUE + FIELD_GET(FRAC_VALUE, frac);
			div *= FRAC_VALUE;
		}
	}
	return devm_clk_hw_register_fixed_factor_index(dev, name, 0, 0, mult, div);
}

/* The AHB source and divider are shared with firmware-owned devices. */
static struct clk_hw *d33x_ahb(struct device *dev, struct d33x_cmu *cmu, struct clk_hw *int1)
{
	u32 val = readl(cmu->base + AHB_CLK);
	u32 div = FIELD_GET(GENMASK(2, 0), val) + 1;

	if (val & BIT(12))
		return devm_clk_hw_register_fixed_factor_parent_hw(dev, "ahb", int1, 0, 1, div);
	return devm_clk_hw_register_fixed_factor_index(dev, "ahb", 0, 0, 1, 1);
}

static struct clk_hw *d33x_register_module(struct device *dev, struct d33x_cmu *cmu,
					   const struct d33x_module *mod, struct clk_hw *parent)
{
	void __iomem *reg = cmu->base + mod->offset;
	struct clk_hw *hw;

	hw = devm_clk_hw_register_divider_parent_hw(dev, mod->div, parent, 0, reg, 0, 5,
						    0, &cmu->lock);
	if (IS_ERR(hw))
		return hw;
	hw = devm_clk_hw_register_gate_parent_hw(dev, mod->bus, hw, CLK_SET_RATE_PARENT,
						 reg, mod->bus_gate, 0, &cmu->lock);
	if (IS_ERR(hw))
		return hw;
	hw = devm_clk_hw_register_gate_parent_hw(dev, mod->pre, hw, CLK_SET_RATE_PARENT,
						 reg, PRE_GATE, 0, &cmu->lock);
	if (IS_ERR(hw))
		return hw;
	return devm_clk_hw_register_gate_parent_hw(dev, mod->name, hw, CLK_SET_RATE_PARENT,
						  reg, MOD_GATE, 0, &cmu->lock);
}

static int d33x_cmu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_hw_onecell_data *data;
	struct clk_hw *int1, *fra0, *ahb, *apb;
	struct d33x_cmu *cmu;
	unsigned int i;
	int ret;

	cmu = devm_kzalloc(dev, sizeof(*cmu), GFP_KERNEL);
	data = devm_kzalloc(dev, struct_size(data, hws, ARRAY_SIZE(d33x_modules)), GFP_KERNEL);
	if (!cmu || !data)
		return -ENOMEM;
	spin_lock_init(&cmu->lock);
	cmu->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(cmu->base))
		return PTR_ERR(cmu->base);

	int1 = d33x_pll(dev, "pll-int1", cmu->base + PLL_INT1, false);
	if (IS_ERR(int1))
		return PTR_ERR(int1);
	fra0 = d33x_pll(dev, "pll-fra0", cmu->base + PLL_FRA0, true);
	if (IS_ERR(fra0))
		return PTR_ERR(fra0);

	ahb = d33x_ahb(dev, cmu, int1);
	if (IS_ERR(ahb))
		return PTR_ERR(ahb);
	apb = devm_clk_hw_register_fixed_factor_parent_hw(dev, "apb", ahb, 0, 1, 2);
	if (IS_ERR(apb))
		return PTR_ERR(apb);

	data->num = ARRAY_SIZE(d33x_modules);
	for (i = 0; i < data->num; i++) {
		const struct d33x_module *mod = &d33x_modules[i];
		struct clk_hw *parent;

		if (i == D33X_WDT) {
			/* Gate the APB interface and preserve the firmware tick source. */
			cmu->wdt.init = CLK_HW_INIT_HW(mod->name, apb, &d33x_wdt_ops,
						       CLK_IGNORE_UNUSED);
			ret = devm_clk_hw_register(dev, &cmu->wdt);
			if (ret)
				return ret;
			data->hws[i] = &cmu->wdt;
		} else if (mod->div) {
			parent = mod->bus_gate == APB_GATE ? int1 : fra0;
			data->hws[i] = d33x_register_module(dev, cmu, mod, parent);
		} else {
			void __iomem *reg = cmu->base + mod->offset;

			parent = mod->bus_gate == APB_GATE ? apb : ahb;
			data->hws[i] = devm_clk_hw_register_gate_parent_hw(dev, mod->name, parent,
									   0, reg, mod->bus_gate, 0,
									   &cmu->lock);
		}
		if (IS_ERR(data->hws[i]))
			return PTR_ERR(data->hws[i]);
	}

	cmu->rc.ops = &d33x_reset_ops;
	cmu->rc.of_node = dev->of_node;
	cmu->rc.nr_resets = data->num;
	ret = devm_reset_controller_register(dev, &cmu->rc);
	if (ret)
		return ret;
	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, data);
}

static const struct of_device_id d33x_cmu_match[] = {
	{ .compatible = "artinchip,d33x-cmu" },
	{ }
};

static struct platform_driver d33x_cmu_driver = {
	.probe = d33x_cmu_probe,
	.driver = {
		.name = "artinchip-d33x-cmu",
		.of_match_table = d33x_cmu_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(d33x_cmu_driver);
