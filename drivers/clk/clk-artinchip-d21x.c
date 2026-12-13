// SPDX-License-Identifier: GPL-2.0-only
/* ArtInChip D21x peripheral clocks and resets */
#include <linux/bitfield.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/platform_device.h>
#include <linux/reset-controller.h>
#include <dt-bindings/clock/artinchip,d213-cmu.h>

#define PLL_INT0	0x000
#define PLL_INT1	0x004
#define PLL_FRA0	0x020
#define PLL_FRA1	0x024
#define FRA1_CFG	0x064
#define FRA1_SDM	0x084
#define CODEC_CLK	0x830
#define PLL_FRA2	0x028
#define FRA2_CFG	0x068
#define FRA2_SDM	0x088
#define DISP_DIV	0x220
#define PLL_REG_GATE	BIT(31)
#define PLL_ICP		GENMASK(28, 24)
#define PLL_EN		BIT(16)
#define PLL_LOCK	BIT(17)
#define PLL_SYS		BIT(18)
#define FRA0_CFG	0x060
#define AHB0		0x110
#define APB0		0x120
#define CPU_CLK		0x200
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
	[D213_UART1] = 0x844,
	[D213_UART2] = 0x848,
	[D213_UART3] = 0x84c,
	[D213_UART4] = 0x850,
	[D213_UART5] = 0x854,
	[D213_UART6] = 0x858,
	[D213_UART7] = 0x85c,
	[D213_SPI0] = 0x460,
	[D213_SPI1] = 0x464,
	[D213_SPI2] = 0x468,
	[D213_SPI3] = 0x46c,
	[D213_DMA] = 0x410,
	[D213_SDMC0] = 0x470,
	[D213_SDMC1] = 0x474,
	[D213_SDMC2] = 0x478,
	[D213_I2C0] = 0x960,
	[D213_I2C1] = 0x964,
	[D213_I2C2] = 0x968,
	[D213_I2C3] = 0x96c,
	[D213_WDT] = 0x20c,
	[D213_RTC] = 0x908,
	[D213_USBH1] = 0x424,
	[D213_USBPHY1] = 0x434,
	[D213_DE] = 0x8c0,
	[D213_LVDS] = 0x884,
	[D213_VE] = 0x8c8,
	[D213_SYSCFG] = 0x800,
	[D213_GMAC0] = 0x440,
	[D213_CAN0] = 0x980,
	[D213_CAN1] = 0x984,
	[D213_ADCIM] = 0x9a0,
	[D213_GPAI] = 0x9a4,
	[D213_GE] = 0x8c4,
	[D213_DVP] = 0x890,
	[D213_PWM] = 0x990,
	[D213_SID] = 0x904,
	[D213_TSEN] = 0x9ac,
	[D213_I2S0] = 0x820,
	[D213_I2S1] = 0x824,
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

static struct clk_hw *d21x_sys(struct device *dev, struct clk_hw *pll,
			       void __iomem *reg, const char *div, const char *name)
{
	struct clk_parent_data parents[2] = { { .index = 0 }, {} };
	struct clk_hw *hw;

	/* Only the PLL path goes through the five-bit divider. */
	hw = devm_clk_hw_register_divider_parent_hw(dev, div, pll, CLK_GET_RATE_NOCACHE,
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
	const struct clk_parent_data source = { .hw = parent, .index = 0 };
	void __iomem *reg = cmu->base + d21x_regs[id];
	struct clk_hw *hw;

	hw = devm_clk_hw_register_divider_parent_data(dev, div, &source, 0, reg, 0, 5,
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

/* Single-link LVDS serializes seven bits per pixel clock. Only FRA2 and
 * DISP_DIV belong to this path. Never retune the CPU or SPI/DDR PLLs.
 */
struct d21x_sclk {
	struct clk_hw hw;
	void __iomem *base;
};

static unsigned long d21x_sclk_rate(struct clk_hw *hw, unsigned long parent)
{
	struct d21x_sclk *clk = container_of(hw, struct d21x_sclk, hw);
	struct d21x_pll pll = {
		.gen = clk->base + PLL_FRA2,
		.frac = clk->base + FRA2_CFG,
	};

	return d21x_pll_recalc_rate(&pll.hw, parent) >> (readl(clk->base + DISP_DIV) & 7);
}

static int d21x_sclk_determine(struct clk_hw *hw, struct clk_rate_request *req)
{
	/* 24 MHz / 2 * 91 = 1092 MHz VCO, post-divider 3. */
	if (req->best_parent_rate != 24000000 || req->min_rate > 364000000 ||
	    req->max_rate < 364000000)
		return -EINVAL;
	req->rate = 364000000;
	return 0;
}

static int d21x_sclk_set(struct clk_hw *hw, unsigned long rate, unsigned long parent)
{
	struct d21x_sclk *clk = container_of(hw, struct d21x_sclk, hw);
	void __iomem *base = clk->base;
	u32 old = readl(base + PLL_FRA2);
	u32 cfg = readl(base + FRA2_CFG);
	u32 sdm = readl(base + FRA2_SDM);
	u32 gen, val, div = readl(base + DISP_DIV);

	if (rate != 364000000 || parent != 24000000)
		return -EINVAL;
	writel(old & ~PLL_OUT, base + PLL_FRA2);
	writel(cfg & ~PLL_FRAC_ENABLE, base + FRA2_CFG);
	writel(sdm & ~BIT(31), base + FRA2_SDM);
	/* A NAND boot need not have powered the video PLL in firmware. */
	gen = old & ~(PLL_ICP | PLL_OUT | PLL_N | PLL_M | PLL_P | PLL_LOCK);
	gen |= PLL_REG_GATE | FIELD_PREP(PLL_ICP, 8) | PLL_SYS | PLL_EN |
	       PLL_M_ENABLE | FIELD_PREP(PLL_N, 90) | FIELD_PREP(PLL_M, 2) | PLL_P;
	writel(gen, base + PLL_FRA2);
	/* D213 uses a settling interval before switching away from bypass. */
	readl(base + PLL_FRA2);
	usleep_range(200, 250);
	writel(div & ~GENMASK(2, 0), base + DISP_DIV);
	writel(gen | PLL_OUT, base + PLL_FRA2);
	val = readl(base + PLL_FRA2);
	if (d21x_sclk_rate(hw, parent) == rate && (val & PLL_EN) && (val & PLL_SYS))
		return 0;

	pr_err("D213 FRA2 programming failed: %#x -> %#x\n", old, val);
	writel(gen & ~PLL_OUT, base + PLL_FRA2);
	writel(div, base + DISP_DIV);
	writel(cfg, base + FRA2_CFG);
	writel(sdm, base + FRA2_SDM);
	writel(old, base + PLL_FRA2);
	return -EIO;
}

static const struct clk_ops d21x_sclk_ops = {
	.recalc_rate = d21x_sclk_rate,
	.determine_rate = d21x_sclk_determine,
	.set_rate = d21x_sclk_set,
};

static unsigned long d21x_pix_rate(struct clk_hw *hw, unsigned long parent)
{
	struct d21x_sclk *clk = container_of(hw, struct d21x_sclk, hw);
	u32 div = readl(clk->base + DISP_DIV);

	switch (FIELD_GET(GENMASK(13, 12), div)) {
	case 0:
		parent >>= FIELD_GET(GENMASK(11, 10), div);
		return parent / (FIELD_GET(GENMASK(8, 4), div) + 1);
	case 1:
		return parent * 2 / 7;
	case 2:
		return parent * 2 / 9;
	default:
		return 0;
	}
}

static int d21x_pix_determine(struct clk_hw *hw, struct clk_rate_request *req)
{
	if (req->min_rate > 52000000 || req->max_rate < 52000000)
		return -EINVAL;
	req->best_parent_rate = 364000000;
	req->rate = 52000000;
	return 0;
}

static int d21x_pix_set(struct clk_hw *hw, unsigned long rate, unsigned long parent)
{
	struct d21x_sclk *clk = container_of(hw, struct d21x_sclk, hw);
	void __iomem *reg = clk->base + DISP_DIV;
	u32 val = readl(reg);

	if (rate != 52000000 || parent != rate * 7)
		return -EINVAL;
	val &= ~(GENMASK(13, 10) | GENMASK(8, 4));
	writel(val | FIELD_PREP(GENMASK(8, 4), 6), reg);
	return 0;
}

static const struct clk_ops d21x_pix_ops = {
	.recalc_rate = d21x_pix_rate,
	.determine_rate = d21x_pix_determine,
	.set_rate = d21x_pix_set,
};

static struct clk_hw *d21x_display(struct device *dev, struct d21x_cmu *cmu,
				   struct clk_hw *sclk)
{
	const struct clk_parent_data osc = { .index = 0 };
	struct clk_init_data init = {
		.name = sclk ? "pix" : "sclk",
		.ops = sclk ? &d21x_pix_ops : &d21x_sclk_ops,
		.flags = sclk ? CLK_SET_RATE_PARENT : 0,
		.parent_data = sclk ? NULL : &osc,
		.parent_hws = sclk ? (const struct clk_hw *[]){ sclk } : NULL,
		.num_parents = 1,
	};
	struct d21x_sclk *clk;
	int ret;

	clk = devm_kzalloc(dev, sizeof(*clk), GFP_KERNEL);
	if (!clk)
		return ERR_PTR(-ENOMEM);
	clk->base = cmu->base;
	clk->hw.init = &init;
	ret = devm_clk_hw_register(dev, &clk->hw);
	return ret ? ERR_PTR(ret) : &clk->hw;
}

/* On the demo board CLK_OUT2 supplies the RMII PHY. Do not reparent
 * a running output or use it to retune the display or audio PLL.
 */
static struct clk_hw *d21x_out2(struct device *dev, struct d21x_cmu *cmu,
				struct clk_hw *int1)
{
	void __iomem *reg = cmu->base + 0xe8;
	struct clk_hw *div;

	if (readl(reg) & GENMASK(14, 12))
		return NULL;
	div = devm_clk_hw_register_divider_parent_hw(dev, "out2-div", int1, 0,
						    reg, 0, 8, 0, &cmu->lock);
	if (IS_ERR(div))
		return div;
	return devm_clk_hw_register_gate_parent_hw(dev, "out2", div, CLK_SET_RATE_PARENT,
						 reg, 16, 0, &cmu->lock);
}

/* Both ports share FRA1 with the on-chip codec. Keep a running sibling's
 * sample clock stable and never switch the PLL during clock registration.
 */
struct d21x_audio {
	struct clk_hw hw;
	struct d21x_cmu *cmu;
	void __iomem *reg;
	void __iomem *other;
};

static unsigned long d21x_audio_parent(struct d21x_audio *clk, unsigned long parent)
{
	struct d21x_pll pll = {
		.gen = clk->cmu->base + PLL_FRA1,
		.frac = clk->cmu->base + FRA1_CFG,
	};

	return d21x_pll_recalc_rate(&pll.hw, parent);
}

static unsigned long d21x_audio_rate(struct clk_hw *hw, unsigned long parent)
{
	struct d21x_audio *clk = container_of(hw, struct d21x_audio, hw);

	return d21x_audio_parent(clk, parent) / (FIELD_GET(GENMASK(4, 0), readl(clk->reg)) + 1);
}

static bool d21x_audio_busy(struct d21x_audio *clk)
{
	u32 mask = RESET_N | BIT(8);

	return (readl(clk->other) & mask) == mask ||
	       (readl(clk->cmu->base + CODEC_CLK) & mask) == mask;
}

/*
 * Use one FRA1 setting per sample rate family. With P = M = 2 the
 * nominal VCO frequencies are 1264.4352 and 1376.256 MHz. The 17-bit
 * fraction rounds the PLL output up by less than 8 Hz in both cases,
 * so even the smallest divider gives the requested integer Hz.
 */
static unsigned int d21x_audio_div(unsigned long rate)
{
	switch (rate) {
	case 22579200:
	case 24576000:
		return 28;
	case 32768000:
		return 21;
	case 45158400:
	case 49152000:
		return 14;
	default:
		return 0;
	}
}

static int d21x_audio_determine(struct clk_hw *hw, struct clk_rate_request *req)
{
	struct d21x_audio *clk = container_of(hw, struct d21x_audio, hw);
	unsigned long parent = req->best_parent_rate;
	unsigned int div = d21x_audio_div(req->rate);

	if (parent != 24000000 || !div)
		return -EINVAL;
	if (d21x_audio_parent(clk, parent) / div != req->rate &&
	    d21x_audio_busy(clk))
		return -EBUSY;
	return 0;
}

static int d21x_audio_set(struct clk_hw *hw, unsigned long rate, unsigned long parent)
{
	struct d21x_audio *clk = container_of(hw, struct d21x_audio, hw);
	void __iomem *base = clk->cmu->base;
	u32 old = readl(base + PLL_FRA1);
	u32 cfg = readl(base + FRA1_CFG);
	u32 sdm = readl(base + FRA1_SDM);
	unsigned int div = d21x_audio_div(rate);
	unsigned long flags, target = rate * div;
	u32 gen, val, frac;
	int ret;

	if (parent != 24000000 || !div)
		return -EINVAL;
	if (d21x_audio_parent(clk, parent) / div != rate) {
		if (d21x_audio_busy(clk))
			return -EBUSY;

		frac = DIV_ROUND_UP_ULL((target * 4 % parent) * (u64)PLL_FRAC, parent);
		gen = old & ~(PLL_OUT | PLL_N | PLL_M | PLL_P | PLL_LOCK);
		gen |= BIT(31) | PLL_SYS | PLL_EN | PLL_M_ENABLE | PLL_P |
		       FIELD_PREP(PLL_N, target * 4 / parent - 1) | FIELD_PREP(PLL_M, 1);
		writel(old & ~PLL_OUT, base + PLL_FRA1);
		writel(PLL_FRAC_ENABLE | frac, base + FRA1_CFG);
		writel(BIT(31) | BIT(30), base + FRA1_SDM);
		writel(gen, base + PLL_FRA1);
		ret = readl_poll_timeout(base + PLL_FRA1, val, val & PLL_LOCK, 5, 10000);
		if (ret) {
			writel(cfg, base + FRA1_CFG);
			writel(sdm, base + FRA1_SDM);
			writel(old, base + PLL_FRA1);
			return ret;
		}
		writel(gen | PLL_OUT, base + PLL_FRA1);
	}
	spin_lock_irqsave(&clk->cmu->lock, flags);
	val = readl(clk->reg);
	writel((val & ~GENMASK(4, 0)) | (div - 1), clk->reg);
	spin_unlock_irqrestore(&clk->cmu->lock, flags);
	return 0;
}

static const struct clk_ops d21x_audio_ops = {
	.recalc_rate = d21x_audio_rate,
	.determine_rate = d21x_audio_determine,
	.set_rate = d21x_audio_set,
};

static struct clk_hw *d21x_i2s(struct device *dev, struct d21x_cmu *cmu, unsigned int id)
{
	const struct clk_parent_data osc = { .index = 0 };
	bool second = id == D213_I2S1;
	struct clk_init_data init = {
		.name = second ? "i2s1-div" : "i2s0-div",
		.ops = &d21x_audio_ops,
		.flags = CLK_GET_RATE_NOCACHE,
		.parent_data = &osc,
		.num_parents = 1,
	};
	struct d21x_audio *clk;
	int ret;

	clk = devm_kzalloc(dev, sizeof(*clk), GFP_KERNEL);
	if (!clk)
		return ERR_PTR(-ENOMEM);
	clk->cmu = cmu;
	clk->reg = cmu->base + d21x_regs[id];
	clk->other = cmu->base + d21x_regs[second ? D213_I2S0 : D213_I2S1];
	clk->hw.init = &init;
	ret = devm_clk_hw_register(dev, &clk->hw);
	if (ret)
		return ERR_PTR(ret);
	return devm_clk_hw_register_gate_parent_hw(dev, second ? "i2s1" : "i2s0", &clk->hw,
			CLK_SET_RATE_PARENT | CLK_GET_RATE_NOCACHE, clk->reg, 8, 0, &cmu->lock);
}

struct d21x_module_desc {
	unsigned int id;
	const char *div;
	const char *bus;
	const char *name;
};

#define D21X_MODULE(_id, _name) { _id, _name "-div", _name "-bus", _name }

static const struct d21x_module_desc d21x_uarts[] = {
	D21X_MODULE(D213_UART0, "uart0"),
	D21X_MODULE(D213_UART1, "uart1"),
	D21X_MODULE(D213_UART2, "uart2"),
	D21X_MODULE(D213_UART3, "uart3"),
	D21X_MODULE(D213_UART4, "uart4"),
	D21X_MODULE(D213_UART5, "uart5"),
	D21X_MODULE(D213_UART6, "uart6"),
	D21X_MODULE(D213_UART7, "uart7"),
};

static const struct d21x_module_desc d21x_storage[] = {
	D21X_MODULE(D213_SPI0, "spi0"),
	D21X_MODULE(D213_SPI1, "spi1"),
	D21X_MODULE(D213_SPI2, "spi2"),
	D21X_MODULE(D213_SPI3, "spi3"),
	D21X_MODULE(D213_SDMC0, "sdmc0"),
	D21X_MODULE(D213_SDMC1, "sdmc1"),
	D21X_MODULE(D213_SDMC2, "sdmc2"),
};

static void d21x_register_modules(struct device *dev, struct d21x_cmu *cmu,
				  struct clk_hw_onecell_data *data, struct clk_hw *parent,
				  const struct d21x_module_desc *mods, unsigned int count)
{
	unsigned int i;

	for (i = 0; i < count; i++) {
		const struct d21x_module_desc *m = &mods[i];

		data->hws[m->id] = d21x_module(dev, cmu, parent, m->id, m->div, m->bus, m->name);
	}
}

static int d21x_cmu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct clk_parent_data osc = { .index = 0 };
	const struct clk_parent_data losc = { .index = 1 };
	struct clk_hw *int0, *int1, *fra0, *apb, *ahb, *sclk, *bus;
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

	int0 = d21x_pll(dev, "pll-int0", cmu->base + PLL_INT0, NULL);
	if (IS_ERR(int0))
		return PTR_ERR(int0);
	int1 = d21x_pll(dev, "pll-int1", cmu->base + PLL_INT1, NULL);
	if (IS_ERR(int1))
		return PTR_ERR(int1);
	fra0 = d21x_pll(dev, "pll-fra0", cmu->base + PLL_FRA0, cmu->base + FRA0_CFG);
	if (IS_ERR(fra0))
		return PTR_ERR(fra0);
	apb = d21x_sys(dev, int1, cmu->base + APB0, "apb0-div", "apb0");
	if (IS_ERR(apb))
		return PTR_ERR(apb);
	ahb = d21x_sys(dev, int1, cmu->base + AHB0, "ahb0-div", "ahb0");
	if (IS_ERR(ahb))
		return PTR_ERR(ahb);

	data->num = ARRAY_SIZE(d21x_regs);
	data->hws[D213_CPU] = d21x_sys(dev, int0, cmu->base + CPU_CLK, "cpu-div", "cpu");
	data->hws[D213_I2S0] = d21x_i2s(dev, cmu, D213_I2S0);
	data->hws[D213_I2S1] = d21x_i2s(dev, cmu, D213_I2S1);
	data->hws[D213_I2S0_APB] =
		devm_clk_hw_register_gate_parent_data(dev, "i2s0-apb", &osc, 0,
						      cmu->base + d21x_regs[D213_I2S0],
						      12, 0, &cmu->lock);
	data->hws[D213_I2S1_APB] =
		devm_clk_hw_register_gate_parent_data(dev, "i2s1-apb", &osc, 0,
						      cmu->base + d21x_regs[D213_I2S1],
						      12, 0, &cmu->lock);
	/* D213 APB1 is wired directly to the 24 MHz oscillator. */
	/* Leave firmware watchdogs running even without a Linux consumer. */
	bus = devm_clk_hw_register_gate_parent_data(dev, "wdt-bus", &osc, CLK_IGNORE_UNUSED,
			cmu->base + d21x_regs[D213_WDT], 12, 0, &cmu->lock);
	if (IS_ERR(bus))
		return PTR_ERR(bus);
	data->hws[D213_WDT] = devm_clk_hw_register_gate_parent_hw(dev, "wdt", bus,
			CLK_IGNORE_UNUSED, cmu->base + d21x_regs[D213_WDT], 8, 0, &cmu->lock);
	data->hws[D213_RTC] = devm_clk_hw_register_gate_parent_data(dev, "rtc", &losc, 0,
			cmu->base + d21x_regs[D213_RTC], 12, 0, &cmu->lock);
	data->hws[D213_USBH1] = devm_clk_hw_register_gate_parent_hw(dev, "usbh1", ahb, 0,
			cmu->base + d21x_regs[D213_USBH1], 12, 0, &cmu->lock);
	data->hws[D213_USBPHY1] = devm_clk_hw_register_gate_parent_data(dev, "usbphy1", &osc, 0,
			cmu->base + d21x_regs[D213_USBPHY1], 8, 0, &cmu->lock);
	data->hws[D213_SYSCFG] = devm_clk_hw_register_gate_parent_data(dev, "syscfg", &osc, 0,
			cmu->base + d21x_regs[D213_SYSCFG], 12, 0, &cmu->lock);
	data->hws[D213_VE] = d21x_module(dev, cmu, int1, D213_VE, "ve-div", "ve-bus", "ve");
	data->hws[D213_GMAC0] = d21x_module(dev, cmu, int1, D213_GMAC0, "gmac0-div",
					   "gmac0-bus", "gmac0");
	data->hws[D213_CLK_OUT2] = d21x_out2(dev, cmu, int1);
	data->hws[D213_CAN0] = devm_clk_hw_register_gate_parent_data(dev, "can0", &osc, 0,
			cmu->base + d21x_regs[D213_CAN0], 12, 0, &cmu->lock);
	data->hws[D213_CAN1] = devm_clk_hw_register_gate_parent_data(dev, "can1", &osc, 0,
			cmu->base + d21x_regs[D213_CAN1], 12, 0, &cmu->lock);
	data->hws[D213_GE] = d21x_module(dev, cmu, int1, D213_GE, "ge-div", "ge-bus", "ge");
	data->hws[D213_DVP] = d21x_module(dev, cmu, int1, D213_DVP, "dvp-div", "dvp-bus", "dvp");
	data->hws[D213_PWM] = d21x_module(dev, cmu, int1, D213_PWM, "pwm-div", "pwm-bus", "pwm");
	data->hws[D213_TSEN] = devm_clk_hw_register_gate_parent_data(dev, "tsen", &osc, 0,
			cmu->base + d21x_regs[D213_TSEN], 12, 0, &cmu->lock);
	bus = devm_clk_hw_register_gate_parent_data(dev, "sid-bus", &osc, 0,
			cmu->base + d21x_regs[D213_SID], 12, 0, &cmu->lock);
	if (IS_ERR(bus))
		return PTR_ERR(bus);
	data->hws[D213_SID] = devm_clk_hw_register_gate_parent_hw(dev, "sid", bus, 0,
			cmu->base + d21x_regs[D213_SID], 8, 0, &cmu->lock);
	data->hws[D213_GPAI] = devm_clk_hw_register_gate_parent_data(dev, "gpai", &osc, 0,
			cmu->base + d21x_regs[D213_GPAI], 12, 0, &cmu->lock);
	data->hws[D213_ADCIM] = d21x_module(dev, cmu, NULL, D213_ADCIM, "adcim-div",
					   "adcim-bus", "adcim");
	data->hws[D213_DE] = d21x_module(dev, cmu, int1, D213_DE, "de-div", "de-bus", "de");
	sclk = d21x_display(dev, cmu, NULL);
	if (IS_ERR(sclk))
		return PTR_ERR(sclk);
	data->hws[D213_SCLK] = sclk;
	data->hws[D213_PIX] = d21x_display(dev, cmu, sclk);
	bus = devm_clk_hw_register_gate_parent_hw(dev, "lvds-bus", sclk, 0,
			cmu->base + d21x_regs[D213_LVDS], 12, 0, &cmu->lock);
	if (IS_ERR(bus))
		return PTR_ERR(bus);
	data->hws[D213_LVDS] = devm_clk_hw_register_gate_parent_hw(dev, "lvds", bus, 0,
			cmu->base + d21x_regs[D213_LVDS], 8, 0, &cmu->lock);
	data->hws[D213_DMA] = devm_clk_hw_register_gate_parent_hw(dev, "dma", ahb, 0,
			cmu->base + d21x_regs[D213_DMA], 12, 0, &cmu->lock);
	data->hws[D213_GPIO] = devm_clk_hw_register_gate_parent_hw(dev, "gpio", apb, 0,
			cmu->base + d21x_regs[D213_GPIO], 12, 0, &cmu->lock);
	data->hws[D213_I2C0] = devm_clk_hw_register_gate_parent_data(dev, "i2c0", &osc, 0,
			cmu->base + d21x_regs[D213_I2C0], 12, 0, &cmu->lock);
	data->hws[D213_I2C1] = devm_clk_hw_register_gate_parent_data(dev, "i2c1", &osc, 0,
			cmu->base + d21x_regs[D213_I2C1], 12, 0, &cmu->lock);
	data->hws[D213_I2C2] = devm_clk_hw_register_gate_parent_data(dev, "i2c2", &osc, 0,
			cmu->base + d21x_regs[D213_I2C2], 12, 0, &cmu->lock);
	data->hws[D213_I2C3] = devm_clk_hw_register_gate_parent_data(dev, "i2c3", &osc, 0,
			cmu->base + d21x_regs[D213_I2C3], 12, 0, &cmu->lock);
	d21x_register_modules(dev, cmu, data, int1, d21x_uarts, ARRAY_SIZE(d21x_uarts));
	d21x_register_modules(dev, cmu, data, fra0, d21x_storage, ARRAY_SIZE(d21x_storage));
	for (i = 0; i < data->num; i++)
		if (IS_ERR(data->hws[i]))
			return PTR_ERR(data->hws[i]);

	cmu->rc.ops = &d21x_reset_ops;
	cmu->rc.of_node = dev->of_node;
	cmu->rc.nr_resets = ARRAY_SIZE(d21x_regs);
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
