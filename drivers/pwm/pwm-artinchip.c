// SPDX-License-Identifier: GPL-2.0-only
/*
 * ArtInChip D213 PWM controller
 *
 * Limitations:
 * - A and B share the counter and start bit. Use one output per counter.
 * - A period or polarity change restarts the counter and may truncate a cycle.
 * - Disabling stops the counter and does not guarantee an inactive output.
 */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>
#include <linux/reset.h>

#define D213_CTL	0x000
#define D213_MCTL	0x004
#define D213_CKCTL	0x008
#define D213_CH(n)	(0x300 + 0x100 * (n))
#define D213_TBCTL	0x00
#define D213_DIV	GENMASK(27, 16)
#define D213_MODE	GENMASK(1, 0)
#define D213_TBCTR	0x10
#define D213_TBPRD	0x14
#define D213_CMPCTL	0x18
#define D213_SHADOW	0xa
#define D213_CMPA	0x20
#define D213_AQ(out)	(0x28 + 4 * (out))
#define D213_IDLE_HIGH	BIT(16)
#define D213_CAU	GENMASK(5, 4)
#define D213_ZERO	GENMASK(1, 0)
#define D213_LOW	1
#define D213_HIGH	2
#define D213_COUNTERS	4
#define D213_MAX_TICKS	65536U

struct d213_pwm {
	void __iomem *base;
	unsigned long rate;
};

static int d213_pwm_apply(struct pwm_chip *chip, struct pwm_device *pwm,
			  const struct pwm_state *state)
{
	struct d213_pwm *priv = pwmchip_get_drvdata(chip);
	unsigned int n = pwm->hwpwm % D213_COUNTERS;
	unsigned int out = pwm->hwpwm / D213_COUNTERS;
	void __iomem *base = priv->base;
	void __iomem *ch = base + D213_CH(n);
	u32 enabled = readl(base + D213_MCTL);
	bool inverted = state->polarity == PWM_POLARITY_INVERSED;
	u32 on = inverted ? D213_LOW : D213_HIGH;
	u32 off = inverted ? D213_HIGH : D213_LOW;
	u32 div, period, duty, action, ctl;
	u64 cycles;

	if ((enabled & BIT(n)) && readl(ch + D213_AQ(!out)))
		return state->enabled ? -EBUSY : 0;

	if (!state->enabled) {
		writel(enabled & ~BIT(n), base + D213_MCTL);
		return 0;
	}

	cycles = mul_u64_u64_div_u64(state->period, priv->rate, NSEC_PER_SEC);
	if (!cycles || cycles > (FIELD_MAX(D213_DIV) + 1ULL) * D213_MAX_TICKS)
		return -ERANGE;

	div = DIV_ROUND_UP_ULL(cycles, D213_MAX_TICKS);
	period = div_u64(cycles, div);
	duty = div_u64(mul_u64_u64_div_u64(state->duty_cycle, priv->rate, NSEC_PER_SEC), div);
	ctl = FIELD_PREP(D213_DIV, div - 1);

	/* Use the same action on both events for constant outputs. This avoids
	 * depending on event priority when compare and zero coincide.
	 */
	action = FIELD_PREP(D213_ZERO, duty ? on : off) |
		 FIELD_PREP(D213_CAU, duty == period ? on : off);
	if (inverted)
		action |= D213_IDLE_HIGH;

	/* Both outputs can use compare A. Ordinary duty updates are latched
	 * at the counter boundary without restarting the running waveform.
	 */
	if ((enabled & BIT(n)) && readl(ch + D213_TBCTL) == ctl &&
	    readl(ch + D213_TBPRD) == period - 1 && readl(ch + D213_AQ(out)) == action &&
	    readl(ch + D213_CMPCTL) == D213_SHADOW) {
		writel(duty == period ? 0 : duty, ch + D213_CMPA);
		return 0;
	}

	writel(enabled & ~BIT(n), base + D213_MCTL);
	writel(readl(base + D213_CKCTL) | BIT(n), base + D213_CKCTL);
	writel(ctl, ch + D213_TBCTL);
	writel(period - 1, ch + D213_TBPRD);
	writel(0, ch + D213_TBCTR);
	writel(D213_SHADOW, ch + D213_CMPCTL);
	writel(duty == period ? 0 : duty, ch + D213_CMPA);
	writel(0, ch + D213_AQ(!out));
	writel(action, ch + D213_AQ(out));
	writel(BIT(0), base + D213_CTL);
	writel(enabled | BIT(n), base + D213_MCTL);
	return 0;
}

static int d213_pwm_get_state(struct pwm_chip *chip, struct pwm_device *pwm,
			      struct pwm_state *state)
{
	struct d213_pwm *priv = pwmchip_get_drvdata(chip);
	unsigned int n = pwm->hwpwm % D213_COUNTERS;
	unsigned int out = pwm->hwpwm / D213_COUNTERS;
	void __iomem *base = priv->base;
	void __iomem *ch = base + D213_CH(n);
	u32 ctl = readl(ch + D213_TBCTL);
	u32 div = FIELD_GET(D213_DIV, ctl) + 1;
	u32 period = readl(ch + D213_TBPRD) + 1;
	u32 action = readl(ch + D213_AQ(out));
	u32 zero = FIELD_GET(D213_ZERO, action);
	u32 compare = FIELD_GET(D213_CAU, action);
	u32 duty = readl(ch + D213_CMPA);
	u32 on = action & D213_IDLE_HIGH ? D213_LOW : D213_HIGH;

	state->enabled = (readl(base + D213_CTL) & BIT(0)) && action &&
			 (readl(base + D213_MCTL) & readl(base + D213_CKCTL) & BIT(n));
	if (!state->enabled) {
		state->period = 0;
		state->duty_cycle = 0;
		state->polarity = PWM_POLARITY_NORMAL;
		return 0;
	}
	if ((ctl & D213_MODE) || (action & ~(D213_ZERO | D213_CAU | D213_IDLE_HIGH)) ||
	    (zero != D213_LOW && zero != D213_HIGH) ||
	    (compare != D213_LOW && compare != D213_HIGH))
		return -EOPNOTSUPP;

	if (zero == compare)
		duty = zero == on ? period : 0;
	else if (zero != on || duty >= period)
		return -EOPNOTSUPP;

	state->polarity = action & D213_IDLE_HIGH ? PWM_POLARITY_INVERSED : PWM_POLARITY_NORMAL;
	state->period = DIV_ROUND_UP_ULL((u64)period * div * NSEC_PER_SEC, priv->rate);
	state->duty_cycle = DIV_ROUND_UP_ULL((u64)duty * div * NSEC_PER_SEC, priv->rate);
	return 0;
}

static const struct pwm_ops d213_pwm_ops = {
	.apply = d213_pwm_apply,
	.get_state = d213_pwm_get_state,
};

static int d213_pwm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct d213_pwm *priv;
	struct pwm_chip *chip;
	struct clk *clk;
	int ret;

	chip = devm_pwmchip_alloc(dev, 2 * D213_COUNTERS, sizeof(*priv));
	if (IS_ERR(chip))
		return PTR_ERR(chip);
	priv = pwmchip_get_drvdata(chip);
	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);
	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "Cannot enable PWM clock\n");
	ret = devm_clk_rate_exclusive_get(dev, clk);
	if (ret)
		return ret;
	priv->rate = clk_get_rate(clk);
	if (!priv->rate || priv->rate > NSEC_PER_SEC)
		return dev_err_probe(dev, -EINVAL, "Invalid PWM clock rate\n");
	rst = devm_reset_control_get_exclusive_deasserted(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "Cannot release PWM reset\n");

	chip->ops = &d213_pwm_ops;
	return devm_pwmchip_add(dev, chip);
}

static const struct of_device_id d213_pwm_match[] = {
	{ .compatible = "artinchip,d213-pwm" },
	{ }
};
MODULE_DEVICE_TABLE(of, d213_pwm_match);

static struct platform_driver d213_pwm_driver = {
	.driver = {
		.name = "artinchip-d213-pwm",
		.of_match_table = d213_pwm_match,
	},
	.probe = d213_pwm_probe,
};
module_platform_driver(d213_pwm_driver);

MODULE_DESCRIPTION("ArtInChip D213 PWM driver");
MODULE_LICENSE("GPL");
