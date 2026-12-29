// SPDX-License-Identifier: GPL-2.0-only
/* ArtInChip D21x and D33x pin controllers */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/gpio/driver.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/pinctrl/pinconf.h>
#include <linux/pinctrl/pinconf-generic.h>
#include <linux/pinctrl/pinmux.h>
#include <linux/platform_device.h>
#include <linux/reset.h>

#define INPUT_REG	0x00
#define OUTPUT_REG	0x04
#define IRQ_EN		0x08
#define IRQ_STATUS	0x0c
#define OUTPUT_CLR	0x10
#define OUTPUT_SET	0x14
#define PIN_CFG(n)	(0x80 + 4 * (n))
#define MUX		GENMASK(3, 0)
#define DRIVE		GENMASK(6, 4)
#define PULL		GENMASK(9, 8)
#define TRIGGER		GENMASK(14, 12)
#define INPUT_EN	BIT(16)
#define OUTPUT_EN	BIT(17)
struct d21x_bank {
	char name;
	u8 index;
	u8 first;
	u8 count;
};

static const struct d21x_bank d213_banks[] = {
	{ 'A', 0, 0, 12 }, { 'B', 1, 12, 12 }, { 'C', 2, 24, 8 },
	{ 'D', 3, 32, 28 }, { 'E', 4, 60, 20 }, { 'F', 5, 80, 16 },
	{ 'U', 14, 96, 4 }, { 'P', 15, 100, 12 },
};

static const struct d21x_bank d33x_banks[] = {
	{ 'A', 0, 0, 20 }, { 'B', 1, 20, 12 }, { 'C', 2, 32, 8 },
	{ 'D', 3, 40, 32 }, { 'E', 4, 72, 28 }, { 'F', 5, 100, 28 },
	{ 'G', 6, 128, 4 }, { 'H', 7, 132, 2 },
};

struct d21x_soc {
	const struct d21x_bank *banks;
	const struct d21x_group *groups;
	unsigned int nbanks;
	unsigned int irq_banks;
	unsigned int ngroups;
};

struct d21x_line {
	void __iomem *bank;
	u8 pin;
};

struct d21x {
	void __iomem *base;
	/* Protect shared bank masks and per-pin configuration updates. */
	raw_spinlock_t lock;
	struct gpio_chip gc;
	struct pinctrl_desc desc;
	const struct d21x_soc *soc;
	struct d21x_line *lines;
	unsigned int *parents;
	unsigned int *map;
};

static void d21x_update(struct d21x *pc, void __iomem *reg, u32 mask, u32 val)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&pc->lock, flags);
	writel((readl(reg) & ~mask) | val, reg);
	raw_spin_unlock_irqrestore(&pc->lock, flags);
}

static void d21x_config(struct d21x *pc, unsigned int offset, u32 mask, u32 val)
{
	struct d21x_line *line = &pc->lines[offset];

	d21x_update(pc, line->bank + PIN_CFG(line->pin), mask, val);
}

static const unsigned int uart0_pins[] = { 0, 1 };
static const unsigned int lvds1_pins[] = { 40, 41, 42, 43, 44, 45, 46, 47, 48, 49 };
static const unsigned int can0_pins[] = { 76, 77 };
static const unsigned int can1_pins[] = { 78, 79 };
static const unsigned int rmii0_pins[] = { 60, 61, 62, 63, 64, 65, 67, 68, 69 };
static const unsigned int clkout2_pins[] = { 70 };
static const unsigned int i2c3_pins[] = { 10, 11 };
static const unsigned int sdmc1_pins[] = { 24, 25, 26, 27, 28, 29, 30 };
static const unsigned int spi0_pins[] = { 12, 13, 14, 15, 16, 17 };

struct d21x_group {
	const char *name;
	const unsigned int *pins;
	unsigned int count;
	u8 mux;
};

static const struct d21x_group d213_groups[] = {
	{ "uart0", uart0_pins, ARRAY_SIZE(uart0_pins), 5 },
	{ "lvds1", lvds1_pins, ARRAY_SIZE(lvds1_pins), 3 },
	{ "can0", can0_pins, ARRAY_SIZE(can0_pins), 4 },
	{ "can1", can1_pins, ARRAY_SIZE(can1_pins), 4 },
	{ "rmii0", rmii0_pins, ARRAY_SIZE(rmii0_pins), 6 },
	{ "clkout2", clkout2_pins, ARRAY_SIZE(clkout2_pins), 6 },
	{ "i2c3", i2c3_pins, ARRAY_SIZE(i2c3_pins), 4 },
	{ "sdmc1", sdmc1_pins, ARRAY_SIZE(sdmc1_pins), 2 },
	{ "spi0", spi0_pins, ARRAY_SIZE(spi0_pins), 3 },
};

static const unsigned int d33x_spi0_pins[] = { 20, 21, 22, 23, 24, 25 };
static const unsigned int d33x_sdmc1_pins[] = { 32, 33, 34, 35, 36, 37 };
static const unsigned int d33x_i2c3_pins[] = { 46, 47 };

static const struct d21x_group d33x_groups[] = {
	{ "uart0", uart0_pins, ARRAY_SIZE(uart0_pins), 11 },
	{ "spi0", d33x_spi0_pins, ARRAY_SIZE(d33x_spi0_pins), 3 },
	{ "sdmc1", d33x_sdmc1_pins, ARRAY_SIZE(d33x_sdmc1_pins), 2 },
	{ "i2c3", d33x_i2c3_pins, ARRAY_SIZE(d33x_i2c3_pins), 5 },
};

static const struct d21x_soc d213_soc = {
	.banks = d213_banks,
	.nbanks = ARRAY_SIZE(d213_banks),
	.irq_banks = 6,
	.groups = d213_groups,
	.ngroups = ARRAY_SIZE(d213_groups),
};

static const struct d21x_soc d33x_soc = {
	.banks = d33x_banks,
	.nbanks = ARRAY_SIZE(d33x_banks),
	.irq_banks = ARRAY_SIZE(d33x_banks),
	.groups = d33x_groups,
	.ngroups = ARRAY_SIZE(d33x_groups),
};

static int d21x_count(struct pinctrl_dev *pctldev)
{
	struct d21x *pc = pinctrl_dev_get_drvdata(pctldev);

	return pc->soc->ngroups;
}

static const char *d21x_name(struct pinctrl_dev *pctldev, unsigned int id)
{
	struct d21x *pc = pinctrl_dev_get_drvdata(pctldev);

	return pc->soc->groups[id].name;
}

static int d21x_pins(struct pinctrl_dev *pctldev, unsigned int id,
		     const unsigned int **pins, unsigned int *count)
{
	struct d21x *pc = pinctrl_dev_get_drvdata(pctldev);

	*pins = pc->soc->groups[id].pins;
	*count = pc->soc->groups[id].count;
	return 0;
}

static const struct pinctrl_ops d21x_pctl_ops = {
	.get_groups_count = d21x_count,
	.get_group_name = d21x_name,
	.get_group_pins = d21x_pins,
	.dt_node_to_map = pinconf_generic_dt_node_to_map_all,
	.dt_free_map = pinconf_generic_dt_free_map,
};

/* Each mux function selects a single group with the same name. */
static int d21x_groups(struct pinctrl_dev *pctldev, unsigned int func,
		       const char * const **names, unsigned int *count)
{
	struct d21x *pc = pinctrl_dev_get_drvdata(pctldev);

	*names = &pc->soc->groups[func].name;
	*count = 1;
	return 0;
}

static int d21x_mux(struct pinctrl_dev *pctldev, unsigned int func, unsigned int group)
{
	struct d21x *pc = pinctrl_dev_get_drvdata(pctldev);
	const struct d21x_group *mux = &pc->soc->groups[group];
	unsigned int i;

	if (func != group)
		return -EINVAL;
	for (i = 0; i < mux->count; i++)
		d21x_config(pc, mux->pins[i], MUX, mux->mux);
	return 0;
}

static int d21x_request(struct pinctrl_dev *pctldev, struct pinctrl_gpio_range *range,
			unsigned int pin)
{
	d21x_config(pinctrl_dev_get_drvdata(pctldev), pin, MUX, 1);
	return 0;
}

static const struct pinmux_ops d21x_mux_ops = {
	.get_functions_count = d21x_count,
	.get_function_name = d21x_name,
	.get_function_groups = d21x_groups,
	.set_mux = d21x_mux,
	.gpio_request_enable = d21x_request,
	.strict = true,
};

static int d21x_pinconf(struct pinctrl_dev *pctldev, unsigned int pin,
			unsigned long *configs, unsigned int count)
{
	static const u8 ohms[] = { 180, 90, 60, 45, 36, 30, 26, 23 };
	u32 mask = 0, val = 0;
	unsigned int i, j;

	for (i = 0; i < count; i++) {
		enum pin_config_param param = pinconf_to_config_param(configs[i]);
		u32 arg = pinconf_to_config_argument(configs[i]);
		u32 field = PULL;

		switch (param) {
		case PIN_CONFIG_BIAS_DISABLE:
			break;
		case PIN_CONFIG_BIAS_PULL_DOWN:
		case PIN_CONFIG_BIAS_PULL_UP:
			if (arg != 1)
				return -EINVAL;
			val |= FIELD_PREP(PULL, param == PIN_CONFIG_BIAS_PULL_UP ? 3 : 2);
			break;
		case PIN_CONFIG_OUTPUT_IMPEDANCE_OHMS:
			for (j = 0; j < ARRAY_SIZE(ohms); j++)
				if (arg == ohms[j])
					break;
			if (j == ARRAY_SIZE(ohms))
				return -EINVAL;
			field = DRIVE;
			val |= FIELD_PREP(DRIVE, j);
			break;
		default:
			return -ENOTSUPP;
		}
		if (mask & field)
			return -EINVAL;
		mask |= field;
	}
	d21x_config(pinctrl_dev_get_drvdata(pctldev), pin, mask, val);
	return 0;
}

static const struct pinconf_ops d21x_conf_ops = {
	.is_generic = true,
	.pin_config_set = d21x_pinconf,
};

static int d21x_direction(struct gpio_chip *gc, unsigned int offset)
{
	struct d21x *pc = gpiochip_get_data(gc);
	struct d21x_line *line = &pc->lines[offset];

	return readl(line->bank + PIN_CFG(line->pin)) & OUTPUT_EN ?
		GPIO_LINE_DIRECTION_OUT : GPIO_LINE_DIRECTION_IN;
}

static int d21x_get(struct gpio_chip *gc, unsigned int offset)
{
	struct d21x *pc = gpiochip_get_data(gc);
	struct d21x_line *line = &pc->lines[offset];
	unsigned int reg = d21x_direction(gc, offset) == GPIO_LINE_DIRECTION_OUT ?
			   OUTPUT_REG : INPUT_REG;

	return !!(readl(line->bank + reg) & BIT(line->pin));
}

static int d21x_set(struct gpio_chip *gc, unsigned int offset, int value)
{
	struct d21x *pc = gpiochip_get_data(gc);
	struct d21x_line *line = &pc->lines[offset];

	writel(BIT(line->pin), line->bank + (value ? OUTPUT_SET : OUTPUT_CLR));
	return 0;
}

static int d21x_input(struct gpio_chip *gc, unsigned int offset)
{
	d21x_config(gpiochip_get_data(gc), offset, INPUT_EN | OUTPUT_EN, INPUT_EN);
	return 0;
}

static int d21x_output(struct gpio_chip *gc, unsigned int offset, int value)
{
	d21x_set(gc, offset, value);
	d21x_config(gpiochip_get_data(gc), offset, INPUT_EN | OUTPUT_EN, OUTPUT_EN);
	return 0;
}

static void d21x_ack(struct irq_data *d)
{
	struct d21x *pc = gpiochip_get_data(irq_data_get_irq_chip_data(d));
	struct d21x_line *line = &pc->lines[d->hwirq];

	writel(BIT(line->pin), line->bank + IRQ_STATUS);
}

static void d21x_mask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct d21x *pc = gpiochip_get_data(gc);
	struct d21x_line *line = &pc->lines[d->hwirq];

	d21x_update(pc, line->bank + IRQ_EN, BIT(line->pin), 0);
	gpiochip_disable_irq(gc, d->hwirq);
}

static void d21x_unmask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct d21x *pc = gpiochip_get_data(gc);
	struct d21x_line *line = &pc->lines[d->hwirq];

	gpiochip_enable_irq(gc, d->hwirq);
	d21x_update(pc, line->bank + IRQ_EN, BIT(line->pin), BIT(line->pin));
}

static int d21x_irq_type(struct irq_data *d, unsigned int type)
{
	struct d21x *pc = gpiochip_get_data(irq_data_get_irq_chip_data(d));
	u32 mode;

	switch (type & IRQ_TYPE_SENSE_MASK) {
	case IRQ_TYPE_EDGE_FALLING:
		mode = 0;
		break;
	case IRQ_TYPE_EDGE_RISING:
		mode = 1;
		break;
	case IRQ_TYPE_LEVEL_LOW:
		mode = 2;
		break;
	case IRQ_TYPE_LEVEL_HIGH:
		mode = 3;
		break;
	case IRQ_TYPE_EDGE_BOTH:
		mode = 4;
		break;
	default:
		return -EINVAL;
	}
	d21x_config(pc, d->hwirq, TRIGGER, FIELD_PREP(TRIGGER, mode));
	irq_set_handler_locked(d, type & IRQ_TYPE_EDGE_BOTH ? handle_edge_irq : handle_level_irq);
	return 0;
}

static const struct irq_chip d21x_irq = {
	.name = "d21x-gpio",
	.irq_ack = d21x_ack,
	.irq_mask = d21x_mask,
	.irq_unmask = d21x_unmask,
	.irq_set_type = d21x_irq_type,
	.flags = IRQCHIP_IMMUTABLE | IRQCHIP_SET_TYPE_MASKED,
	GPIOCHIP_IRQ_RESOURCE_HELPERS,
};

static void d21x_handle(struct irq_desc *desc)
{
	struct gpio_chip *gc = irq_desc_get_handler_data(desc);
	struct irq_chip *chip = irq_desc_get_chip(desc);
	struct d21x *pc = gpiochip_get_data(gc);
	const struct d21x_bank *banks = pc->soc->banks;
	unsigned long pending;
	unsigned int i, pin;
	void __iomem *bank;

	chained_irq_enter(chip, desc);
	for (i = 0; i < pc->soc->irq_banks; i++) {
		if (pc->parents[i] != irq_desc_get_irq(desc))
			continue;
		bank = pc->base + banks[i].index * 0x100;
		pending = readl(bank + IRQ_STATUS) & readl(bank + IRQ_EN);
		for_each_set_bit(pin, &pending, banks[i].count)
			generic_handle_domain_irq(gc->irq.domain, banks[i].first + pin);
		break;
	}
	chained_irq_exit(chip, desc);
}

static void d21x_valid(struct gpio_chip *gc, unsigned long *mask, unsigned int count)
{
	struct d21x *pc = gpiochip_get_data(gc);
	const struct d21x_bank *last = &pc->soc->banks[pc->soc->irq_banks - 1];
	unsigned int end = last->first + last->count;

	if (end < count)
		bitmap_clear(mask, end, count - end);
}

static int d21x_irq_init_hw(struct gpio_chip *gc)
{
	struct d21x *pc = gpiochip_get_data(gc);
	const struct d21x_bank *banks = pc->soc->banks;
	unsigned int i;

	for (i = 0; i < pc->soc->irq_banks; i++) {
		void __iomem *bank = pc->base + banks[i].index * 0x100;

		writel(0, bank + IRQ_EN);
		writel(GENMASK(banks[i].count - 1, 0), bank + IRQ_STATUS);
	}
	return 0;
}

static void d21x_assert_reset(void *data)
{
	reset_control_assert(data);
}

static int d21x_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct d21x_soc *soc = device_get_match_data(dev);
	const struct d21x_bank *banks, *last;
	unsigned int npins;
	struct pinctrl_pin_desc *pins;
	struct pinctrl_dev *pctldev;
	struct reset_control *rst;
	struct gpio_irq_chip *irq;
	struct gpio_chip *gc;
	unsigned int i, j, n;
	struct clk *clk;
	struct d21x *pc;
	int ret;

	if (!soc)
		return -ENODEV;
	banks = soc->banks;
	last = &banks[soc->nbanks - 1];
	npins = last->first + last->count;

	pc = devm_kzalloc(dev, sizeof(*pc), GFP_KERNEL);
	if (!pc)
		return -ENOMEM;

	pc->soc = soc;
	pins = devm_kcalloc(dev, npins, sizeof(*pins), GFP_KERNEL);
	pc->lines = devm_kcalloc(dev, npins, sizeof(*pc->lines), GFP_KERNEL);
	pc->parents = devm_kcalloc(dev, soc->irq_banks, sizeof(*pc->parents), GFP_KERNEL);
	pc->map = devm_kcalloc(dev, npins, sizeof(*pc->map), GFP_KERNEL);
	if (!pins || !pc->lines || !pc->parents || !pc->map)
		return -ENOMEM;

	pc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(pc->base))
		return PTR_ERR(pc->base);
	raw_spin_lock_init(&pc->lock);
	for (i = 0; i < pc->soc->irq_banks; i++) {
		ret = platform_get_irq(pdev, i);
		if (ret < 0)
			return ret;
		pc->parents[i] = ret;
	}

	for (i = 0; i < soc->nbanks; i++) {
		void __iomem *bank = pc->base + banks[i].index * 0x100;

		for (j = 0; j < banks[i].count; j++) {
			n = banks[i].first + j;
			pc->lines[n].bank = bank;
			pc->lines[n].pin = j;
			pins[n].number = n;
			pins[n].name = devm_kasprintf(dev, GFP_KERNEL, "P%c%u",
						      banks[i].name, j);
			if (!pins[n].name)
				return -ENOMEM;
			if (i < pc->soc->irq_banks)
				pc->map[n] = pc->parents[i];
		}
	}

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "cannot enable GPIO clock\n");
	rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "cannot get GPIO reset\n");

	/* Keep firmware's console mux intact if probe fails or is deferred. */
	ret = reset_control_status(rst);
	if (ret < 0)
		return dev_err_probe(dev, ret, "cannot read GPIO reset state\n");
	if (ret) {
		ret = reset_control_deassert(rst);
		if (ret)
			return dev_err_probe(dev, ret, "cannot release GPIO reset\n");
		ret = devm_add_action_or_reset(dev, d21x_assert_reset, rst);
		if (ret)
			return ret;
	}

	pc->desc.name = dev_name(dev);
	pc->desc.pins = pins;
	pc->desc.npins = npins;
	pc->desc.pctlops = &d21x_pctl_ops;
	pc->desc.pmxops = &d21x_mux_ops;
	pc->desc.confops = &d21x_conf_ops;
	pctldev = devm_pinctrl_register(dev, &pc->desc, pc);
	if (IS_ERR(pctldev))
		return PTR_ERR(pctldev);

	gc = &pc->gc;
	gc->label = dev_name(dev);
	gc->parent = dev;
	gc->base = -1;
	gc->ngpio = npins;
	gc->request = gpiochip_generic_request;
	gc->free = gpiochip_generic_free;
	gc->get_direction = d21x_direction;
	gc->direction_input = d21x_input;
	gc->direction_output = d21x_output;
	gc->get = d21x_get;
	gc->set = d21x_set;
	gc->set_config = gpiochip_generic_config;
	irq = &gc->irq;
	gpio_irq_chip_set_chip(irq, &d21x_irq);
	irq->handler = handle_bad_irq;
	irq->parent_handler = d21x_handle;
	irq->num_parents = soc->irq_banks;
	irq->parents = pc->parents;
	irq->map = pc->map;
	irq->init_hw = d21x_irq_init_hw;
	irq->init_valid_mask = d21x_valid;
	return devm_gpiochip_add_data(dev, gc, pc);
}

static const struct of_device_id d21x_match[] = {
	{ .compatible = "artinchip,d213-pinctrl", .data = &d213_soc },
	{ .compatible = "artinchip,d33x-pinctrl", .data = &d33x_soc },
	{ }
};

static struct platform_driver d21x_driver = {
	.probe = d21x_probe,
	.driver = {
		.name = "artinchip-d21x-pinctrl",
		.of_match_table = d21x_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(d21x_driver);
