// SPDX-License-Identifier: GPL-2.0-only
/* ArtInChip D21x pin controller */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/gpio/driver.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/pinctrl/pinconf.h>
#include <linux/pinctrl/pinconf-generic.h>
#include <linux/pinctrl/pinmux.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/string.h>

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
#define IRQ_BANKS	6
#define NPINS		112

static const struct d21x_bank {
	char name;
	u8 index;
	u8 first;
	u8 count;
} banks[] = {
	{ 'A', 0, 0, 12 }, { 'B', 1, 12, 12 }, { 'C', 2, 24, 8 },
	{ 'D', 3, 32, 28 }, { 'E', 4, 60, 20 }, { 'F', 5, 80, 16 },
	{ 'U', 14, 96, 4 }, { 'P', 15, 100, 12 },
};

struct d21x_line {
	void __iomem *bank;
	u8 pin;
};

struct d21x {
	void __iomem *base;
	raw_spinlock_t lock;
	struct gpio_chip gc;
	struct pinctrl_desc desc;
	struct pinctrl_pin_desc pins[NPINS];
	struct d21x_line lines[NPINS];
	unsigned int parents[IRQ_BANKS];
	unsigned int map[NPINS];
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

static const struct {
	const char *name;
	const unsigned int *pins;
	unsigned int count;
	u8 mux;
} groups[] = {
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

static int d21x_count(struct pinctrl_dev *pctldev)
{
	return ARRAY_SIZE(groups);
}

static const char *d21x_name(struct pinctrl_dev *pctldev, unsigned int id)
{
	return groups[id].name;
}

static int d21x_pins(struct pinctrl_dev *pctldev, unsigned int id,
		     const unsigned int **pins, unsigned int *count)
{
	*pins = groups[id].pins;
	*count = groups[id].count;
	return 0;
}

static const struct pinctrl_ops d21x_pctl_ops = {
	.get_groups_count = d21x_count,
	.get_group_name = d21x_name,
	.get_group_pins = d21x_pins,
	.dt_node_to_map = pinconf_generic_dt_node_to_map_all,
	.dt_free_map = pinconf_generic_dt_free_map,
};

static const char * const uart0_groups[] = { "uart0" };
static const char * const lvds1_groups[] = { "lvds1" };
static const char * const can0_groups[] = { "can0" };
static const char * const can1_groups[] = { "can1" };
static const char * const rmii0_groups[] = { "rmii0" };
static const char * const clkout2_groups[] = { "clkout2" };
static const char * const i2c3_groups[] = { "i2c3" };
static const char * const sdmc1_groups[] = { "sdmc1" };
static const char * const spi0_groups[] = { "spi0" };

static const struct pinfunction functions[] = {
	PINCTRL_PINFUNCTION("uart0", uart0_groups, ARRAY_SIZE(uart0_groups)),
	PINCTRL_PINFUNCTION("lvds1", lvds1_groups, ARRAY_SIZE(lvds1_groups)),
	PINCTRL_PINFUNCTION("can0", can0_groups, ARRAY_SIZE(can0_groups)),
	PINCTRL_PINFUNCTION("can1", can1_groups, ARRAY_SIZE(can1_groups)),
	PINCTRL_PINFUNCTION("rmii0", rmii0_groups, ARRAY_SIZE(rmii0_groups)),
	PINCTRL_PINFUNCTION("clkout2", clkout2_groups, ARRAY_SIZE(clkout2_groups)),
	PINCTRL_PINFUNCTION("i2c3", i2c3_groups, ARRAY_SIZE(i2c3_groups)),
	PINCTRL_PINFUNCTION("sdmc1", sdmc1_groups, ARRAY_SIZE(sdmc1_groups)),
	PINCTRL_PINFUNCTION("spi0", spi0_groups, ARRAY_SIZE(spi0_groups)),
};

static int d21x_function_count(struct pinctrl_dev *pctldev)
{
	return ARRAY_SIZE(functions);
}

static const char *d21x_function_name(struct pinctrl_dev *pctldev, unsigned int id)
{
	return functions[id].name;
}

static int d21x_groups(struct pinctrl_dev *pctldev, unsigned int func,
		       const char * const **names, unsigned int *count)
{
	*names = functions[func].groups;
	*count = functions[func].ngroups;
	return 0;
}

static int d21x_mux(struct pinctrl_dev *pctldev, unsigned int func, unsigned int group)
{
	struct d21x *pc = pinctrl_dev_get_drvdata(pctldev);
	unsigned int i;

	if (match_string(functions[func].groups, functions[func].ngroups,
			 groups[group].name) < 0)
		return -EINVAL;
	for (i = 0; i < groups[group].count; i++)
		d21x_config(pc, groups[group].pins[i], MUX, groups[group].mux);
	return 0;
}

static int d21x_request(struct pinctrl_dev *pctldev, struct pinctrl_gpio_range *range,
			unsigned int pin)
{
	d21x_config(pinctrl_dev_get_drvdata(pctldev), pin, MUX, 1);
	return 0;
}

static const struct pinmux_ops d21x_mux_ops = {
	.get_functions_count = d21x_function_count,
	.get_function_name = d21x_function_name,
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
	unsigned long pending;
	unsigned int i, pin;
	void __iomem *bank;

	chained_irq_enter(chip, desc);
	for (i = 0; i < IRQ_BANKS; i++) {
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
	bitmap_clear(mask, banks[IRQ_BANKS].first, count - banks[IRQ_BANKS].first);
}

static int d21x_irq_init_hw(struct gpio_chip *gc)
{
	struct d21x *pc = gpiochip_get_data(gc);
	unsigned int i;

	for (i = 0; i < IRQ_BANKS; i++) {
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
	struct pinctrl_dev *pctldev;
	struct reset_control *rst;
	struct gpio_irq_chip *irq;
	struct gpio_chip *gc;
	unsigned int i, j, n;
	struct clk *clk;
	struct d21x *pc;
	int ret;

	pc = devm_kzalloc(dev, sizeof(*pc), GFP_KERNEL);
	if (!pc)
		return -ENOMEM;
	pc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(pc->base))
		return PTR_ERR(pc->base);
	raw_spin_lock_init(&pc->lock);
	for (i = 0; i < IRQ_BANKS; i++) {
		ret = platform_get_irq(pdev, i);
		if (ret < 0)
			return ret;
		pc->parents[i] = ret;
	}

	for (i = 0; i < ARRAY_SIZE(banks); i++) {
		void __iomem *bank = pc->base + banks[i].index * 0x100;

		for (j = 0; j < banks[i].count; j++) {
			n = banks[i].first + j;
			pc->lines[n].bank = bank;
			pc->lines[n].pin = j;
			pc->pins[n].number = n;
			pc->pins[n].name = devm_kasprintf(dev, GFP_KERNEL, "P%c%u",
							 banks[i].name, j);
			if (!pc->pins[n].name)
				return -ENOMEM;
			if (i < IRQ_BANKS)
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
	pc->desc.pins = pc->pins;
	pc->desc.npins = NPINS;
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
	gc->ngpio = NPINS;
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
	irq->num_parents = IRQ_BANKS;
	irq->parents = pc->parents;
	irq->map = pc->map;
	irq->init_hw = d21x_irq_init_hw;
	irq->init_valid_mask = d21x_valid;
	return devm_gpiochip_add_data(dev, gc, pc);
}

static const struct of_device_id d21x_match[] = {
	{ .compatible = "artinchip,d213-pinctrl" },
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
