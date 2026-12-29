// SPDX-License-Identifier: GPL-2.0-only
/* ArtInChip D21x battery-backed seconds counter and alarm */
#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/rtc.h>

#define CTL		0x00
#define COUNT_EN	BIT(0)
#define ALARM_EN	BIT(2)
#define INIT		0x04
#define IRQ_EN		0x08
#define IRQ_STATUS	0x0c
#define ALARM_IRQ	BIT(0)
#define TIME_SET	0x20
#define ALARM_SET	0x30
#define KEY		0xfc
#define UNLOCK		0xac
#define COUNTER		0x800

struct d21x_rtc {
	void __iomem *base;
	struct rtc_device *rtc;
	spinlock_t lock;
};

/* The key protects the whole backup domain. Serialize all writers, including
 * the alarm handler, and leave calibration and backup storage untouched.
 */
static void d21x_write(void __iomem *base, unsigned int reg, u8 val)
{
	writeb(UNLOCK, base + KEY);
	writeb(val, base + reg);
	writeb(0, base + KEY);
}

static void d21x_seconds(void __iomem *base, unsigned int reg, u32 seconds)
{
	unsigned int i;

	writeb(UNLOCK, base + KEY);
	for (i = 0; i < 4; i++)
		writeb(seconds >> (8 * i), base + reg + 4 * i);
	writeb(0, base + KEY);
}

static int d21x_read_time(struct device *dev, struct rtc_time *tm)
{
	struct d21x_rtc *chip = dev_get_drvdata(dev);

	if (!(readb(chip->base + CTL) & COUNT_EN))
		return -EINVAL;
	rtc_time64_to_tm(readl(chip->base + COUNTER), tm);
	return 0;
}

static int d21x_set_time(struct device *dev, struct rtc_time *tm)
{
	struct d21x_rtc *chip = dev_get_drvdata(dev);
	void __iomem *base = chip->base;
	u8 ctl;

	guard(spinlock_irqsave)(&chip->lock);
	ctl = readb(base + CTL);
	d21x_write(base, CTL, ctl & ~COUNT_EN);
	d21x_seconds(base, TIME_SET, rtc_tm_to_time64(tm));
	d21x_write(base, INIT, 1);
	d21x_write(base, CTL, ctl | COUNT_EN);
	return 0;
}

static void d21x_arm(void __iomem *base, bool enable)
{
	u8 mask = readb(base + IRQ_EN) & ~ALARM_IRQ;
	u8 ctl = readb(base + CTL) & ~ALARM_EN;

	d21x_write(base, IRQ_EN, mask);
	d21x_write(base, CTL, ctl);
	d21x_write(base, IRQ_STATUS, ALARM_IRQ);
	if (enable) {
		d21x_write(base, CTL, ctl | ALARM_EN);
		d21x_write(base, IRQ_EN, mask | ALARM_IRQ);
	}
}

static int d21x_alarm_enable(struct device *dev, unsigned int enable)
{
	struct d21x_rtc *chip = dev_get_drvdata(dev);

	guard(spinlock_irqsave)(&chip->lock);
	d21x_arm(chip->base, enable);
	return 0;
}

static int d21x_read_alarm(struct device *dev, struct rtc_wkalrm *alarm)
{
	struct d21x_rtc *chip = dev_get_drvdata(dev);
	void __iomem *base = chip->base;
	u32 seconds = 0;
	int i;

	guard(spinlock_irqsave)(&chip->lock);
	for (i = 3; i >= 0; i--)
		seconds = (seconds << 8) | readb(base + ALARM_SET + 4 * i);
	rtc_time64_to_tm(seconds, &alarm->time);
	alarm->enabled = !!(readb(base + CTL) & ALARM_EN);
	alarm->pending = !!(readb(base + IRQ_STATUS) & ALARM_IRQ);
	return 0;
}

static int d21x_set_alarm(struct device *dev, struct rtc_wkalrm *alarm)
{
	struct d21x_rtc *chip = dev_get_drvdata(dev);

	guard(spinlock_irqsave)(&chip->lock);
	d21x_arm(chip->base, false);
	d21x_seconds(chip->base, ALARM_SET, rtc_tm_to_time64(&alarm->time));
	if (alarm->enabled)
		d21x_arm(chip->base, true);
	return 0;
}

static irqreturn_t d21x_alarm(int irq, void *data)
{
	struct d21x_rtc *chip = data;

	scoped_guard(spinlock_irqsave, &chip->lock) {
		if (!(readb(chip->base + IRQ_STATUS) & ALARM_IRQ))
			return IRQ_NONE;
		d21x_arm(chip->base, false);
	}
	rtc_update_irq(chip->rtc, 1, RTC_IRQF | RTC_AF);
	return IRQ_HANDLED;
}

static const struct rtc_class_ops d21x_ops = {
	.read_time = d21x_read_time,
	.set_time = d21x_set_time,
	.read_alarm = d21x_read_alarm,
	.set_alarm = d21x_set_alarm,
	.alarm_irq_enable = d21x_alarm_enable,
};

static int d21x_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct d21x_rtc *chip;
	struct clk *clk;
	int irq, ret;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;
	chip->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(chip->base))
		return PTR_ERR(chip->base);
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "cannot enable RTC clock\n");
	if (clk_get_rate(clk) != 32768)
		return -EINVAL;
	chip->rtc = devm_rtc_allocate_device(dev);
	if (IS_ERR(chip->rtc))
		return PTR_ERR(chip->rtc);
	platform_set_drvdata(pdev, chip);
	spin_lock_init(&chip->lock);
	chip->rtc->ops = &d21x_ops;
	chip->rtc->range_max = U32_MAX;
	ret = devm_request_irq(dev, irq, d21x_alarm, 0, dev_name(dev), chip);
	if (ret)
		return ret;
	return devm_rtc_register_device(chip->rtc);
}

static const struct of_device_id d21x_match[] = {
	{ .compatible = "artinchip,d213-rtc" },
	{ }
};
MODULE_DEVICE_TABLE(of, d21x_match);

static struct platform_driver d21x_driver = {
	.probe = d21x_probe,
	.driver = {
		.name = "rtc-artinchip-d21x",
		.of_match_table = d21x_match,
	},
};
module_platform_driver(d21x_driver);

MODULE_DESCRIPTION("ArtInChip D21x real-time clock");
MODULE_LICENSE("GPL");
