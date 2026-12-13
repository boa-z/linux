// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ArtInChip D21x watchdog timer
 * Register layout and command sequences from ArtInChip Luban's
 * artinchip_wdt.c (Dehuang Wu and Matteo, Artinchip Technology Co., Ltd).
 */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/watchdog.h>

#define D21X_CTRL		0x000
#define D21X_ENABLE		BIT(0)
#define D21X_PROFILE		GENMASK(27, 24)
#define D21X_WRITE_PROTECT	GENMASK(29, 28)
#define D21X_COUNT		0x004
#define D21X_IRQ_EN		0x008
#define D21X_IRQ_STATUS		0x00c
#define D21X_IRQ_TIMEOUT	BIT(0)
#define D21X_FEED_MIN(n)	(0x040 + (n) * 0x10)
#define D21X_IRQ_LIMIT(n)	(0x044 + (n) * 0x10)
#define D21X_RESET_LIMIT(n)	(0x048 + (n) * 0x10)
#define D21X_CMD		0x0e8
#define D21X_CLEAR_FIRST	0xa1c55555
#define D21X_CLEAR_SECOND	0xa1caaaaa

/* The watchdog tick is independent of the CMU interface clock. */
#define D21X_TICKS_PER_SEC	32000

struct d21x_wdt {
	struct watchdog_device wdd;
	void __iomem *base;
	struct clk *clk;
	struct reset_control *rst;
	u32 profile;
};

static int d21x_wdt_ping(struct watchdog_device *wdd)
{
	struct d21x_wdt *wdt = watchdog_get_drvdata(wdd);

	writel(D21X_CLEAR_FIRST, wdt->base + D21X_CMD);
	writel(D21X_CLEAR_SECOND, wdt->base + D21X_CMD);
	return 0;
}

static void d21x_wdt_program(struct watchdog_device *wdd)
{
	struct d21x_wdt *wdt = watchdog_get_drvdata(wdd);
	u32 irq_time = wdd->timeout - wdd->pretimeout;

	writel(0, wdt->base + D21X_IRQ_EN);
	/* Allow immediate feeds and clear before shortening a live timeout. */
	writel(0, wdt->base + D21X_FEED_MIN(wdt->profile));
	d21x_wdt_ping(wdd);
	writel(wdd->timeout * D21X_TICKS_PER_SEC, wdt->base + D21X_RESET_LIMIT(wdt->profile));
	writel(irq_time * D21X_TICKS_PER_SEC, wdt->base + D21X_IRQ_LIMIT(wdt->profile));
	writel(D21X_IRQ_TIMEOUT, wdt->base + D21X_IRQ_STATUS);
	if (wdd->pretimeout)
		writel(D21X_IRQ_TIMEOUT, wdt->base + D21X_IRQ_EN);
}

static int d21x_wdt_start(struct watchdog_device *wdd)
{
	struct d21x_wdt *wdt = watchdog_get_drvdata(wdd);

	d21x_wdt_program(wdd);
	writel(D21X_ENABLE, wdt->base + D21X_CTRL);
	return 0;
}

static int d21x_wdt_stop(struct watchdog_device *wdd)
{
	struct d21x_wdt *wdt = watchdog_get_drvdata(wdd);

	writel(0, wdt->base + D21X_IRQ_EN);
	writel(0, wdt->base + D21X_CTRL);
	return 0;
}

static int d21x_wdt_set_timeout(struct watchdog_device *wdd, unsigned int timeout)
{
	wdd->timeout = timeout;
	if (wdd->pretimeout >= timeout)
		wdd->pretimeout = 0;
	if (watchdog_hw_running(wdd))
		d21x_wdt_program(wdd);
	return 0;
}

static int d21x_wdt_set_pretimeout(struct watchdog_device *wdd, unsigned int pretimeout)
{
	wdd->pretimeout = pretimeout;
	if (watchdog_hw_running(wdd))
		d21x_wdt_program(wdd);
	return 0;
}

static unsigned int d21x_wdt_get_timeleft(struct watchdog_device *wdd)
{
	struct d21x_wdt *wdt = watchdog_get_drvdata(wdd);
	u32 elapsed = readl(wdt->base + D21X_COUNT) / D21X_TICKS_PER_SEC;

	return wdd->timeout - min(wdd->timeout, elapsed);
}

static int d21x_wdt_restart(struct watchdog_device *wdd, unsigned long action, void *data)
{
	struct d21x_wdt *wdt = watchdog_get_drvdata(wdd);

	writel(0, wdt->base + D21X_IRQ_EN);
	writel(0, wdt->base + D21X_RESET_LIMIT(wdt->profile));
	writel(D21X_ENABLE, wdt->base + D21X_CTRL);
	mdelay(100);
	return -EIO;
}

static irqreturn_t d21x_wdt_irq(int irq, void *arg)
{
	struct d21x_wdt *wdt = arg;

	if (!(readl(wdt->base + D21X_IRQ_STATUS) & D21X_IRQ_TIMEOUT))
		return IRQ_NONE;
	writel(D21X_IRQ_TIMEOUT, wdt->base + D21X_IRQ_STATUS);
	watchdog_notify_pretimeout(&wdt->wdd);
	return IRQ_HANDLED;
}

static const struct watchdog_info d21x_wdt_info = {
	.identity = "ArtInChip D21x watchdog",
	.options = WDIOF_KEEPALIVEPING | WDIOF_MAGICCLOSE | WDIOF_SETTIMEOUT | WDIOF_PRETIMEOUT,
};

static const struct watchdog_ops d21x_wdt_ops = {
	.owner = THIS_MODULE,
	.start = d21x_wdt_start,
	.stop = d21x_wdt_stop,
	.ping = d21x_wdt_ping,
	.set_timeout = d21x_wdt_set_timeout,
	.set_pretimeout = d21x_wdt_set_pretimeout,
	.get_timeleft = d21x_wdt_get_timeleft,
	.restart = d21x_wdt_restart,
};

static void d21x_wdt_release(void *arg)
{
	struct d21x_wdt *wdt = arg;

	/* Never reset or gate a live watchdog, including a locked one. */
	if (readl(wdt->base + D21X_CTRL) & D21X_ENABLE)
		return;
	reset_control_assert(wdt->rst);
	clk_disable_unprepare(wdt->clk);
}

static int d21x_wdt_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct watchdog_device *wdd;
	struct d21x_wdt *wdt;
	int irq, ret;
	u32 ctrl;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	wdt = devm_kzalloc(dev, sizeof(*wdt), GFP_KERNEL);
	if (!wdt)
		return -ENOMEM;
	wdt->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(wdt->base))
		return PTR_ERR(wdt->base);

	wdt->rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(wdt->rst))
		return dev_err_probe(dev, PTR_ERR(wdt->rst), "cannot get reset\n");
	wdt->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(wdt->clk))
		return dev_err_probe(dev, PTR_ERR(wdt->clk), "cannot get clock\n");
	ret = clk_prepare_enable(wdt->clk);
	if (ret)
		return dev_err_probe(dev, ret, "cannot enable clock\n");
	ret = reset_control_deassert(wdt->rst);
	if (ret) {
		clk_disable_unprepare(wdt->clk);
		return dev_err_probe(dev, ret, "cannot deassert reset\n");
	}
	ret = devm_add_action_or_reset(dev, d21x_wdt_release, wdt);
	if (ret)
		return ret;

	ctrl = readl(wdt->base + D21X_CTRL);
	if (ctrl & D21X_WRITE_PROTECT)
		return dev_err_probe(dev, -EBUSY, "firmware locked the watchdog\n");
	wdt->profile = FIELD_GET(D21X_PROFILE, ctrl);
	if (wdt->profile >= 4)
		return -EINVAL;

	wdd = &wdt->wdd;
	wdd->parent = dev;
	wdd->info = &d21x_wdt_info;
	wdd->ops = &d21x_wdt_ops;
	wdd->min_timeout = 1;
	wdd->max_timeout = 3600;
	wdd->timeout = 10;
	watchdog_init_timeout(wdd, 0, dev);
	watchdog_set_drvdata(wdd, wdt);
	watchdog_set_nowayout(wdd, WATCHDOG_NOWAYOUT);
	watchdog_stop_on_reboot(wdd);
	watchdog_stop_on_unregister(wdd);
	/* Prefer firmware system reset when available. */
	watchdog_set_restart_priority(wdd, 0);

	if (ctrl & D21X_ENABLE) {
		d21x_wdt_program(wdd);
		set_bit(WDOG_HW_RUNNING, &wdd->status);
	}
	ret = devm_request_irq(dev, irq, d21x_wdt_irq, 0, dev_name(dev), wdt);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request interrupt\n");

	return devm_watchdog_register_device(dev, wdd);
}

static const struct of_device_id d21x_wdt_match[] = {
	{ .compatible = "artinchip,d213-wdt" },
	{ }
};
MODULE_DEVICE_TABLE(of, d21x_wdt_match);

static struct platform_driver d21x_wdt_driver = {
	.probe = d21x_wdt_probe,
	.driver = {
		.name = "artinchip-d21x-wdt",
		.of_match_table = d21x_wdt_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(d21x_wdt_driver);

MODULE_DESCRIPTION("ArtInChip D21x watchdog timer");
MODULE_LICENSE("GPL");
