// SPDX-License-Identifier: GPL-2.0-only
/* ArtInChip D213 and D33x I2C controller */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/reset.h>

#define AIC_CTL			0x00
#define  AIC_MASTER		BIT(0)
#define  AIC_TARGET_DISABLE	BIT(1)
#define  AIC_STANDARD		BIT(4)
#define  AIC_FAST		BIT(5)
#define  AIC_RESTART_EN		BIT(6)
#define AIC_ADDR		0x04
#define AIC_DATA		0x10
#define  AIC_READ		BIT(8)
#define  AIC_STOP		BIT(9)
#define  AIC_RESTART		BIT(10)
#define AIC_SS_HIGH		0x20
#define AIC_SS_LOW		0x24
#define AIC_FS_HIGH		0x28
#define AIC_FS_LOW		0x2c
#define AIC_SDA_HOLD		0x30
#define AIC_MASK		0x38
#define AIC_CLEAR		0x3c
#define AIC_RAW			0x40
#define  AIC_RX_UNDER		BIT(0)
#define  AIC_RX_OVER		BIT(1)
#define  AIC_RX_FULL		BIT(2)
#define  AIC_TX_OVER		BIT(3)
#define  AIC_TX_EMPTY		BIT(4)
#define  AIC_TX_ABORT		BIT(6)
#define  AIC_STOP_DET		BIT(9)
#define AIC_ENABLE		0x48
#define  AIC_EN			BIT(0)
#define  AIC_ABORT		BIT(1)
#define AIC_ENABLED		0x4c
#define AIC_STATUS		0x50
#define  AIC_ACTIVE		BIT(0)
#define  AIC_MASTER_ACTIVE	BIT(5)
#define AIC_ABORT_SOURCE	0x54
#define  AIC_ADDR_NACK		BIT(0)
#define  AIC_DATA_NACK		BIT(3)
#define  AIC_ARB_LOST		BIT(12)
#define  AIC_SDA_STUCK		BIT(17)
#define AIC_RX_THRESHOLD	0x90
#define AIC_TX_THRESHOLD	0x94
#define AIC_TX_LEVEL		0x98
#define AIC_RX_LEVEL		0x9c

#define AIC_DEPTH		8
#define AIC_FIFO_ERROR		(AIC_RX_UNDER | AIC_RX_OVER | AIC_TX_OVER)
#define AIC_IRQS		(AIC_FIFO_ERROR | AIC_TX_ABORT | AIC_STOP_DET | AIC_RX_FULL)

struct aic_i2c {
	struct i2c_adapter adap;
	void __iomem *base;
	struct clk *clk;
	struct reset_control *rst;
	struct i2c_timings timings;
	struct completion done;
	int irq;
	int error;
	struct i2c_msg *msgs;
	int num;
	int index;
	unsigned int issued;
	unsigned int received;
};

static int aic_i2c_configure(struct aic_i2c *i2c)
{
	struct i2c_timings *t = &i2c->timings;
	unsigned long rate = clk_get_rate(i2c->clk);
	bool fast = t->bus_freq_hz == I2C_MAX_FAST_MODE_FREQ;
	u32 ctl = AIC_MASTER | AIC_TARGET_DISABLE | AIC_RESTART_EN;
	u32 period, low, high, hold;

	if (!rate || (!fast && t->bus_freq_hz != I2C_MAX_STANDARD_MODE_FREQ))
		return -EINVAL;

	/* Allow at least 1.3 us low in Fast mode. The controller adds one
	 * cycle to LCNT and nine cycles to HCNT including the spike filter.
	 */
	period = DIV_ROUND_UP(rate, t->bus_freq_hz);
	low = DIV_ROUND_UP(period * (fast ? 52 : 50), 100);
	high = period - low;
	if (low <= 1 || high <= 9 || low - 1 > U16_MAX || high - 9 > U16_MAX)
		return -ERANGE;

	writel(low - 1, i2c->base + (fast ? AIC_FS_LOW : AIC_SS_LOW));
	writel(high - 9, i2c->base + (fast ? AIC_FS_HIGH : AIC_SS_HIGH));
	if (t->sda_hold_ns) {
		hold = DIV_ROUND_UP_ULL((u64)rate * t->sda_hold_ns, NSEC_PER_SEC);
		if (hold > U8_MAX || hold >= low)
			return -ERANGE;
		writel(hold | (hold << 16), i2c->base + AIC_SDA_HOLD);
	}
	writel(ctl | (fast ? AIC_FAST : AIC_STANDARD), i2c->base + AIC_CTL);
	writel(0, i2c->base + AIC_RX_THRESHOLD);
	writel(AIC_DEPTH / 2 - 1, i2c->base + AIC_TX_THRESHOLD);
	return 0;
}

static int aic_i2c_abort_error(struct aic_i2c *i2c)
{
	u32 cause = readl(i2c->base + AIC_ABORT_SOURCE);

	if (cause & AIC_ARB_LOST)
		return -EAGAIN;
	if (cause & AIC_SDA_STUCK)
		return -ETIMEDOUT;
	if (cause & AIC_ADDR_NACK)
		return -ENXIO;
	if (cause & AIC_DATA_NACK)
		return -EREMOTEIO;
	return -EIO;
}

static int aic_i2c_service(struct aic_i2c *i2c, bool stop)
{
	u32 ready = readl(i2c->base + AIC_RX_LEVEL);
	u32 level = readl(i2c->base + AIC_TX_LEVEL);
	u32 mask = AIC_IRQS;
	unsigned int space;

	if (ready > AIC_DEPTH || level > AIC_DEPTH)
		return -EIO;
	space = AIC_DEPTH - level;

	while (i2c->index < i2c->num) {
		struct i2c_msg *msg = &i2c->msgs[i2c->index];
		bool read = msg->flags & I2C_M_RD;
		unsigned int len = msg->len;
		bool need_count = false;

		if (ready && (!read || ready > i2c->issued - i2c->received))
			return -EIO;
		while (ready) {
			msg->buf[i2c->received++] = readl(i2c->base + AIC_DATA);
			ready--;
		}

		/* Request only the SMBus count byte until the STOP position is
		 * known. The initial length includes the count and optional PEC.
		 */
		if (msg->flags & I2C_M_RECV_LEN) {
			if (!i2c->received) {
				need_count = true;
				len = 1;
			} else {
				if (!msg->buf[0] || msg->buf[0] > I2C_SMBUS_BLOCK_MAX)
					return -EPROTO;
				len += msg->buf[0];
			}
		}

		/* Each outstanding read reserves space for one response. */
		while (!stop && space > 0 && i2c->issued < len &&
		       (!read || i2c->issued - i2c->received < AIC_DEPTH)) {
			u32 cmd = read ? AIC_READ : msg->buf[i2c->issued];

			if (i2c->index && !i2c->issued)
				cmd |= AIC_RESTART;
			if (!need_count && i2c->index == i2c->num - 1 && i2c->issued == len - 1)
				cmd |= AIC_STOP;
			writel(cmd, i2c->base + AIC_DATA);
			i2c->issued++;
			space--;
			if (readl(i2c->base + AIC_RAW) & AIC_TX_ABORT)
				return aic_i2c_abort_error(i2c);
		}

		if (i2c->issued < len) {
			if (!read || i2c->issued - i2c->received < AIC_DEPTH)
				mask |= AIC_TX_EMPTY;
			break;
		}
		if (read && i2c->received < len)
			break;
		i2c->index++;
		i2c->issued = 0;
		i2c->received = 0;
	}

	if (ready)
		return -EIO;
	if (stop)
		return i2c->index == i2c->num ? 0 : -EIO;
	writel(mask, i2c->base + AIC_MASK);
	return 0;
}

static irqreturn_t aic_i2c_irq(int irq, void *data)
{
	struct aic_i2c *i2c = data;
	u32 status = readl(i2c->base + AIC_RAW) & readl(i2c->base + AIC_MASK);

	if (!status)
		return IRQ_NONE;

	/* Clearing TX_ABORT also clears the abort source. */
	if (status & AIC_TX_ABORT)
		i2c->error = aic_i2c_abort_error(i2c);
	else if (status & AIC_FIFO_ERROR)
		i2c->error = -EIO;
	else
		i2c->error = aic_i2c_service(i2c, status & AIC_STOP_DET);

	writel(status, i2c->base + AIC_CLEAR);
	if (i2c->error || (status & AIC_STOP_DET)) {
		writel(0, i2c->base + AIC_MASK);
		complete(&i2c->done);
	}
	return IRQ_HANDLED;
}

static int aic_i2c_enable(struct aic_i2c *i2c, bool on)
{
	u32 val;

	writel(on ? AIC_EN : 0, i2c->base + AIC_ENABLE);
	return readl_poll_timeout(i2c->base + AIC_ENABLED, val,
				  !!(val & AIC_EN) == on, 10, 10000);
}

/* An incomplete transfer may be holding SCL while waiting for another
 * command. Abort before disabling, but only if this controller owns the bus.
 */
static int aic_i2c_disable(struct aic_i2c *i2c, bool abort)
{
	u32 val;
	int ret;

	writel(0, i2c->base + AIC_MASK);
	if (abort && (readl(i2c->base + AIC_STATUS) & AIC_MASTER_ACTIVE)) {
		writel(AIC_EN | AIC_ABORT, i2c->base + AIC_ENABLE);
		ret = readl_poll_timeout(i2c->base + AIC_ENABLE, val,
					 !(val & AIC_ABORT), 10, 10000);
		if (ret)
			goto reset;
	}
	ret = aic_i2c_enable(i2c, false);
	if (!ret)
		return 0;

reset:
	/* The next transfer programs timings and thresholds from scratch. */
	ret = reset_control_assert(i2c->rst);
	if (ret)
		return ret;
	udelay(1);
	ret = reset_control_deassert(i2c->rst);
	if (ret)
		return ret;
	writel(0, i2c->base + AIC_MASK);
	return aic_i2c_enable(i2c, false);
}

static int aic_i2c_xfer(struct i2c_adapter *adap, struct i2c_msg *msgs, int num)
{
	/* SMBus emulation handles the PEC byte but passes the client flag. */
	const u16 supported = I2C_M_RD | I2C_M_DMA_SAFE | I2C_M_RECV_LEN | I2C_CLIENT_PEC;
	struct aic_i2c *i2c = i2c_get_adapdata(adap);
	int i, ret, disabled;
	u32 val;

	/* The target register is writable only while disabled. */
	for (i = 0; i < num; i++) {
		if (msgs[i].addr > 0x7f || msgs[i].addr != msgs[0].addr ||
		    (msgs[i].flags & ~supported))
			return -EOPNOTSUPP;
		if ((msgs[i].flags & I2C_M_RECV_LEN) &&
		    (i != num - 1 || !(msgs[i].flags & I2C_M_RD) || msgs[i].len > 2))
			return -EOPNOTSUPP;
	}

	ret = aic_i2c_disable(i2c, false);
	if (ret)
		return ret;
	ret = aic_i2c_configure(i2c);
	if (ret)
		return ret;
	writel(msgs[0].addr, i2c->base + AIC_ADDR);
	writel(GENMASK(14, 0), i2c->base + AIC_CLEAR);
	ret = aic_i2c_enable(i2c, true);
	if (ret)
		goto disable;
	ret = readl_poll_timeout(i2c->base + AIC_STATUS, val,
				 !(val & AIC_ACTIVE), 50, 20000);
	if (ret) {
		ret = -EBUSY;
		goto disable;
	}

	reinit_completion(&i2c->done);
	i2c->msgs = msgs;
	i2c->num = num;
	i2c->index = 0;
	i2c->issued = 0;
	i2c->received = 0;
	writel(AIC_IRQS | AIC_TX_EMPTY, i2c->base + AIC_MASK);
	if (!wait_for_completion_timeout(&i2c->done, adap->timeout)) {
		/* A terminal IRQ can race the timeout. Quiesce the handler before
		 * checking its result or sampling the cause of a pending abort.
		 */
		disable_irq(i2c->irq);
		writel(0, i2c->base + AIC_MASK);
		val = readl(i2c->base + AIC_RAW);
		if (try_wait_for_completion(&i2c->done)) {
			ret = i2c->error;
		} else if (val & AIC_TX_ABORT) {
			ret = aic_i2c_abort_error(i2c);
		} else {
			dev_warn_ratelimited(&adap->dev,
				"timeout addr=%#x irq=%#x status=%#x tx=%u rx=%u\n",
				msgs[0].addr, val, readl(i2c->base + AIC_STATUS),
				readl(i2c->base + AIC_TX_LEVEL),
				readl(i2c->base + AIC_RX_LEVEL));
			ret = -ETIMEDOUT;
		}
		enable_irq(i2c->irq);
	} else {
		ret = i2c->error;
	}

disable:
	disabled = aic_i2c_disable(i2c, ret != 0);
	if (disabled || ret)
		return disabled ?: ret;

	/* Preserve the original lengths across arbitration retries. */
	if (msgs[num - 1].flags & I2C_M_RECV_LEN)
		msgs[num - 1].len += msgs[num - 1].buf[0];
	return num;
}

static u32 aic_i2c_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C | (I2C_FUNC_SMBUS_EMUL_ALL & ~I2C_FUNC_SMBUS_QUICK);
}

static const struct i2c_algorithm aic_i2c_algo = {
	.xfer = aic_i2c_xfer,
	.functionality = aic_i2c_func,
};

static const struct i2c_adapter_quirks aic_i2c_quirks = {
	.flags = I2C_AQ_NO_ZERO_LEN,
};

static int aic_i2c_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct aic_i2c *i2c;
	int ret;

	i2c = devm_kzalloc(dev, sizeof(*i2c), GFP_KERNEL);
	if (!i2c)
		return -ENOMEM;
	i2c->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(i2c->base))
		return PTR_ERR(i2c->base);
	i2c->irq = platform_get_irq(pdev, 0);
	if (i2c->irq < 0)
		return i2c->irq;
	i2c->clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(i2c->clk))
		return dev_err_probe(dev, PTR_ERR(i2c->clk), "cannot enable clock\n");
	i2c->rst = devm_reset_control_get_exclusive_deasserted(dev, NULL);
	if (IS_ERR(i2c->rst))
		return dev_err_probe(dev, PTR_ERR(i2c->rst), "cannot release reset\n");

	ret = aic_i2c_disable(i2c, true);
	if (ret)
		return dev_err_probe(dev, ret, "controller busy\n");
	i2c_parse_fw_timings(dev, &i2c->timings, true);
	ret = aic_i2c_configure(i2c);
	if (ret)
		return dev_err_probe(dev, ret, "invalid bus timings\n");

	init_completion(&i2c->done);
	ret = devm_request_irq(dev, i2c->irq, aic_i2c_irq, 0, dev_name(dev), i2c);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request interrupt\n");

	i2c->adap.owner = THIS_MODULE;
	i2c->adap.algo = &aic_i2c_algo;
	i2c->adap.quirks = &aic_i2c_quirks;
	i2c->adap.retries = 3;
	i2c->adap.dev.parent = dev;
	device_set_node(&i2c->adap.dev, dev_fwnode(dev));
	strscpy(i2c->adap.name, device_get_match_data(dev) ?: "ArtInChip D213 I2C");
	i2c_set_adapdata(&i2c->adap, i2c);
	return devm_i2c_add_adapter(dev, &i2c->adap);
}

static const struct of_device_id aic_i2c_match[] = {
	{ .compatible = "artinchip,d213-i2c" },
	{ .compatible = "artinchip,d33x-i2c", .data = "ArtInChip D33x I2C" },
	{ }
};
MODULE_DEVICE_TABLE(of, aic_i2c_match);

static struct platform_driver aic_i2c_driver = {
	.probe = aic_i2c_probe,
	.driver = {
		.name = "i2c-artinchip",
		.of_match_table = aic_i2c_match,
	},
};
module_platform_driver(aic_i2c_driver);

MODULE_DESCRIPTION("ArtInChip D213 and D33x I2C controller");
MODULE_LICENSE("GPL");
