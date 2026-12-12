// SPDX-License-Identifier: GPL-2.0-only
/* ArtInChip D21x single-shot general purpose analog input */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/iio/iio.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>

#define GPAI_ENABLE		0x00
#define GPAI_GLOBAL		BIT(0)
#define GPAI_CHANNEL(n)		BIT(8 + (n))
#define GPAI_IRQ		0x04
#define GPAI_CH(n)		(0x100 + (n) * 0x40)
#define CH_CTRL			0x00
#define CH_AVG_8		GENMASK(25, 24)
#define CH_ACQUIRE		GENMASK(15, 8)
#define CH_SINGLE		BIT(0)
#define CH_IRQ			0x04
#define CH_READY		BIT(16)
#define CH_ERROR		BIT(17)
#define CH_READY_IE		BIT(0)
#define CH_ERROR_IE		BIT(1)
#define CH_FIFO			0x20
#define CH_FIFO_COUNT		GENMASK(30, 24)
#define CH_THRESHOLD_ONE	BIT(8)
#define CH_FLUSH		BIT(0)
#define CH_DATA			0x24

struct d21x_gpai {
	void __iomem *base;
	struct mutex lock; /* One conversion at a time across all inputs. */
	struct completion done;
	int irq;
	int result;
	int vref_uv;
};

static irqreturn_t d21x_gpai_irq(int irq, void *data)
{
	struct d21x_gpai *adc = data;
	u32 pending = readl(adc->base + GPAI_IRQ);
	void __iomem *ch;
	u32 status;

	pending &= (pending >> 16) & GENMASK(7, 0);
	if (!pending)
		return IRQ_NONE;
	ch = adc->base + GPAI_CH(__ffs(pending));
	status = readl(ch + CH_IRQ);
	writel(CH_ERROR | CH_READY, ch + CH_IRQ);
	if ((status & CH_ERROR) || !(status & CH_READY) ||
	    FIELD_GET(CH_FIFO_COUNT, readl(ch + CH_FIFO)) != 1)
		adc->result = -EIO;
	else
		adc->result = readl(ch + CH_DATA) & GENMASK(11, 0);
	complete(&adc->done);
	return IRQ_HANDLED;
}

static int d21x_gpai_read(struct iio_dev *indio, const struct iio_chan_spec *spec,
			  int *val, int *val2, long mask)
{
	struct d21x_gpai *adc = iio_priv(indio);
	unsigned int index = spec->channel;
	void __iomem *ch = adc->base + GPAI_CH(index);
	unsigned long done;

	if (mask == IIO_CHAN_INFO_SCALE) {
		*val = adc->vref_uv;
		*val2 = 1000 * 4096;
		return IIO_VAL_FRACTIONAL;
	}
	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;

	guard(mutex)(&adc->lock);
	reinit_completion(&adc->done);
	writel(GPAI_GLOBAL | GPAI_CHANNEL(index), adc->base + GPAI_ENABLE);
	writel(CH_THRESHOLD_ONE | CH_FLUSH, ch + CH_FIFO);
	writel(CH_ERROR | CH_READY | CH_READY_IE | CH_ERROR_IE, ch + CH_IRQ);
	writel(BIT(index), adc->base + GPAI_IRQ);
	writel(CH_AVG_8 | FIELD_PREP(CH_ACQUIRE, 47) | CH_SINGLE, ch + CH_CTRL);
	done = wait_for_completion_timeout(&adc->done, msecs_to_jiffies(100));
	writel(0, adc->base + GPAI_IRQ);
	writel(0, ch + CH_CTRL);
	writel(0, adc->base + GPAI_ENABLE);
	if (!done) {
		/* A late interrupt must not complete the next request. */
		synchronize_irq(adc->irq);
		return -ETIMEDOUT;
	}
	if (adc->result < 0)
		return adc->result;
	*val = adc->result;
	return IIO_VAL_INT;
}

static const struct iio_info d21x_gpai_info = {
	.read_raw = d21x_gpai_read,
};

static int d21x_gpai_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct iio_chan_spec *channels;
	struct reset_control *rst;
	struct d21x_gpai *adc;
	struct iio_dev *indio;
	struct clk *clk;
	unsigned int n = 0, seen = 0;
	int ret;

	indio = devm_iio_device_alloc(dev, sizeof(*adc));
	if (!indio)
		return -ENOMEM;
	adc = iio_priv(indio);
	channels = devm_kcalloc(dev, 8, sizeof(*channels), GFP_KERNEL);
	if (!channels)
		return -ENOMEM;
	device_for_each_child_node_scoped(dev, child) {
		u32 i;

		if (fwnode_property_read_u32(child, "reg", &i) || i >= 8 || (seen & BIT(i)))
			return -EINVAL;
		seen |= BIT(i);
		channels[n++] = (struct iio_chan_spec) {
			.type = IIO_VOLTAGE,
			.indexed = 1,
			.channel = i,
			.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
			.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),
		};
	}
	if (!n)
		return -EINVAL;
	adc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(adc->base))
		return PTR_ERR(adc->base);
	adc->irq = platform_get_irq(pdev, 0);
	if (adc->irq < 0)
		return adc->irq;
	adc->vref_uv = devm_regulator_get_enable_read_voltage(dev, "vref");
	if (adc->vref_uv < 0)
		return dev_err_probe(dev, adc->vref_uv, "no reference voltage\n");
	clk = devm_clk_get_enabled(dev, "adc");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "ADC clock unavailable\n");
	rst = devm_reset_control_get_shared_deasserted(dev, "adc");
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "ADC interface unavailable\n");
	clk = devm_clk_get_enabled(dev, "bus");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "bus clock unavailable\n");
	rst = devm_reset_control_get_exclusive_deasserted(dev, "bus");
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "GPAI reset unavailable\n");
	writel(0, adc->base + GPAI_IRQ);
	writel(0, adc->base + GPAI_ENABLE);
	mutex_init(&adc->lock);
	init_completion(&adc->done);
	ret = devm_request_irq(dev, adc->irq, d21x_gpai_irq, 0, dev_name(dev), adc);
	if (ret)
		return ret;
	indio->name = "d21x-gpai";
	indio->info = &d21x_gpai_info;
	indio->modes = INDIO_DIRECT_MODE;
	indio->channels = channels;
	indio->num_channels = n;
	return devm_iio_device_register(dev, indio);
}

static const struct of_device_id d21x_gpai_match[] = {
	{ .compatible = "artinchip,d213-gpai" },
	{ }
};
MODULE_DEVICE_TABLE(of, d21x_gpai_match);

static struct platform_driver d21x_gpai_driver = {
	.probe = d21x_gpai_probe,
	.driver = {
		.name = "artinchip-d21x-gpai",
		.of_match_table = d21x_gpai_match,
	},
};
module_platform_driver(d21x_gpai_driver);

MODULE_DESCRIPTION("ArtInChip D21x general purpose ADC");
MODULE_LICENSE("GPL");
