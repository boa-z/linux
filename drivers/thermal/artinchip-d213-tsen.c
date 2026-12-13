// SPDX-License-Identifier: GPL-2.0-only
/* ArtInChip D213 on-chip temperature sensors */
#include <linux/clk.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/thermal.h>

#define TSEN_CTRL		0x000
#define TSEN_ENABLE		BIT(0)
#define TSEN_ACQUIRE		GENMASK(15, 8)
#define TSEN_CHANNEL(n)		BIT(16 + (n))
#define TSEN_IRQ		0x004
#define TSEN_CH(n)		(0x100 + 0x20 * (n))
#define CH_CONFIG		0x00
#define CH_SINGLE		BIT(0)
#define CH_ACQUIRE		GENMASK(15, 8)
#define CH_FILTER		0x08
#define CH_AVERAGE_8		3
#define CH_DATA			0x0c
#define CH_STATUS		0x10
#define CH_READY		BIT(16)
#define CH_OVERRUN		BIT(17)
#define TSEN_CODE_MAX		4095

struct d213_sensor {
	struct d213_tsen *tsen;
	unsigned int id;
	int reference;
};

struct d213_tsen {
	struct device *dev;
	void __iomem *base;
	struct mutex lock; /* Both channels use the same acquisition control. */
	int reference_mc;
	struct d213_sensor sensors[2];
};

static int d213_tsen_calibrate(struct device *dev, struct d213_tsen *tsen)
{
	u32 revision, delta, trim, codes;
	int reference_mv = 3000;
	unsigned int i;
	int ret;

	ret = nvmem_cell_read_variable_le_u32(dev, "cp-version", &revision);
	if (ret)
		return ret;
	if (!revision || revision > 0x3f)
		return -ENODATA;

	ret = nvmem_cell_read_variable_le_u32(dev, "temperature", &delta);
	if (ret)
		return ret;
	ret = nvmem_cell_read_variable_le_u32(dev, "adc-codes", &codes);
	if (ret)
		return ret;
	if (delta > 0xf || codes > 0xffffff)
		return -EINVAL;

	/* The low temperature point uses sign-magnitude around 25 degrees C. */
	tsen->reference_mc = 25000 + (delta & 8 ? -1000 : 1000) * (int)(delta & 7);

	if (revision < 10) {
		ret = nvmem_cell_read_variable_le_u32(dev, "ldo-trim", &trim);
		if (ret)
			return ret;
		if (trim > 0xff)
			return -EINVAL;
		/*
		 * Before revision 10 the calibration code needs an LDO
		 * correction. Use the 2 mV integer step of the D21x HAL.
		 */
		reference_mv += 2 * ((int)trim - (trim > 0x80 ? 255 : 0));
	}

	for (i = 0; i < ARRAY_SIZE(tsen->sensors); i++) {
		struct d213_sensor *sensor = &tsen->sensors[i];
		int code = (codes >> (12 * i)) & TSEN_CODE_MAX;

		sensor->tsen = tsen;
		sensor->id = i;
		if (code && code != TSEN_CODE_MAX)
			sensor->reference = code * reference_mv / 3000;
	}
	return 0;
}

static int d213_tsen_get_temp(struct thermal_zone_device *zone, int *temp)
{
	/* CPU and analog sensor slopes in tenths of a millidegree per code. */
	static const int slope[] = { -1132, -1159 };
	struct d213_sensor *sensor = thermal_zone_device_priv(zone);
	struct d213_tsen *tsen = sensor->tsen;
	unsigned int id = sensor->id;
	void __iomem *ch = tsen->base + TSEN_CH(id);
	u32 ctrl = TSEN_ENABLE | TSEN_ACQUIRE;
	int code, ret;
	u32 status;

	guard(mutex)(&tsen->lock);
	/* Arm the single-shot request with the module on and the channel off. */
	writel(ctrl, tsen->base + TSEN_CTRL);
	writel(CH_READY | CH_OVERRUN, ch + CH_STATUS);
	writel(CH_AVERAGE_8, ch + CH_FILTER);
	writel(CH_ACQUIRE, ch + CH_CONFIG);
	writel(CH_ACQUIRE | CH_SINGLE, ch + CH_CONFIG);
	writel(ctrl | TSEN_CHANNEL(id), tsen->base + TSEN_CTRL);
	ret = readl_poll_timeout(ch + CH_STATUS, status, status & (CH_READY | CH_OVERRUN),
				 20, 100000);
	if (ret) {
		dev_err_ratelimited(tsen->dev,
				    "channel %u timed out: ctrl=%#x cfg=%#x status=%#x\n",
				    id, readl(tsen->base + TSEN_CTRL),
				    readl(ch + CH_CONFIG), status);
	} else {
		code = readl(ch + CH_DATA) & TSEN_CODE_MAX;
		if ((status & CH_OVERRUN) || !code || code == TSEN_CODE_MAX)
			ret = -EIO;
	}
	writel(ctrl, tsen->base + TSEN_CTRL);
	writel(0, ch + CH_CONFIG);
	writel(CH_READY | CH_OVERRUN, ch + CH_STATUS);
	writel(0, tsen->base + TSEN_CTRL);
	if (ret)
		return ret;

	*temp = tsen->reference_mc + DIV_ROUND_CLOSEST((code - sensor->reference) * slope[id], 10);
	return 0;
}

static const struct thermal_zone_device_ops d213_tsen_ops = {
	.get_temp = d213_tsen_get_temp,
};

static int d213_tsen_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct d213_tsen *tsen;
	struct reset_control *rst;
	struct clk *clk;
	unsigned int i, zones = 0;
	int ret;

	tsen = devm_kzalloc(dev, sizeof(*tsen), GFP_KERNEL);
	if (!tsen)
		return -ENOMEM;
	tsen->dev = dev;
	mutex_init(&tsen->lock);
	ret = d213_tsen_calibrate(dev, tsen);
	if (ret)
		return dev_err_probe(dev, ret, "factory calibration unavailable\n");

	tsen->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(tsen->base))
		return PTR_ERR(tsen->base);
	clk = devm_clk_get_enabled(dev, "adc");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "ADC clock unavailable\n");
	rst = devm_reset_control_get_shared_deasserted(dev, "adc");
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "ADC interface unavailable\n");
	clk = devm_clk_get_enabled(dev, "bus");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "sensor clock unavailable\n");
	rst = devm_reset_control_get_exclusive_deasserted(dev, "bus");
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "sensor reset unavailable\n");

	/* Sample on demand, with neither periodic conversion nor alarms. */
	writel(0, tsen->base + TSEN_IRQ);
	writel(0, tsen->base + TSEN_CTRL);
	for (i = 0; i < ARRAY_SIZE(tsen->sensors); i++) {
		struct d213_sensor *sensor = &tsen->sensors[i];
		struct thermal_zone_device *zone;

		if (!sensor->reference || sensor->reference >= TSEN_CODE_MAX) {
			dev_warn(dev, "invalid calibration for sensor %u\n", i);
			continue;
		}
		zone = devm_thermal_of_zone_register(dev, i, sensor, &d213_tsen_ops);
		if (IS_ERR(zone)) {
			if (PTR_ERR(zone) == -ENODEV)
				continue;
			return dev_err_probe(dev, PTR_ERR(zone), "cannot register sensor %u\n", i);
		}
		zones++;
	}
	return zones ? 0 : -ENODEV;
}

static const struct of_device_id d213_tsen_match[] = {
	{ .compatible = "artinchip,d213-tsen" },
	{ }
};
MODULE_DEVICE_TABLE(of, d213_tsen_match);

static struct platform_driver d213_tsen_driver = {
	.probe = d213_tsen_probe,
	.driver = {
		.name = "artinchip-d213-tsen",
		.of_match_table = d213_tsen_match,
	},
};
module_platform_driver(d213_tsen_driver);

MODULE_DESCRIPTION("ArtInChip D213 thermal sensors");
MODULE_LICENSE("GPL");
