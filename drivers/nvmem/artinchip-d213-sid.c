// SPDX-License-Identifier: GPL-2.0-only
/* ArtInChip D213 SID identification and temperature calibration */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/nvmem-provider.h>
#include <linux/platform_device.h>
#include <linux/reset.h>

#define D213_SID_CTL		0x000
#define D213_SID_STATE		GENMASK(11, 8)
#define D213_SID_IDLE		(2 << 8)
#define D213_SID_SHADOW		0x200

/* Preserve fuse offsets, but never fetch unrelated words from the bank. */
static const u32 d213_sid_masks[] = {
	/* The last word of the 128-bit chip ID contains the CP version. */
	[0x10 / 4 ... 0x1c / 4] = GENMASK(31, 0),
	[0x24 / 4] = GENMASK(23, 16),	/* DDR code and reference temperature */
	[0x28 / 4] = GENMASK(7, 0),	/* LDO trim */
	[0x2c / 4] = GENMASK(23, 0),	/* Two 12-bit ADC codes */
};

static int d213_sid_read(void *priv, unsigned int offset, void *val, size_t bytes)
{
	if (offset > sizeof(d213_sid_masks) || bytes > sizeof(d213_sid_masks) - offset)
		return -EINVAL;

	memcpy(val, priv + offset, bytes);
	return 0;
}

static int d213_sid_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct nvmem_config config = {
		.dev = dev,
		.name = "d213-sid",
		.id = NVMEM_DEVID_NONE,
		.type = NVMEM_TYPE_OTP,
		.read_only = true,
		.root_only = true,
		.reg_read = d213_sid_read,
		.size = sizeof(d213_sid_masks),
		/* Only the cached copy is byte addressable. */
		.word_size = 1,
		.stride = 1,
	};
	struct reset_control *rst;
	struct resource *res;
	void __iomem *base;
	struct clk *clk;
	__le32 *data;
	u32 val;
	int ret;

	base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(base))
		return PTR_ERR(base);
	if (resource_size(res) < D213_SID_SHADOW + config.size)
		return dev_err_probe(dev, -EINVAL, "missing calibration registers\n");

	data = devm_kzalloc(dev, config.size, GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "cannot enable SID clock\n");

	rst = devm_reset_control_get_exclusive_deasserted(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "cannot release SID reset\n");

	ret = readl_poll_timeout(base + D213_SID_CTL, val,
				 (val & D213_SID_STATE) == D213_SID_IDLE, 10, 10000);
	if (ret)
		return dev_err_probe(dev, ret, "SID shadow not ready\n");

	/* The shadow data is immutable. Gate the clock after taking a copy. */
	for (unsigned int i = 0; i < ARRAY_SIZE(d213_sid_masks); i++) {
		if (!d213_sid_masks[i])
			continue;

		val = readl(base + D213_SID_SHADOW + i * sizeof(*data));
		data[i] = cpu_to_le32(val & d213_sid_masks[i]);
	}
	devm_clk_put(dev, clk);

	config.priv = data;
	return PTR_ERR_OR_ZERO(devm_nvmem_register(dev, &config));
}

static const struct of_device_id d213_sid_of_match[] = {
	{ .compatible = "artinchip,d213-sid" },
	{ }
};
MODULE_DEVICE_TABLE(of, d213_sid_of_match);

static struct platform_driver d213_sid_driver = {
	.probe = d213_sid_probe,
	.driver = {
		.name = "d213-sid",
		.of_match_table = d213_sid_of_match,
	},
};
module_platform_driver(d213_sid_driver);

MODULE_DESCRIPTION("ArtInChip D213 SID identification and temperature calibration");
MODULE_LICENSE("GPL");
