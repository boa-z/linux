// SPDX-License-Identifier: GPL-2.0-only
/* ArtInChip D21x SD host, read-only PIO bring-up */
#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/mmc/host.h>
#include <linux/mmc/mmc.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/scatterlist.h>

#define BLOCKS		0x00
#define BLKSIZE		0x04
#define ARG		0x08
#define CMD		0x0c
#define START		BIT(31)
#define HOLD		BIT(29)
#define UPDATE_CLK	BIT(21)
#define INIT_CLOCKS	BIT(15)
#define WAIT_DATA	BIT(13)
#define RESP		0x10
#define TIMEOUT_REG	0x20
#define STATUS		0x2c
#define FIFO_EMPTY	BIT(2)
#define CONTROL		0x30
#define IRQ_ENABLE	BIT(4)
#define CLK_CTRL	0x34
#define BUS_CTRL	0x38
#define IRQ_MASK	0x3c
#define MASKED		0x40
#define RAW		0x44
#define CMD_DONE	BIT(2)
#define DATA_DONE	BIT(3)
#define CMD_ERRORS	(BIT(1) | BIT(6) | BIT(8) | BIT(12))
#define DATA_ERRORS	(BIT(7) | GENMASK(11, 9) | BIT(13) | BIT(15))
#define DELAY_CTRL	0x104
#define FIFO		0x200

struct d21x_sd {
	void __iomem *base;
	struct clk *clk;
	struct completion done;
	u32 result;
	u32 buf[PAGE_SIZE / sizeof(u32)];
	int irq;
	int clock_error;
};

static irqreturn_t d21x_irq(int irq, void *arg)
{
	struct d21x_sd *sd = arg;
	u32 status = readl(sd->base + MASKED);

	if (!status)
		return IRQ_NONE;
	writel(0, sd->base + IRQ_MASK);
	writel(status, sd->base + RAW);
	sd->result = status;
	complete(&sd->done);
	return IRQ_HANDLED;
}

static int d21x_clock(struct d21x_sd *sd, u32 value)
{
	u32 reg;

	writel(value, sd->base + CLK_CTRL);
	writel(START | WAIT_DATA | UPDATE_CLK, sd->base + CMD);
	return readl_poll_timeout(sd->base + CMD, reg, !(reg & START), 10, 100000);
}

static void d21x_ios(struct mmc_host *mmc, struct mmc_ios *ios)
{
	struct d21x_sd *sd = mmc_priv(mmc);
	unsigned long rate = clk_get_rate(sd->clk);
	u32 div;

	mmc->actual_clock = 0;
	sd->clock_error = d21x_clock(sd, 0);
	if (sd->clock_error || !ios->clock)
		return;
	writel(ios->bus_width == MMC_BUS_WIDTH_4 ? BIT(28) : 0, sd->base + BUS_CTRL);
	/* External divide by two, drive at 270 degrees as on the demo board. */
	writel(BIT(30) | GENMASK(29, 28), sd->base + DELAY_CTRL);
	div = DIV_ROUND_UP(rate, 4 * ios->clock);
	if (!div || div > 255) {
		sd->clock_error = -ERANGE;
		return;
	}
	sd->clock_error = d21x_clock(sd, (div << 8) | BIT(0));
	if (!sd->clock_error)
		mmc->actual_clock = rate / (4 * div);
}

static int d21x_read(struct d21x_sd *sd, struct mmc_data *data)
{
	unsigned int len = data->blksz * data->blocks;
	u32 status;
	int ret, i;

	for (i = 0; i < DIV_ROUND_UP(len, 4); i++) {
		ret = readl_poll_timeout(sd->base + STATUS, status,
					 !(status & FIFO_EMPTY), 1, 100000);
		if (ret)
			return ret;
		sd->buf[i] = readl(sd->base + FIFO);
	}
	ret = readl_poll_timeout(sd->base + RAW, status,
				 status & (DATA_DONE | DATA_ERRORS), 1, 100000);
	if (ret || (status & BIT(9)))
		return -ETIMEDOUT;
	if (status & DATA_ERRORS)
		return -EILSEQ;
	if (data->blocks > 1) {
		ret = readl_poll_timeout(sd->base + RAW, status,
					 status & (BIT(14) | CMD_ERRORS), 1, 100000);
		if (ret || (status & CMD_ERRORS))
			return -EIO;
	}
	if (sg_copy_from_buffer(data->sg, data->sg_len, sd->buf, len) != len)
		return -EIO;
	data->bytes_xfered = len;
	return 0;
}

static void d21x_request(struct mmc_host *mmc, struct mmc_request *mrq)
{
	struct d21x_sd *sd = mmc_priv(mmc);
	struct mmc_command *cmd = mrq->cmd;
	struct mmc_data *data = mrq->data;
	u32 value = START | HOLD | WAIT_DATA | cmd->opcode;
	int i;

	cmd->error = sd->clock_error;
	if (cmd->error)
		goto done;
	if (cmd->opcode == MMC_ERASE || (data && (data->flags & MMC_DATA_WRITE))) {
		cmd->error = -EROFS;
		goto done;
	}
	if (data) {
		if (!data->blksz || data->blocks > sizeof(sd->buf) / data->blksz) {
			cmd->error = -EINVAL;
			goto done;
		}
		if (data->blocks > 1)
			value |= BIT(12); /* Auto CMD12 */
		writel(data->blocks, sd->base + BLOCKS);
		writel(data->blksz, sd->base + BLKSIZE);
		value |= BIT(9);
	}
	if (cmd->opcode == MMC_GO_IDLE_STATE)
		value |= INIT_CLOCKS;
	if (cmd->flags & MMC_RSP_PRESENT)
		value |= BIT(6);
	if (cmd->flags & MMC_RSP_136)
		value |= BIT(7);
	if (cmd->flags & MMC_RSP_CRC)
		value |= BIT(8);

	reinit_completion(&sd->done);
	writel(~0U, sd->base + RAW);
	writel(CMD_DONE | CMD_ERRORS, sd->base + IRQ_MASK);
	writel(cmd->arg, sd->base + ARG);
	writel(value, sd->base + CMD);
	if (!wait_for_completion_timeout(&sd->done, msecs_to_jiffies(250)) ||
	    (sd->result & BIT(8))) {
		writel(0, sd->base + IRQ_MASK);
		synchronize_irq(sd->irq);
		cmd->error = -ETIMEDOUT;
	} else if (sd->result & CMD_ERRORS) {
		cmd->error = -EILSEQ;
	} else {
		if (cmd->flags & MMC_RSP_136) {
			for (i = 0; i < 4; i++)
				cmd->resp[i] = readl(sd->base + RESP + 4 * (3 - i));
		} else {
			cmd->resp[0] = readl(sd->base + RESP);
		}
		if (data)
			data->error = d21x_read(sd, data);
	}
	if (cmd->error || (data && data->error))
		writel(IRQ_ENABLE | BIT(1), sd->base + CONTROL);
done:
	mmc_request_done(mmc, mrq);
}

static int d21x_ro(struct mmc_host *mmc)
{
	return 1;
}

static const struct mmc_host_ops d21x_ops = {
	.request = d21x_request,
	.set_ios = d21x_ios,
	.get_ro = d21x_ro,
};

static int d21x_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct mmc_host *mmc;
	struct d21x_sd *sd;
	int irq, ret;
	u32 val;

	mmc = devm_mmc_alloc_host(dev, sizeof(*sd));
	if (!mmc)
		return -ENOMEM;
	sd = mmc_priv(mmc);
	init_completion(&sd->done);
	sd->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(sd->base))
		return PTR_ERR(sd->base);
	sd->clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(sd->clk))
		return PTR_ERR(sd->clk);
	ret = clk_set_rate(sd->clk, 50000000);
	if (ret)
		return ret;
	rst = devm_reset_control_get_exclusive_deasserted(dev, NULL);
	if (IS_ERR(rst))
		return PTR_ERR(rst);
	writel(7, sd->base + CONTROL);
	ret = readl_poll_timeout(sd->base + CONTROL, val, !(val & 7), 10, 100000);
	if (ret)
		return ret;
	writel(0, sd->base + IRQ_MASK);
	writel(~0U, sd->base + RAW);
	writel(~0U, sd->base + TIMEOUT_REG);
	writel(IRQ_ENABLE, sd->base + CONTROL);
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	sd->irq = irq;
	ret = devm_request_irq(dev, irq, d21x_irq, 0, dev_name(dev), sd);
	if (ret)
		return ret;
	mmc->ops = &d21x_ops;
	mmc->ocr_avail = MMC_VDD_32_33 | MMC_VDD_33_34;
	mmc->f_min = DIV_ROUND_UP(clk_get_rate(sd->clk), 1020);
	mmc->f_max = 12500000;
	mmc->max_blk_count = PAGE_SIZE / 512;
	mmc->max_blk_size = 512;
	mmc->max_req_size = PAGE_SIZE;
	mmc->max_seg_size = PAGE_SIZE;
	mmc->max_segs = 1;
	mmc->caps2 |= MMC_CAP2_NO_SDIO | MMC_CAP2_NO_MMC;
	ret = mmc_of_parse(mmc);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, mmc);
	return mmc_add_host(mmc);
}

static void d21x_remove(struct platform_device *pdev)
{
	mmc_remove_host(platform_get_drvdata(pdev));
}

static const struct of_device_id d21x_match[] = {
	{ .compatible = "artinchip,d213-sdmc" },
	{ }
};

static struct platform_driver d21x_driver = {
	.probe = d21x_probe,
	.remove = d21x_remove,
	.driver = {
		.name = "artinchip-d21x-sdmc",
		.of_match_table = d21x_match,
	},
};
builtin_platform_driver(d21x_driver);
