// SPDX-License-Identifier: GPL-2.0-only
/* ArtInChip D21x SD host */
#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/mmc/host.h>
#include <linux/mmc/mmc.h>
#include <linux/mmc/slot-gpio.h>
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
#define STOP_ABORT	BIT(14)
#define WAIT_DATA	BIT(13)
#define DATA_WRITE	BIT(10)
#define DATA_EXPECTED	BIT(9)
#define CHECK_CRC	BIT(8)
#define LONG_RESP	BIT(7)
#define RESP_EXPECTED	BIT(6)
#define RESP		0x10
#define TIMEOUT_REG	0x20
#define STATUS		0x2c
#define DATA_BUSY	BIT(9)
#define FIFO_FULL	BIT(3)
#define FIFO_EMPTY	BIT(2)
#define CONTROL		0x30
#define HOST_RESET	BIT(0)
#define FIFO_RESET	BIT(1)
#define DMA_RESET	BIT(2)
#define IRQ_ENABLE	BIT(4)
#define CLK_CTRL	0x34
#define BUS_CTRL	0x38
#define IRQ_MASK	0x3c
#define MASKED		0x40
#define RAW		0x44
#define CMD_DONE	BIT(2)
#define DATA_DONE	BIT(3)
#define RESP_CRC_ERR	BIT(6)
#define RESP_TIMEOUT	BIT(8)
#define DATA_TIMEOUT	GENMASK(10, 9)
#define FIFO_ERROR	BIT(11)
#define HOST_LOCK	BIT(12)
#define CMD_ERRORS	(BIT(1) | RESP_CRC_ERR | RESP_TIMEOUT | HOST_LOCK)
#define DATA_ERRORS	(BIT(7) | DATA_TIMEOUT | FIFO_ERROR | HOST_LOCK | BIT(13) | BIT(15))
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

static int d21x_reset(struct d21x_sd *sd, u32 mask)
{
	u32 val;
	int ret;

	writel(0, sd->base + IRQ_MASK);
	writel(mask, sd->base + CONTROL);
	ret = readl_poll_timeout(sd->base + CONTROL, val, !(val & mask), 10, 100000);
	if (ret)
		return ret;

	/* A host reset can itself set pending interrupt bits. */
	writel(~0U, sd->base + RAW);
	writel(~0U, sd->base + TIMEOUT_REG);
	writel(IRQ_ENABLE, sd->base + CONTROL);
	return 0;
}

static int d21x_pio(struct d21x_sd *sd, struct mmc_data *data)
{
	bool write = data->flags & MMC_DATA_WRITE;
	u32 unavailable = write ? FIFO_FULL : FIFO_EMPTY;
	unsigned int len = data->blksz * data->blocks;
	unsigned int words = DIV_ROUND_UP(len, sizeof(u32));
	unsigned long deadline = jiffies + msecs_to_jiffies(1000);
	unsigned int i = 0;
	u32 status;

	/*
	 * DATA_DONE can precede the last FIFO read, but never the last
	 * write. Check errors even if the card is pulled mid-transfer.
	 */
	for (;;) {
		status = readl(sd->base + RAW);
		if (status & DATA_TIMEOUT)
			return -ETIMEDOUT;
		if (status & (FIFO_ERROR | HOST_LOCK))
			return -EIO;
		if (status & DATA_ERRORS)
			return -EILSEQ;
		if (status & DATA_DONE) {
			if (i == words)
				break;
			if (write)
				return -EIO;
		}
		if (time_after_eq(jiffies, deadline))
			return -ETIMEDOUT;
		if (i == words || (readl(sd->base + STATUS) & unavailable)) {
			cpu_relax();
			continue;
		}
		if (write)
			writel(sd->buf[i++], sd->base + FIFO);
		else
			sd->buf[i++] = readl(sd->base + FIFO);
	}
	if (!write && sg_copy_from_buffer(data->sg, data->sg_len, sd->buf, len) != len)
		return -EIO;
	data->bytes_xfered = len;
	return 0;
}

static int d21x_command(struct d21x_sd *sd, struct mmc_command *cmd)
{
	u32 value = START | HOLD | cmd->opcode;
	u32 status;
	int i;

	if (cmd->opcode == MMC_STOP_TRANSMISSION || cmd->opcode == MMC_GO_IDLE_STATE)
		value |= STOP_ABORT;
	else if (cmd->data) {
		value |= WAIT_DATA | DATA_EXPECTED;
		if (cmd->data->flags & MMC_DATA_WRITE)
			value |= DATA_WRITE;
	}
	if (cmd->opcode == MMC_GO_IDLE_STATE)
		value |= INIT_CLOCKS;
	if (cmd->flags & MMC_RSP_PRESENT)
		value |= RESP_EXPECTED;
	if (cmd->flags & MMC_RSP_136)
		value |= LONG_RESP;
	if (cmd->flags & MMC_RSP_CRC)
		value |= CHECK_CRC;

	reinit_completion(&sd->done);
	writel(~0U, sd->base + RAW);
	writel(cmd->arg, sd->base + ARG);
	writel(value, sd->base + CMD);
	/* RAW latches even with the mask clear. Arm only after issuing CMD. */
	writel(CMD_DONE | CMD_ERRORS, sd->base + IRQ_MASK);
	if (!wait_for_completion_timeout(&sd->done, msecs_to_jiffies(250))) {
		/* Drain a racing handler before resetting or reusing done. */
		writel(0, sd->base + IRQ_MASK);
		readl(sd->base + IRQ_MASK);
		synchronize_irq(sd->irq);
		return -ETIMEDOUT;
	}
	if (sd->result & RESP_TIMEOUT)
		return -ETIMEDOUT;
	if (sd->result & RESP_CRC_ERR)
		return -EILSEQ;
	if (sd->result & CMD_ERRORS)
		return -EIO;

	if (cmd->flags & MMC_RSP_136) {
		for (i = 0; i < 4; i++)
			cmd->resp[i] = readl(sd->base + RESP + 4 * (3 - i));
	} else if (cmd->flags & MMC_RSP_PRESENT) {
		cmd->resp[0] = readl(sd->base + RESP);
	}
	if (cmd->flags & MMC_RSP_BUSY)
		return readl_poll_timeout(sd->base + STATUS, status,
					  !(status & DATA_BUSY), 10, 1000000);
	return 0;
}

static int d21x_ro(struct mmc_host *mmc)
{
	if (!IS_ENABLED(CONFIG_MMC_ARTINCHIP_D21X_WRITE))
		return 1;
	return mmc_host_can_gpio_ro(mmc) ? mmc_gpio_get_ro(mmc) : 0;
}

static void d21x_request(struct mmc_host *mmc, struct mmc_request *mrq)
{
	struct d21x_sd *sd = mmc_priv(mmc);
	struct mmc_command *cmd = mrq->cmd;
	struct mmc_data *data = mrq->data;
	struct mmc_command *stop = mrq->stop;

	if (data)
		data->bytes_xfered = 0;
	cmd->error = sd->clock_error;
	if (cmd->error)
		goto done;
	if (cmd->opcode == MMC_ERASE) {
		cmd->error = -EROFS;
		goto done;
	}
	if (mrq->sbc || (stop && stop->opcode != MMC_STOP_TRANSMISSION)) {
		cmd->error = -EOPNOTSUPP;
		goto done;
	}
	if (data) {
		if (!data->blksz || !data->blocks ||
		    data->blocks > sizeof(sd->buf) / data->blksz ||
		    (data->blocks > 1 && !stop)) {
			cmd->error = -EINVAL;
			goto done;
		}
		if (data->flags & MMC_DATA_WRITE) {
			unsigned int len = data->blocks * data->blksz;

			if (d21x_ro(mmc)) {
				cmd->error = -EROFS;
				goto done;
			}
			if (data->blksz != 512 ||
			    (cmd->opcode != MMC_WRITE_BLOCK &&
			     cmd->opcode != MMC_WRITE_MULTIPLE_BLOCK)) {
				cmd->error = -EOPNOTSUPP;
				goto done;
			}
			if ((cmd->opcode == MMC_WRITE_BLOCK && data->blocks != 1) ||
			    (cmd->opcode == MMC_WRITE_MULTIPLE_BLOCK && !stop)) {
				cmd->error = -EINVAL;
				goto done;
			}
			/* Stage the entire payload before putting the card in receive mode. */
			if (sg_copy_to_buffer(data->sg, data->sg_len, sd->buf, len) != len) {
				cmd->error = -EINVAL;
				goto done;
			}
		}
		writel(data->blocks, sd->base + BLOCKS);
		writel(data->blksz, sd->base + BLKSIZE);
	}
	cmd->error = d21x_command(sd, cmd);
	if (!cmd->error && data) {
		data->error = d21x_pio(sd, data);
		/* Also issue CMD12 on failure to abort an incomplete transfer. */
		if (stop)
			stop->error = d21x_command(sd, stop);
	}
	if (cmd->error || (data && data->error) || (stop && stop->error)) {
		sd->clock_error = d21x_reset(sd, HOST_RESET | FIFO_RESET);
		if (!sd->clock_error)
			d21x_ios(mmc, &mmc->ios);
	}
done:
	mmc_request_done(mmc, mrq);
}

static const struct mmc_host_ops d21x_ops = {
	.request = d21x_request,
	.set_ios = d21x_ios,
	.get_ro = d21x_ro,
	.get_cd = mmc_gpio_get_cd,
};

static int d21x_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct mmc_host *mmc;
	struct d21x_sd *sd;
	int irq, ret;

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
	ret = d21x_reset(sd, HOST_RESET | FIFO_RESET | DMA_RESET);
	if (ret)
		return ret;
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
	/* Keep the block layer read-only even on slots without a WP pin. */
	if (!IS_ENABLED(CONFIG_MMC_ARTINCHIP_D21X_WRITE))
		mmc->caps2 &= ~MMC_CAP2_NO_WRITE_PROTECT;
	platform_set_drvdata(pdev, mmc);
	return mmc_add_host(mmc);
}

static void d21x_remove(struct platform_device *pdev)
{
	struct mmc_host *mmc = platform_get_drvdata(pdev);
	struct d21x_sd *sd = mmc_priv(mmc);

	mmc_remove_host(mmc);
	writel(0, sd->base + IRQ_MASK);
	writel(0, sd->base + CONTROL);
	readl(sd->base + CONTROL);
	synchronize_irq(sd->irq);
	writel(~0U, sd->base + RAW);
}

static const struct of_device_id d21x_match[] = {
	{ .compatible = "artinchip,d213-sdmc" },
	{ .compatible = "artinchip,d33x-sdmc" },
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
