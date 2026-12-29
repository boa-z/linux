// SPDX-License-Identifier: GPL-2.0-only
/* ArtInChip D213 video engine, baseline JPEG decoder */
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-jpeg.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#define VE_CLK		0x000
#define VE_RESET	0x004
#define VE_INIT		0x008
#define VE_IRQ		0x00c
#define VE_JPEG_EN	0x014
#define VE_PIC_EN	0x020
#define VE_PIC_FORMAT	0x1400
#define VE_PIC_SIZE	0x1404
#define VE_PIC_Y	0x1408
#define VE_PIC_UV	0x140c
#define JPG_START	0x2000
#define JPG_STATUS	0x2004
#define JPG_CTRL	0x2010
#define JPG_SIZE	0x2014
#define JPG_MCU		0x2018
#define JPG_HANDLE	0x202c
#define JPG_UV		0x2030
#define JPG_HUFF_INFO	0x2080
#define JPG_HUFF_ADDR	0x2084
#define JPG_HUFF_DATA	0x2088
#define JPG_QT_INFO	0x2090
#define JPG_QT_ADDR	0x2094
#define JPG_QT_DATA	0x2098
#define JPG_RESTART	0x20b0
#define JPG_IRQ_MASK	0x20c0
#define JPG_SUB_CTRL	0x2100
#define JPG_MEM_END	0x2144
#define JPG_OFFSET	0x2160
#define JPG_REQ		0x2200
#define JPG_STREAM	0x2214
#define JPG_COUNT	0x221c
#define JPG_BUSY	0x2224
#define JPG_BITREQ	0x2228
#define JPG_BASE	0x2230
#define JPG_BLOCKS	0x2234
#define JPG_DONE	BIT(0)
#define JPG_ALL		GENMASK(3, 0)
#define JPG_LIMIT	SZ_1M
#define JPG_BLOCK	256

struct d213_ve {
	struct device *dev;
	void __iomem *base;
	struct clk *clk;
	struct reset_control *rst;
	struct v4l2_device v4l2;
	struct video_device video;
	struct v4l2_m2m_dev *m2m;
	struct mutex lock;
	struct mutex hw_lock;
	struct completion done;
	int irq;
	atomic_t irq_armed;
	u32 irq_status;
	bool removed;
	/* JPEG jobs across all file handles, protected by hw_lock. */
	u64 jobs;
	u64 early_irqs;
	u64 poll_total_us;
	u64 poll_max_us;
	u64 poll_timeouts;
};

struct d213_ctx {
	struct v4l2_fh fh;
	struct d213_ve *ve;
	struct work_struct work;
	u32 width;
	u32 height;
	u32 input_size;
	u32 capture_fmt;
	u32 sequence;
};

struct d213_header {
	struct v4l2_jpeg_header jpeg;
	struct v4l2_jpeg_scan_header scan;
	struct v4l2_jpeg_reference qt[4];
	struct v4l2_jpeg_reference ht[4];
};

static int d213_parse(struct d213_ctx *ctx, struct d213_header *hdr, u8 *data, size_t len)
{
	struct v4l2_jpeg_header *jpg = &hdr->jpeg;
	struct v4l2_jpeg_frame_header *frame = &jpg->frame;
	bool grey = ctx->capture_fmt == V4L2_PIX_FMT_GREY;
	unsigned int components = grey ? 1 : 3;
	unsigned int i;

	jpg->scan = &hdr->scan;
	jpg->quantization_tables = hdr->qt;
	jpg->huffman_tables = hdr->ht;
	if (v4l2_jpeg_parse_header(data, len, jpg))
		return -EINVAL;

	/* One baseline scan with Y alone or Y, Cb, Cr in frame order. */
	if (!jpg->sof.start || jpg->sof.start[-1] != 0xc0 || frame->precision != 8 ||
	    (jpg->app14_tf != V4L2_JPEG_APP14_TF_UNKNOWN &&
	     jpg->app14_tf != V4L2_JPEG_APP14_TF_YCBCR) ||
	    frame->width != ctx->width || frame->height != ctx->height ||
	    frame->num_components != components || hdr->scan.num_components != components ||
	    jpg->ecs_offset + 3 > len || memcmp(data + jpg->ecs_offset - 3, "\0\x3f\0", 3) ||
	    data[len - 2] != 0xff || data[len - 1] != 0xd9)
		return -EINVAL;

	/* Within this scan only byte stuffing and restart markers are valid. */
	for (i = jpg->ecs_offset; i < len - 2; i++) {
		if (data[i] != 0xff)
			continue;
		while (++i < len - 2 && data[i] == 0xff)
			;
		if (i >= len - 2 || (data[i] && (!jpg->restart_interval ||
						 (data[i] & 0xf8) != 0xd0)))
			return -EINVAL;
	}

	for (i = 0; i < components; i++) {
		struct v4l2_jpeg_frame_component_spec *comp = &frame->component[i];
		struct v4l2_jpeg_scan_component_spec *scan = &hdr->scan.component[i];
		unsigned int q = comp->quantization_table_selector;
		unsigned int factor = grey || i ? 1 : 2;

		if (comp->component_identifier != i + 1 || scan->component_selector != i + 1 ||
		    comp->horizontal_sampling_factor != factor ||
		    comp->vertical_sampling_factor != factor ||
		    scan->dc_entropy_coding_table_selector != !!i ||
		    scan->ac_entropy_coding_table_selector != !!i ||
		    q >= ARRAY_SIZE(hdr->qt) || hdr->qt[q].length != 64 ||
		    memchr(hdr->qt[q].start, 0, 64))
			return -EINVAL;
	}

	for (i = 0; i < 4; i += grey ? 2 : 1) {
		struct v4l2_jpeg_reference *ht = &hdr->ht[i];
		unsigned int j, code = 0;

		if (ht->length <= 16 || ht->length > 16 + (i < 2 ? 12 : 162))
			return -EINVAL;
		for (j = 0; j < 16; j++) {
			code = (code << 1) + ht->start[j];
			if (code >= BIT(j + 1))
				return -EINVAL;
		}
		for (j = 16; j < ht->length; j++) {
			u8 symbol = ht->start[j];

			if (i < 2 ? symbol > 11 : (symbol & 0xf) > 10)
				return -EINVAL;
		}
	}
	return 0;
}

static void d213_load_tables(void __iomem *base, struct d213_header *hdr)
{
	static const u16 symbols[] = { 0, 12, 24, 186 };
	unsigned int step = hdr->jpeg.frame.num_components == 1 ? 2 : 1;
	unsigned int comp, bank, t, i;

	writel(3, base + JPG_QT_INFO);
	for (comp = 0; comp < hdr->jpeg.frame.num_components; comp++) {
		u8 q = hdr->jpeg.frame.component[comp].quantization_table_selector;

		writel(comp * 64, base + JPG_QT_ADDR);
		for (i = 0; i < 64; i++)
			writel(hdr->qt[q].start[i], base + JPG_QT_DATA);
	}
	writel(0, base + JPG_QT_INFO);

	/* DC0, DC1, AC0, AC1. Each bank auto-increments after a write. */
	for (bank = 0; bank < 4; bank++) {
		writel((bank << 10) | 3, base + JPG_HUFF_INFO);
		for (t = 0; t < 4; t += step) {
			struct v4l2_jpeg_reference *ht = &hdr->ht[t];
			unsigned int code = 0, offset = 0;

			if (bank == 3) {
				writel((bank << 10) | symbols[t], base + JPG_HUFF_ADDR);
				for (i = 16; i < ht->length; i++)
					writel(ht->start[i], base + JPG_HUFF_DATA);
				continue;
			}
			writel((bank << 10) | (t * 16), base + JPG_HUFF_ADDR);
			for (i = 0; i < 16; i++) {
				unsigned int n = ht->start[i];
				u16 value = bank ? code + n - 1 : code;

				if (offset == ht->length - 16)
					value = 0xffff;

				writel(bank == 2 ? offset : value, base + JPG_HUFF_DATA);
				offset += n;
				code = (code + n) << 1;
			}
		}
	}
	writel(0, base + JPG_HUFF_INFO);
}

/* The interrupt and the timeout can race. Mask the dedicated line once
 * per job and keep it masked until the next JPEG has been started.
 */
static void d213_mask_irq(struct d213_ve *ve)
{
	if (atomic_xchg(&ve->irq_armed, 0))
		disable_irq_nosync(ve->irq);
}

static irqreturn_t d213_irq(int irq, void *data)
{
	struct d213_ve *ve = data;
	u32 status;

	/*
	 * Save the cause for the worker and acknowledge it before the PLIC
	 * completes this level interrupt. Only clear observed W1C bits so
	 * an early interrupt cannot erase a later completion.
	 */
	status = readl(ve->base + JPG_STATUS) & JPG_ALL;
	ve->irq_status = status;
	if (status) {
		writel(status, ve->base + JPG_STATUS);
		readl(ve->base + JPG_STATUS);
	}
	writel(0, ve->base + VE_IRQ);
	readl(ve->base + VE_IRQ);
	d213_mask_irq(ve);
	complete(&ve->done);
	return IRQ_HANDLED;
}

static int d213_decode(struct d213_ctx *ctx, struct d213_header *hdr,
		       dma_addr_t input, size_t len, dma_addr_t output)
{
	struct d213_ve *ve = ctx->ve;
	void __iomem *base = ve->base;
	bool grey = ctx->capture_fmt == V4L2_PIX_FMT_GREY;
	u32 dimensions = ctx->width << 16 | ctx->height;
	u32 start = round_down(input + hdr->jpeg.ecs_offset, 8);
	u32 offset = (hdr->jpeg.ecs_offset & 7) * 8;
	u32 val;
	int ret;

	ret = clk_prepare_enable(ve->clk);
	if (ret)
		return ret;
	ret = reset_control_deassert(ve->rst);
	if (ret)
		goto disable_clk;

	writel(1, base + VE_CLK);
	/* JPEG and picture reset are active low pairs at [3:2] and [9:8]. */
	writel(0x33, base + VE_RESET);
	ret = readl_poll_timeout(base + VE_RESET, val, !(val >> 16), 10, 10000);
	if (ret)
		goto reset;
	writel(1, base + VE_INIT);
	writel(1, base + VE_JPEG_EN);
	writel(1, base + VE_PIC_EN);
	/* Explicit Huffman tables, chroma selectors 1 and luma selector 0. */
	writel(grey ? BIT(6) : BIT(6) | (3 << 8) | (3 << 12), base + JPG_CTRL);
	writel(dimensions, base + JPG_SIZE);
	/* One 1x1 Y block or four Y blocks plus Cb and Cr per MCU. */
	writel(grey ? 0x11500 : 0x63a55, base + JPG_MCU);
	writel(grey ? 4 : 2, base + JPG_HANDLE);
	writel(!grey, base + JPG_UV);
	writel(hdr->jpeg.restart_interval, base + JPG_RESTART);
	writel(0, base + JPG_IRQ_MASK);
	writel((grey ? 4 << 17 : BIT(16)) | ctx->width, base + VE_PIC_FORMAT);
	writel(dimensions, base + VE_PIC_SIZE);
	writel(output, base + VE_PIC_Y);
	writel(grey ? 0 : output + ctx->width * ctx->height, base + VE_PIC_UV);
	d213_load_tables(base, hdr);

	writel(start, base + JPG_BASE);
	writel(start, base + JPG_STREAM);
	writel(64, base + JPG_COUNT);
	writel(1, base + JPG_BITREQ);
	writel(DIV_ROUND_UP(input + len - start, JPG_BLOCK) + 1, base + JPG_BLOCKS);
	writel(0x7f, base + JPG_MEM_END);
	writel(JPG_ALL, base + JPG_STATUS);
	writel(1, base + JPG_REQ);
	ret = readl_poll_timeout(base + JPG_BUSY, val, !val, 10, 10000);
	if (ret)
		goto reset;
	writel(4, base + JPG_SUB_CTRL);
	writel(offset, base + JPG_OFFSET);
	writel(2, base + JPG_SUB_CTRL);

	ve->irq_status = 0;
	reinit_completion(&ve->done);
	writel(1, base + VE_IRQ);
	writel(1, base + JPG_START);
	ve->jobs++;
	atomic_set(&ve->irq_armed, 1);
	enable_irq(ve->irq);
	if (!wait_for_completion_timeout(&ve->done, msecs_to_jiffies(1000)))
		ret = -ETIMEDOUT;
	d213_mask_irq(ve);
	synchronize_irq(ve->irq);

	/*
	 * An IRQ can arrive before a JPEG cause is visible to the worker.
	 * Never complete a frame on the IRQ alone. Poll before logging so a
	 * slow serial console cannot hide the delay or skew the measurement.
	 */
	val = ve->irq_status | readl(base + JPG_STATUS);
	if (!ret && !(val & JPG_ALL)) {
		ktime_t begin = ktime_get();
		u32 initial = val;
		u64 elapsed;

		ret = readl_poll_timeout(base + JPG_STATUS, val, val & JPG_ALL,
					 50, 1000000);
		elapsed = ktime_us_delta(ktime_get(), begin);
		ve->early_irqs++;
		ve->poll_total_us += elapsed;
		ve->poll_max_us = max(ve->poll_max_us, elapsed);
		if (ret)
			ve->poll_timeouts++;
		dev_warn_ratelimited(ve->dev,
				     "JPEG IRQ before status: %#x final=%#x poll_us=%llu early=%llu/%llu\n",
				     initial, val, elapsed, ve->early_irqs, ve->jobs);
	}
	if (!ret && (val & JPG_ALL) != JPG_DONE)
		ret = -EIO;
	if (ret)
		dev_err_ratelimited(ve->dev, "JPEG failed: %d status=%#x busy=%#x irq=%#x\n",
				    ret, val, readl(base + JPG_BUSY), readl(base + VE_IRQ));
	/* Drain JPEG causes and close the gate even on timeout. */
	writel(JPG_ALL, base + JPG_STATUS);
	writel(0, base + VE_IRQ);
	readl(base + VE_IRQ);
reset:
	reset_control_assert(ve->rst);
disable_clk:
	clk_disable_unprepare(ve->clk);
	return ret;
}

static unsigned int d213_capture_size(struct d213_ctx *ctx, u32 fmt)
{
	unsigned int pixels = ctx->width * ctx->height;

	return fmt == V4L2_PIX_FMT_GREY ? pixels : pixels * 3 / 2;
}

static void d213_work(struct work_struct *work)
{
	struct d213_ctx *ctx = container_of(work, struct d213_ctx, work);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m);
	size_t len = vb2_get_plane_payload(&src->vb2_buf, 0);
	struct d213_ve *ve = ctx->ve;
	struct d213_header hdr = {};
	dma_addr_t addr;
	u8 *copy;
	int ret = -ENODEV;

	/* The reader rounds up relative to the scan start and prefetches
	 * one more block. The scan start need only be 8-byte aligned.
	 */
	size_t size = len + 2 * JPG_BLOCK;

	mutex_lock(&ve->hw_lock);
	if (ve->removed)
		goto out;
	copy = dma_alloc_coherent(ve->dev, size, &addr, GFP_KERNEL);
	if (!copy) {
		ret = -ENOMEM;
		goto out;
	}
	memcpy(copy, vb2_plane_vaddr(&src->vb2_buf, 0), len);
	memset(copy + len, 0, size - len);
	ret = d213_parse(ctx, &hdr, copy, len);
	if (!ret)
		ret = d213_decode(ctx, &hdr, addr, len,
				   vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0));
	dma_free_coherent(ve->dev, size, copy, addr);
out:
	mutex_unlock(&ve->hw_lock);
	v4l2_m2m_buf_copy_metadata(src, dst);
	src->sequence = ctx->sequence;
	dst->sequence = ctx->sequence++;
	vb2_set_plane_payload(&dst->vb2_buf, 0, ret ? 0 : d213_capture_size(ctx, ctx->capture_fmt));
	v4l2_m2m_buf_done_and_job_finish(ve->m2m, m2m,
					ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
}

static void d213_run(void *priv)
{
	struct d213_ctx *ctx = priv;

	schedule_work(&ctx->work);
}

static const struct v4l2_m2m_ops d213_m2m_ops = {
	.device_run = d213_run,
};

static unsigned int d213_size(struct d213_ctx *ctx, unsigned int type)
{
	return V4L2_TYPE_IS_OUTPUT(type) ? ctx->input_size :
		d213_capture_size(ctx, ctx->capture_fmt);
}

static int d213_setup(struct vb2_queue *q, unsigned int *count, unsigned int *planes,
		      unsigned int sizes[], struct device *alloc_devs[])
{
	unsigned int size = d213_size(vb2_get_drv_priv(q), q->type);

	if (*planes)
		return *planes == 1 && sizes[0] >= size ? 0 : -EINVAL;
	*planes = 1;
	sizes[0] = size;
	return 0;
}

static int d213_prepare(struct vb2_buffer *vb)
{
	unsigned int size = d213_size(vb2_get_drv_priv(vb->vb2_queue), vb->type);

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(vb->type) &&
	    (!vb2_get_plane_payload(vb, 0) || vb2_get_plane_payload(vb, 0) > size))
		return -EINVAL;
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;
	return 0;
}

static void d213_queue(struct vb2_buffer *vb)
{
	struct d213_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static void d213_stop(struct vb2_queue *q)
{
	struct d213_ctx *ctx = vb2_get_drv_priv(q);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct v4l2_m2m_queue_ctx *queue;
	struct vb2_v4l2_buffer *vb;

	queue = V4L2_TYPE_IS_OUTPUT(q->type) ? &m2m->out_q_ctx : &m2m->cap_q_ctx;
	while ((vb = v4l2_m2m_buf_remove(queue)))
		v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
	ctx->sequence = 0;
}

static const struct vb2_ops d213_qops = {
	.queue_setup = d213_setup,
	.buf_prepare = d213_prepare,
	.buf_queue = d213_queue,
	.stop_streaming = d213_stop,
};

static int d213_queues(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct d213_ctx *ctx = priv;
	struct vb2_queue *queues[] = { src, dst };
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(queues); i++) {
		struct vb2_queue *q = queues[i];

		q->type = i ? V4L2_BUF_TYPE_VIDEO_CAPTURE : V4L2_BUF_TYPE_VIDEO_OUTPUT;
		q->io_modes = VB2_MMAP;
		q->drv_priv = ctx;
		q->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
		q->ops = &d213_qops;
		q->mem_ops = &vb2_dma_contig_memops;
		q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		q->lock = &ctx->ve->lock;
		q->dev = ctx->ve->dev;
		ret = vb2_queue_init(q);
		if (ret)
			return ret;
	}
	return 0;
}

static int d213_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "d213-ve");
	strscpy(cap->card, "D213 JPEG decoder");
	return 0;
}

static int d213_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		if (f->index)
			return -EINVAL;
		f->pixelformat = V4L2_PIX_FMT_JPEG;
	} else {
		if (f->index > 1)
			return -EINVAL;
		f->pixelformat = f->index ? V4L2_PIX_FMT_GREY : V4L2_PIX_FMT_NV12;
	}
	return 0;
}

static int d213_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct d213_ctx *ctx = container_of(file_to_v4l2_fh(file), struct d213_ctx, fh);
	struct v4l2_pix_format *pix = &f->fmt.pix;
	bool src = V4L2_TYPE_IS_OUTPUT(f->type);
	u32 fmt = pix->pixelformat == V4L2_PIX_FMT_GREY ? V4L2_PIX_FMT_GREY : V4L2_PIX_FMT_NV12;

	*pix = (struct v4l2_pix_format) {
		.width = src ? ALIGN(clamp(pix->width, 16U, 1920U), 16) : ctx->width,
		.height = src ? ALIGN(clamp(pix->height, 16U, 1088U), 16) : ctx->height,
		.pixelformat = src ? V4L2_PIX_FMT_JPEG : fmt,
		.field = V4L2_FIELD_NONE,
		.bytesperline = src ? 0 : ctx->width,
		.sizeimage = src ? clamp(pix->sizeimage, SZ_4K, JPG_LIMIT) :
			     d213_capture_size(ctx, fmt),
		.colorspace = V4L2_COLORSPACE_JPEG,
	};
	return 0;
}

static int d213_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct d213_ctx *ctx = container_of(file_to_v4l2_fh(file), struct d213_ctx, fh);

	f->fmt.pix.width = ctx->width;
	f->fmt.pix.height = ctx->height;
	f->fmt.pix.sizeimage = ctx->input_size;
	f->fmt.pix.pixelformat = ctx->capture_fmt;
	return d213_try_fmt(file, priv, f);
}

static int d213_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct d213_ctx *ctx = container_of(file_to_v4l2_fh(file), struct d213_ctx, fh);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (vb2_is_busy(v4l2_m2m_get_vq(m2m, f->type)))
		return -EBUSY;
	d213_try_fmt(file, priv, f);
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		if (vb2_is_busy(v4l2_m2m_get_dst_vq(m2m)))
			return -EBUSY;
		ctx->width = f->fmt.pix.width;
		ctx->height = f->fmt.pix.height;
		ctx->input_size = f->fmt.pix.sizeimage;
	} else {
		ctx->capture_fmt = f->fmt.pix.pixelformat;
	}
	return 0;
}

static int d213_log_status(struct file *file, void *priv)
{
	struct d213_ve *ve = video_drvdata(file);

	guard(mutex)(&ve->hw_lock);
	v4l2_info(&ve->v4l2, "JPEG jobs=%llu early_irqs=%llu poll_timeouts=%llu\n",
		  ve->jobs, ve->early_irqs, ve->poll_timeouts);
	v4l2_info(&ve->v4l2, "JPEG poll_total_us=%llu poll_max_us=%llu\n",
		  ve->poll_total_us, ve->poll_max_us);
	return 0;
}

static const struct v4l2_ioctl_ops d213_ioctl_ops = {
	.vidioc_log_status = d213_log_status,
	.vidioc_querycap = d213_querycap,
	.vidioc_enum_fmt_vid_cap = d213_enum_fmt,
	.vidioc_enum_fmt_vid_out = d213_enum_fmt,
	.vidioc_g_fmt_vid_cap = d213_g_fmt,
	.vidioc_g_fmt_vid_out = d213_g_fmt,
	.vidioc_try_fmt_vid_cap = d213_try_fmt,
	.vidioc_try_fmt_vid_out = d213_try_fmt,
	.vidioc_s_fmt_vid_cap = d213_s_fmt,
	.vidioc_s_fmt_vid_out = d213_s_fmt,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
};

static int d213_open(struct file *file)
{
	struct d213_ve *ve = video_drvdata(file);
	struct d213_ctx *ctx;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->ve = ve;
	ctx->width = 640;
	ctx->height = 480;
	ctx->input_size = JPG_LIMIT;
	ctx->capture_fmt = V4L2_PIX_FMT_NV12;
	INIT_WORK(&ctx->work, d213_work);
	v4l2_fh_init(&ctx->fh, &ve->video);
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(ve->m2m, ctx, d213_queues);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		int ret = PTR_ERR(ctx->fh.m2m_ctx);

		v4l2_fh_exit(&ctx->fh);
		kfree(ctx);
		return ret;
	}
	v4l2_fh_add(&ctx->fh, file);
	return 0;
}

static int d213_release(struct file *file)
{
	struct d213_ctx *ctx = container_of(file_to_v4l2_fh(file), struct d213_ctx, fh);
	struct d213_ve *ve = ctx->ve;

	mutex_lock(&ve->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	cancel_work_sync(&ctx->work);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	mutex_unlock(&ve->lock);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations d213_fops = {
	.owner = THIS_MODULE,
	.open = d213_open,
	.release = d213_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static void d213_free(struct v4l2_device *v4l2)
{
	struct d213_ve *ve = container_of(v4l2, struct d213_ve, v4l2);

	v4l2_m2m_release(ve->m2m);
	v4l2_device_unregister(v4l2);
	put_device(ve->dev);
	kfree(ve);
}

static int d213_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct d213_ve *ve __free(kfree) = kzalloc_obj(*ve);
	int ret;

	if (!ve)
		return -ENOMEM;
	ve->dev = dev;
	mutex_init(&ve->lock);
	mutex_init(&ve->hw_lock);
	init_completion(&ve->done);
	ve->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(ve->base))
		return PTR_ERR(ve->base);
	ve->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(ve->clk))
		return dev_err_probe(dev, PTR_ERR(ve->clk), "cannot get clock\n");
	ret = clk_set_rate(ve->clk, 200000000);
	if (ret)
		return ret;
	ve->rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(ve->rst))
		return dev_err_probe(dev, PTR_ERR(ve->rst), "cannot get reset\n");
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	ve->irq = platform_get_irq(pdev, 0);
	if (ve->irq < 0)
		return ve->irq;
	ret = devm_request_irq(dev, ve->irq, d213_irq, IRQF_NO_AUTOEN, dev_name(dev), ve);
	if (ret)
		return ret;
	ve->m2m = v4l2_m2m_init(&d213_m2m_ops);
	if (IS_ERR(ve->m2m))
		return PTR_ERR(ve->m2m);
	ret = v4l2_device_register(dev, &ve->v4l2);
	if (ret)
		goto release_m2m;
	ve->v4l2.release = d213_free;
	strscpy(ve->video.name, "d213-ve");
	ve->video.v4l2_dev = &ve->v4l2;
	ve->video.lock = &ve->lock;
	ve->video.fops = &d213_fops;
	ve->video.ioctl_ops = &d213_ioctl_ops;
	ve->video.release = video_device_release_empty;
	ve->video.vfl_dir = VFL_DIR_M2M;
	ve->video.device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	video_set_drvdata(&ve->video, ve);
	ret = video_register_device(&ve->video, VFL_TYPE_VIDEO, -1);
	if (ret) {
		v4l2_device_unregister(&ve->v4l2);
		goto release_m2m;
	}
	get_device(dev);
	platform_set_drvdata(pdev, no_free_ptr(ve));
	return 0;

release_m2m:
	v4l2_m2m_release(ve->m2m);
	return ret;
}

static void d213_remove(struct platform_device *pdev)
{
	struct d213_ve *ve = platform_get_drvdata(pdev);

	mutex_lock(&ve->hw_lock);
	ve->removed = true;
	devm_free_irq(&pdev->dev, ve->irq, ve);
	mutex_unlock(&ve->hw_lock);
	video_unregister_device(&ve->video);
	v4l2_device_disconnect(&ve->v4l2);
	v4l2_device_put(&ve->v4l2);
}

static const struct of_device_id d213_match[] = {
	{ .compatible = "artinchip,d213-ve" },
	{ }
};
MODULE_DEVICE_TABLE(of, d213_match);

static struct platform_driver d213_driver = {
	.probe = d213_probe,
	.remove = d213_remove,
	.driver = {
		.name = "d213-ve",
		.of_match_table = d213_match,
	},
};
module_platform_driver(d213_driver);

MODULE_DESCRIPTION("ArtInChip D213 JPEG decoder");
MODULE_LICENSE("GPL");
