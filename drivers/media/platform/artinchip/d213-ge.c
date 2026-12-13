// SPDX-License-Identifier: GPL-2.0-only
/* ArtInChip D213 graphics engine, memory-to-memory rotation and scaling */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#define GE_CTRL		0x000
#define GE_STATUS	0x004
#define GE_START	0x008
#define GE_SRC_CTRL	0x010
#define GE_SRC_SIZE	0x014
#define GE_SRC_PITCH	0x018
#define GE_SRC_ADDR	0x020
#define GE_SRC_UV_ADDR	0x024
#define GE_OUT_CTRL	0x100
#define GE_OUT_SIZE	0x104
#define GE_OUT_PITCH	0x108
#define GE_OUT_ADDR	0x110
#define GE_SRC_CSC	0x140
#define GE_SCALE_CTRL	0x200
#define GE_SCALE_IN	0x210
#define GE_SCALE_OUT	0x214
#define GE_SCALE_H_PHASE 0x218
#define GE_SCALE_H_STEP	0x21c
#define GE_SCALE_V_PHASE 0x220
#define GE_SCALE_V_STEP	0x224
#define GE_SCALE_BANK	0x020
#define GE_SCALE_ENABLE	BIT(0)
#define GE_SCALE_UNIT	BIT(16)
#define GE_DONE		BIT(0)
#define GE_ERROR	BIT(1)
#define GE_GO		BIT(0)
#define GE_RESET_N	BIT(2)
#define GE_SRC_ENABLE	BIT(0)
#define GE_SRC_CSC_EN	BIT(1)
#define GE_FORMAT	GENMASK(14, 8)
#define GE_RGB565	0x0e
#define GE_NV12		0x21
#define GE_ROTATION	GENMASK(5, 4)

struct d213_ge {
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
	bool removed;
};

struct d213_ctx {
	struct v4l2_fh fh;
	struct d213_ge *ge;
	struct work_struct work;
	u32 src_fmt;
	u32 dst_fmt;
	u32 width;
	u32 height;
	struct v4l2_ctrl_handler controls;
	u32 rotation;
	u32 scaled_width;
	u32 scaled_height;
	u32 sequence;
};

static irqreturn_t d213_irq(int irq, void *data)
{
	struct d213_ge *ge = data;

	/* Drop the level before PLIC completion, even on a stale notification.
	 * Leave the status latched for the worker to check before reset.
	 */
	writel(0, ge->base + GE_CTRL);
	readl(ge->base + GE_CTRL);
	complete(&ge->done);
	return IRQ_HANDLED;
}

static unsigned int d213_pitch(u32 width, u32 fmt)
{
	if (fmt == V4L2_PIX_FMT_NV12)
		return width;
	return width * (fmt == V4L2_PIX_FMT_RGB565 ? 2 : 4);
}

static unsigned int d213_image_size(u32 width, u32 height, u32 fmt)
{
	u32 size = d213_pitch(width, fmt) * height;

	return fmt == V4L2_PIX_FMT_NV12 ? size + size / 2 : size;
}

static u32 d213_format(u32 fmt)
{
	if (fmt == V4L2_PIX_FMT_NV12)
		return FIELD_PREP(GE_FORMAT, GE_NV12) | GE_SRC_CSC_EN;
	return FIELD_PREP(GE_FORMAT, fmt == V4L2_PIX_FMT_RGB565 ? GE_RGB565 : 0);
}

static unsigned int d213_size(struct d213_ctx *ctx, unsigned int type)
{
	if (V4L2_TYPE_IS_CAPTURE(type))
		return d213_image_size(ctx->scaled_width, ctx->scaled_height, ctx->dst_fmt);
	return d213_image_size(ctx->width, ctx->height, ctx->src_fmt);
}

static void d213_capture_size(struct d213_ctx *ctx, u32 *w, u32 *h)
{
	*w = ctx->scaled_width;
	*h = ctx->scaled_height;
	if (ctx->rotation & 1)
		swap(*w, *h);
}

static void d213_jpeg_csc(void __iomem *base)
{
	/* Full-range BT.601. Gains use 10 fractional bits and offsets use
	 * four, so subtracting 128 from Cb and Cr costs twice each gain.
	 */
	static const s16 matrix[] = {
		1024,    0, 1436, -2872,
		1024, -352, -731,  2166,
		1024, 1815,    0, -3630,
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(matrix); i++) {
		u32 mask = i % 4 == 3 ? GENMASK(13, 0) : GENMASK(12, 0);

		writel(matrix[i] & mask, base + GE_SRC_CSC + i * 4);
	}
}

static u32 d213_phase(u32 step)
{
	return step >= GE_SCALE_UNIT ? (step - GE_SCALE_UNIT) / 2 : step / 2;
}

static void d213_scale(struct d213_ctx *ctx)
{
	void __iomem *base = ctx->ge->base;
	bool nv12 = ctx->src_fmt == V4L2_PIX_FMT_NV12;
	u32 w = ctx->scaled_width, h = ctx->scaled_height;
	u32 dx, dy, x, y, i;

	if (!nv12 && w == ctx->width && h == ctx->height) {
		writel(0, base + GE_SCALE_CTRL);
		return;
	}

	/* Scaling precedes rotation. NV12 always needs the second channel
	 * to interpolate the half-resolution chroma onto the RGB grid.
	 * Round luma parameters down to even 16.16 units before halving.
	 */
	dx = (ctx->width * GE_SCALE_UNIT / w) & ~1U;
	dy = (ctx->height * GE_SCALE_UNIT / h) & ~1U;
	x = d213_phase(dx) & ~1U;
	y = d213_phase(dy) & ~1U;
	for (i = 0; i < (nv12 ? 2 : 1); i++) {
		void __iomem *bank = base + i * GE_SCALE_BANK;

		writel((ctx->height >> i) << 16 | (ctx->width >> i), bank + GE_SCALE_IN);
		writel(h << 16 | w, bank + GE_SCALE_OUT);
		writel(x >> i, bank + GE_SCALE_H_PHASE);
		writel(dx >> i, bank + GE_SCALE_H_STEP);
		writel(y >> i, bank + GE_SCALE_V_PHASE);
		writel(dy >> i, bank + GE_SCALE_V_STEP);
	}
	writel(GE_SCALE_ENABLE, base + GE_SCALE_CTRL);
}

static int d213_rotate(struct d213_ctx *ctx, dma_addr_t input, dma_addr_t output)
{
	struct d213_ge *ge = ctx->ge;
	void __iomem *base = ge->base;
	u32 w, h, status;
	int ret;

	/* The engine can overwrite unread pixels on overlapping surfaces. */
	if (input < (u64)output + d213_size(ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE) &&
	    output < (u64)input + d213_size(ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT))
		return -EINVAL;

	d213_capture_size(ctx, &w, &h);
	ret = clk_prepare_enable(ge->clk);
	if (ret)
		return ret;
	ret = reset_control_deassert(ge->rst);
	if (ret)
		goto disable_clk;

	writel(0, base + GE_CTRL);
	writel(GE_DONE | GE_ERROR, base + GE_STATUS);
	writel(GE_SRC_ENABLE | FIELD_PREP(GE_ROTATION, ctx->rotation) |
	       d213_format(ctx->src_fmt), base + GE_SRC_CTRL);
	writel(ctx->height << 16 | ctx->width, base + GE_SRC_SIZE);
	if (ctx->src_fmt == V4L2_PIX_FMT_NV12) {
		writel(ctx->width << 16 | ctx->width, base + GE_SRC_PITCH);
		writel(input + ctx->width * ctx->height, base + GE_SRC_UV_ADDR);
		d213_jpeg_csc(base);
	} else {
		writel(d213_pitch(ctx->width, ctx->src_fmt), base + GE_SRC_PITCH);
	}
	writel(input, base + GE_SRC_ADDR);
	writel(d213_format(ctx->dst_fmt), base + GE_OUT_CTRL);
	writel(h << 16 | w, base + GE_OUT_SIZE);
	writel(d213_pitch(w, ctx->dst_fmt), base + GE_OUT_PITCH);
	writel(output, base + GE_OUT_ADDR);
	d213_scale(ctx);

	reinit_completion(&ge->done);
	writel(GE_DONE | GE_ERROR, base + GE_CTRL);
	writel(GE_GO | GE_RESET_N, base + GE_START);
	enable_irq(ge->irq);
	if (!wait_for_completion_timeout(&ge->done, msecs_to_jiffies(1000)))
		ret = -ETIMEDOUT;
	disable_irq(ge->irq);
	writel(0, base + GE_CTRL);
	status = readl(base + GE_STATUS);
	if (!ret && !(status & (GE_DONE | GE_ERROR)))
		ret = readl_poll_timeout(base + GE_STATUS, status,
					 status & (GE_DONE | GE_ERROR), 50, 1000000);
	if (!ret && (status & GE_ERROR))
		ret = -EIO;
	if (ret)
		dev_err_ratelimited(ge->dev, "GE job failed: %d status=%#x\n", ret, status);
	writel(status & (GE_DONE | GE_ERROR), base + GE_STATUS);
	readl(base + GE_STATUS);
	reset_control_assert(ge->rst);
disable_clk:
	clk_disable_unprepare(ge->clk);
	return ret;
}

static void d213_work(struct work_struct *work)
{
	struct d213_ctx *ctx = container_of(work, struct d213_ctx, work);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m);
	struct d213_ge *ge = ctx->ge;
	int ret = -ENODEV;

	mutex_lock(&ge->hw_lock);
	if (!ge->removed)
		ret = d213_rotate(ctx, vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0),
				  vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0));
	mutex_unlock(&ge->hw_lock);
	v4l2_m2m_buf_copy_metadata(src, dst);
	src->sequence = ctx->sequence;
	dst->sequence = ctx->sequence++;
	vb2_set_plane_payload(&dst->vb2_buf, 0, ret ? 0 : d213_size(ctx, dst->vb2_buf.type));
	v4l2_m2m_buf_done_and_job_finish(ge->m2m, m2m,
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
	    vb2_get_plane_payload(vb, 0) != size)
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
		q->io_modes = VB2_MMAP | VB2_DMABUF;
		q->drv_priv = ctx;
		q->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
		q->ops = &d213_qops;
		q->mem_ops = &vb2_dma_contig_memops;
		q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		q->lock = &ctx->ge->lock;
		q->dev = ctx->ge->dev;
		ret = vb2_queue_init(q);
		if (ret)
			return ret;
	}
	return 0;
}

static int d213_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "d213-ge");
	strscpy(cap->card, "D213 graphics rotator");
	return 0;
}

static int d213_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index == 2 && V4L2_TYPE_IS_OUTPUT(f->type)) {
		f->pixelformat = V4L2_PIX_FMT_NV12;
		return 0;
	}
	if (f->index > 1)
		return -EINVAL;
	f->pixelformat = f->index ? V4L2_PIX_FMT_RGB565 : V4L2_PIX_FMT_ABGR32;
	return 0;
}

static int d213_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct d213_ctx *ctx = container_of(file_to_v4l2_fh(file), struct d213_ctx, fh);
	struct v4l2_pix_format *pix = &f->fmt.pix;
	u32 fmt = pix->pixelformat == V4L2_PIX_FMT_RGB565 ? V4L2_PIX_FMT_RGB565 :
		  V4L2_PIX_FMT_ABGR32;
	u32 w, h;

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		w = clamp(pix->width, 16U, 2048U);
		h = clamp(pix->height, 16U, 2048U);
		if (pix->pixelformat == V4L2_PIX_FMT_NV12) {
			fmt = V4L2_PIX_FMT_NV12;
			w &= ~1U;
			h &= ~1U;
		}
	} else {
		w = ctx->width;
		h = ctx->height;
		if (ctx->rotation & 1)
			swap(w, h);
		/* Keep at least 16 pixels on both axes and never crop odd edges. */
		if (ctx->src_fmt == V4L2_PIX_FMT_NV12) {
			w = clamp(pix->width, max(16U, w / 2), min(2048U, w * 2));
			h = clamp(pix->height, max(16U, h / 2), min(2048U, h * 2));
		} else if (w >= 32 && h >= 32 && !((w | h) & 1) &&
			   pix->width == w / 2 && pix->height == h / 2) {
			w /= 2;
			h /= 2;
		}
	}
	*pix = (struct v4l2_pix_format) {
		.width = w,
		.height = h,
		.pixelformat = fmt,
		.field = V4L2_FIELD_NONE,
		.bytesperline = d213_pitch(w, fmt),
		.sizeimage = d213_image_size(w, h, fmt),
		.colorspace = V4L2_COLORSPACE_SRGB,
	};
	if (fmt == V4L2_PIX_FMT_NV12) {
		pix->colorspace = V4L2_COLORSPACE_JPEG;
		pix->ycbcr_enc = V4L2_YCBCR_ENC_601;
		pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	}
	return 0;
}

static int d213_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct d213_ctx *ctx = container_of(file_to_v4l2_fh(file), struct d213_ctx, fh);

	if (V4L2_TYPE_IS_CAPTURE(f->type)) {
		f->fmt.pix.pixelformat = ctx->dst_fmt;
		d213_capture_size(ctx, &f->fmt.pix.width, &f->fmt.pix.height);
	} else {
		f->fmt.pix.pixelformat = ctx->src_fmt;
		f->fmt.pix.width = ctx->width;
		f->fmt.pix.height = ctx->height;
	}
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
		ctx->src_fmt = f->fmt.pix.pixelformat;
		ctx->width = f->fmt.pix.width;
		ctx->height = f->fmt.pix.height;
		ctx->scaled_width = ctx->width;
		ctx->scaled_height = ctx->height;
	} else {
		ctx->dst_fmt = f->fmt.pix.pixelformat;
		ctx->scaled_width = f->fmt.pix.width;
		ctx->scaled_height = f->fmt.pix.height;
		if (ctx->rotation & 1)
			swap(ctx->scaled_width, ctx->scaled_height);
	}
	return 0;
}

static const struct v4l2_ioctl_ops d213_ioctl_ops = {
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

static int d213_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct d213_ctx *ctx = container_of(ctrl->handler, struct d213_ctx, controls);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (vb2_is_busy(v4l2_m2m_get_dst_vq(m2m)))
		return -EBUSY;
	ctx->rotation = ctrl->val / 90;
	return 0;
}

static const struct v4l2_ctrl_ops d213_ctrl_ops = {
	.s_ctrl = d213_s_ctrl,
};

static int d213_open(struct file *file)
{
	struct d213_ge *ge = video_drvdata(file);
	struct d213_ctx *ctx;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->ge = ge;
	ctx->src_fmt = V4L2_PIX_FMT_ABGR32;
	ctx->dst_fmt = V4L2_PIX_FMT_ABGR32;
	ctx->width = 640;
	ctx->height = 480;
	ctx->scaled_width = ctx->width;
	ctx->scaled_height = ctx->height;
	INIT_WORK(&ctx->work, d213_work);
	v4l2_fh_init(&ctx->fh, &ge->video);
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(ge->m2m, ctx, d213_queues);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		int ret = PTR_ERR(ctx->fh.m2m_ctx);

		v4l2_fh_exit(&ctx->fh);
		kfree(ctx);
		return ret;
	}
	v4l2_ctrl_handler_init(&ctx->controls, 1);
	v4l2_ctrl_new_std(&ctx->controls, &d213_ctrl_ops, V4L2_CID_ROTATE, 0, 270, 90, 0);
	if (ctx->controls.error) {
		int ret = ctx->controls.error;

		v4l2_ctrl_handler_free(&ctx->controls);
		v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
		v4l2_fh_exit(&ctx->fh);
		kfree(ctx);
		return ret;
	}
	ctx->fh.ctrl_handler = &ctx->controls;
	v4l2_fh_add(&ctx->fh, file);
	return 0;
}

static int d213_release(struct file *file)
{
	struct d213_ctx *ctx = container_of(file_to_v4l2_fh(file), struct d213_ctx, fh);
	struct d213_ge *ge = ctx->ge;

	mutex_lock(&ge->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	cancel_work_sync(&ctx->work);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_ctrl_handler_free(&ctx->controls);
	v4l2_fh_exit(&ctx->fh);
	mutex_unlock(&ge->lock);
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
	struct d213_ge *ge = container_of(v4l2, struct d213_ge, v4l2);

	v4l2_m2m_release(ge->m2m);
	v4l2_device_unregister(v4l2);
	put_device(ge->dev);
	kfree(ge);
}

static int d213_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct d213_ge *ge __free(kfree) = kzalloc_obj(*ge);
	int ret;

	if (!ge)
		return -ENOMEM;
	ge->dev = dev;
	mutex_init(&ge->lock);
	mutex_init(&ge->hw_lock);
	init_completion(&ge->done);
	ge->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(ge->base))
		return PTR_ERR(ge->base);
	ge->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(ge->clk))
		return dev_err_probe(dev, PTR_ERR(ge->clk), "cannot get clock\n");
	ret = clk_set_rate(ge->clk, 200000000);
	if (ret)
		return ret;
	ge->rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(ge->rst))
		return dev_err_probe(dev, PTR_ERR(ge->rst), "cannot get reset\n");
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	ge->irq = platform_get_irq(pdev, 0);
	if (ge->irq < 0)
		return ge->irq;
	ret = devm_request_irq(dev, ge->irq, d213_irq, IRQF_NO_AUTOEN, dev_name(dev), ge);
	if (ret)
		return ret;
	ge->m2m = v4l2_m2m_init(&d213_m2m_ops);
	if (IS_ERR(ge->m2m))
		return PTR_ERR(ge->m2m);
	ret = v4l2_device_register(dev, &ge->v4l2);
	if (ret)
		goto release_m2m;
	ge->v4l2.release = d213_free;
	strscpy(ge->video.name, "d213-ge");
	ge->video.v4l2_dev = &ge->v4l2;
	ge->video.lock = &ge->lock;
	ge->video.fops = &d213_fops;
	ge->video.ioctl_ops = &d213_ioctl_ops;
	ge->video.release = video_device_release_empty;
	ge->video.vfl_dir = VFL_DIR_M2M;
	ge->video.device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	video_set_drvdata(&ge->video, ge);
	ret = video_register_device(&ge->video, VFL_TYPE_VIDEO, -1);
	if (ret) {
		v4l2_device_unregister(&ge->v4l2);
		goto release_m2m;
	}
	get_device(dev);
	platform_set_drvdata(pdev, no_free_ptr(ge));
	return 0;

release_m2m:
	v4l2_m2m_release(ge->m2m);
	return ret;
}

static void d213_remove(struct platform_device *pdev)
{
	struct d213_ge *ge = platform_get_drvdata(pdev);

	mutex_lock(&ge->hw_lock);
	ge->removed = true;
	devm_free_irq(&pdev->dev, ge->irq, ge);
	mutex_unlock(&ge->hw_lock);
	video_unregister_device(&ge->video);
	v4l2_device_disconnect(&ge->v4l2);
	v4l2_device_put(&ge->v4l2);
}

static const struct of_device_id d213_match[] = {
	{ .compatible = "artinchip,d213-ge" },
	{ }
};
MODULE_DEVICE_TABLE(of, d213_match);

static struct platform_driver d213_driver = {
	.probe = d213_probe,
	.remove = d213_remove,
	.driver = {
		.name = "d213-ge",
		.of_match_table = d213_match,
	},
};
module_platform_driver(d213_driver);

MODULE_DESCRIPTION("ArtInChip D213 graphics rotator");
MODULE_LICENSE("GPL");
