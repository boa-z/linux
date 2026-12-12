// SPDX-License-Identifier: GPL-2.0-only
/* ArtInChip D213 parallel video capture */
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/reset.h>

#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#define DVP_CTL		0x000
#define DVP_ENABLE	BIT(0)
#define DVP_PARALLEL	BIT(4)
#define DVP_BT656	BIT(5)
#define DVP_NV16	BIT(12)
#define DVP_NV12	BIT(13)
#define DVP_IEN		0x100
#define DVP_STATUS	0x104
#define DVP_FRAME	BIT(1)
#define DVP_FULL	BIT(3)
#define DVP_ERROR	BIT(6)
#define DVP_INPUT	0x10c
#define DVP_PCLK_FALL	BIT(0)
#define DVP_HREF_HIGH	BIT(1)
#define DVP_VSYNC_FALL	BIT(2)
#define DVP_HORIZONTAL	0x120
#define DVP_VERTICAL	0x128
#define DVP_CAPTURE	0x138
#define DVP_UPDATE	0x13c
#define DVP_Y_ADDR	0x140
#define DVP_UV_ADDR	0x144
#define DVP_Y_STRIDE	0x150
#define DVP_UV_STRIDE	0x154

struct dvp_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct dvp {
	void __iomem *base;
	struct media_device media;
	struct media_pipeline pipe;
	struct media_pad pad;
	struct v4l2_device v4l2;
	struct video_device video;
	struct vb2_queue queue;
	struct v4l2_async_notifier notifier;
	struct v4l2_subdev *source;
	unsigned int source_pad;
	struct v4l2_pix_format pix;
	u32 input, bus, order;
	struct mutex lock;	/* Serializes ioctls and source changes */
	spinlock_t irq_lock;	/* Protects queued buffers and DMA state */
	struct list_head buffers;
	bool running;
	u32 sequence;
};

static int dvp_queue_setup(struct vb2_queue *q, unsigned int *count,
			   unsigned int *planes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct dvp *dvp = vb2_get_drv_priv(q);

	if (!dvp->source)
		return -ENOLINK;
	if (*planes)
		return *planes == 1 && sizes[0] >= dvp->pix.sizeimage ? 0 : -EINVAL;
	*planes = 1;
	sizes[0] = dvp->pix.sizeimage;
	return 0;
}

static int dvp_prepare(struct vb2_buffer *vb)
{
	struct dvp *dvp = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < dvp->pix.sizeimage)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, dvp->pix.sizeimage);
	return 0;
}

/* Capture one frame at a time. Never reuse a buffer returned to userspace. */
static void dvp_arm(struct dvp *dvp)
{
	struct dvp_buffer *buf;
	dma_addr_t addr;

	buf = list_first_entry(&dvp->buffers, struct dvp_buffer, list);
	addr = vb2_dma_contig_plane_dma_addr(&buf->vb.vb2_buf, 0);
	writel(addr, dvp->base + DVP_Y_ADDR);
	writel(addr + dvp->pix.width * dvp->pix.height, dvp->base + DVP_UV_ADDR);
	writel(1, dvp->base + DVP_UPDATE);
	writel(1, dvp->base + DVP_CAPTURE);
}

static void dvp_queue(struct vb2_buffer *vb)
{
	struct dvp *dvp = vb2_get_drv_priv(vb->vb2_queue);
	struct dvp_buffer *buf = container_of(to_vb2_v4l2_buffer(vb), struct dvp_buffer, vb);
	unsigned long flags;

	spin_lock_irqsave(&dvp->irq_lock, flags);
	list_add_tail(&buf->list, &dvp->buffers);
	if (dvp->running && list_is_singular(&dvp->buffers))
		dvp_arm(dvp);
	spin_unlock_irqrestore(&dvp->irq_lock, flags);
}

static irqreturn_t dvp_irq(int irq, void *arg)
{
	struct dvp *dvp = arg;
	struct dvp_buffer *buf;
	u32 status;

	guard(spinlock)(&dvp->irq_lock);
	status = readl(dvp->base + DVP_STATUS);
	if (!status)
		return IRQ_NONE;
	writel(status, dvp->base + DVP_STATUS);
	if (!dvp->running || list_empty(&dvp->buffers))
		return IRQ_HANDLED;
	if (status & (DVP_FULL | DVP_ERROR)) {
		writel(0, dvp->base + DVP_IEN);
		writel(0, dvp->base + DVP_CAPTURE);
		dvp->running = false;
		vb2_queue_error(&dvp->queue);
		return IRQ_HANDLED;
	}
	if (!(status & DVP_FRAME))
		return IRQ_HANDLED;

	buf = list_first_entry(&dvp->buffers, struct dvp_buffer, list);
	list_del(&buf->list);
	buf->vb.vb2_buf.timestamp = ktime_get_ns();
	buf->vb.sequence = dvp->sequence++;
	buf->vb.field = V4L2_FIELD_NONE;
	vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
	if (!list_empty(&dvp->buffers))
		dvp_arm(dvp);
	return IRQ_HANDLED;
}

static void dvp_flush(struct dvp *dvp, enum vb2_buffer_state state)
{
	struct dvp_buffer *buf, *next;

	guard(spinlock_irq)(&dvp->irq_lock);
	list_for_each_entry_safe(buf, next, &dvp->buffers, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
}

static int dvp_start(struct vb2_queue *q, unsigned int count)
{
	struct dvp *dvp = vb2_get_drv_priv(q);
	struct v4l2_pix_format *pix = &dvp->pix;
	u32 ctl = dvp->bus | dvp->order | DVP_ENABLE;
	int ret;

	if (!dvp->source) {
		ret = -ENOLINK;
		goto flush;
	}
	ret = video_device_pipeline_start(&dvp->video, &dvp->pipe);
	if (ret)
		goto flush;
	ret = v4l2_subdev_enable_streams(dvp->source, dvp->source_pad, BIT_ULL(0));
	if (ret) {
		video_device_pipeline_stop(&dvp->video);
		goto flush;
	}

	ctl |= pix->pixelformat == V4L2_PIX_FMT_NV16 ? DVP_NV16 : DVP_NV12;
	spin_lock_irq(&dvp->irq_lock);
	writel(ctl, dvp->base + DVP_CTL);
	writel(dvp->input, dvp->base + DVP_INPUT);
	writel((pix->width * 2 - 1) << 16, dvp->base + DVP_HORIZONTAL);
	writel((pix->height - 1) << 16, dvp->base + DVP_VERTICAL);
	writel(pix->width, dvp->base + DVP_Y_STRIDE);
	writel(pix->width, dvp->base + DVP_UV_STRIDE);
	writel(readl(dvp->base + DVP_STATUS), dvp->base + DVP_STATUS);
	writel(DVP_FRAME | DVP_FULL | DVP_ERROR, dvp->base + DVP_IEN);
	dvp->sequence = 0;
	dvp->running = true;
	dvp_arm(dvp);
	spin_unlock_irq(&dvp->irq_lock);
	return 0;
flush:
	dvp_flush(dvp, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void dvp_stop(struct vb2_queue *q)
{
	struct dvp *dvp = vb2_get_drv_priv(q);

	spin_lock_irq(&dvp->irq_lock);
	dvp->running = false;
	writel(0, dvp->base + DVP_IEN);
	writel(0, dvp->base + DVP_CAPTURE);
	writel(0, dvp->base + DVP_CTL);
	readl(dvp->base + DVP_CTL);
	spin_unlock_irq(&dvp->irq_lock);
	v4l2_subdev_disable_streams(dvp->source, dvp->source_pad, BIT_ULL(0));
	video_device_pipeline_stop(&dvp->video);
	dvp_flush(dvp, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops dvp_queue_ops = {
	.queue_setup = dvp_queue_setup,
	.buf_prepare = dvp_prepare,
	.buf_queue = dvp_queue,
	.start_streaming = dvp_start,
	.stop_streaming = dvp_stop,
};

static int dvp_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "d213-dvp");
	strscpy(cap->card, "D213 parallel video capture");
	return 0;
}

static int dvp_enum_input(struct file *file, void *priv, struct v4l2_input *in)
{
	struct dvp *dvp = video_drvdata(file);

	if (in->index)
		return -EINVAL;
	in->type = V4L2_INPUT_TYPE_CAMERA;
	strscpy(in->name, "Parallel video");
	if (!dvp->source)
		in->status = V4L2_IN_ST_NO_SIGNAL;
	return 0;
}

static int dvp_g_input(struct file *file, void *priv, unsigned int *input)
{
	*input = 0;
	return 0;
}

static int dvp_s_input(struct file *file, void *priv, unsigned int input)
{
	return input ? -EINVAL : 0;
}

static int dvp_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index > 1)
		return -EINVAL;
	f->pixelformat = f->index ? V4L2_PIX_FMT_NV12 : V4L2_PIX_FMT_NV16;
	return 0;
}

static int dvp_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct dvp *dvp = video_drvdata(file);

	if (!dvp->source)
		return -ENOLINK;
	f->fmt.pix = dvp->pix;
	return 0;
}

static int dvp_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_pix_format *pix = &f->fmt.pix;
	bool nv12 = pix->pixelformat == V4L2_PIX_FMT_NV12;
	int ret;

	ret = dvp_g_fmt(file, priv, f);
	if (ret)
		return ret;
	pix->pixelformat = nv12 ? V4L2_PIX_FMT_NV12 : V4L2_PIX_FMT_NV16;
	pix->sizeimage = pix->width * pix->height * (nv12 ? 3 : 4) / 2;
	return 0;
}

static int dvp_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct dvp *dvp = video_drvdata(file);
	int ret;

	if (vb2_is_busy(&dvp->queue))
		return -EBUSY;
	ret = dvp_try_fmt(file, priv, f);
	if (!ret)
		dvp->pix = f->fmt.pix;
	return ret;
}

static const struct v4l2_ioctl_ops dvp_ioctl_ops = {
	.vidioc_querycap = dvp_querycap,
	.vidioc_enum_input = dvp_enum_input,
	.vidioc_g_input = dvp_g_input,
	.vidioc_s_input = dvp_s_input,
	.vidioc_enum_fmt_vid_cap = dvp_enum_fmt,
	.vidioc_try_fmt_vid_cap = dvp_try_fmt,
	.vidioc_s_fmt_vid_cap = dvp_s_fmt,
	.vidioc_g_fmt_vid_cap = dvp_g_fmt,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations dvp_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.poll = vb2_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
};

static int dvp_bound(struct v4l2_async_notifier *nf, struct v4l2_subdev *sd,
		     struct v4l2_async_connection *asc)
{
	struct dvp *dvp = container_of(nf, struct dvp, notifier);
	struct v4l2_subdev_format fmt = { .which = V4L2_SUBDEV_FORMAT_ACTIVE };
	struct v4l2_mbus_framefmt *bus = &fmt.format;
	int ret;
	u32 order;

	guard(mutex)(&dvp->lock);
	ret = media_entity_get_fwnode_pad(&sd->entity, asc->match.fwnode, MEDIA_PAD_FL_SOURCE);
	if (ret < 0)
		return ret;
	fmt.pad = ret;
	ret = v4l2_subdev_call_state_active(sd, pad, get_fmt, &fmt);
	if (ret)
		return ret;
	if (bus->field != V4L2_FIELD_NONE || !bus->width || !bus->height ||
	    bus->width > 4096 || bus->height > 4096 || ((bus->width | bus->height) & 1))
		return -EINVAL;
	switch (bus->code) {
	case MEDIA_BUS_FMT_YUYV8_2X8:
		order = 0;
		break;
	case MEDIA_BUS_FMT_YVYU8_2X8:
		order = BIT(8);
		break;
	case MEDIA_BUS_FMT_UYVY8_2X8:
		order = BIT(9);
		break;
	case MEDIA_BUS_FMT_VYUY8_2X8:
		order = BIT(9) | BIT(8);
		break;
	default:
		return -EINVAL;
	}
	if (vb2_is_busy(&dvp->queue) &&
	    (bus->width != dvp->pix.width || bus->height != dvp->pix.height))
		return -EBUSY;
	ret = media_create_pad_link(&sd->entity, fmt.pad, &dvp->video.entity, 0,
				    MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE);
	if (ret)
		return ret;
	dvp->source = sd;
	dvp->source_pad = fmt.pad;
	dvp->order = order;
	if (!vb2_is_busy(&dvp->queue)) {
		v4l2_fill_pix_format(&dvp->pix, bus);
		dvp->pix.bytesperline = bus->width;
		dvp->pix.pixelformat = V4L2_PIX_FMT_NV16;
		dvp->pix.sizeimage = bus->width * bus->height * 2;
	}
	return 0;
}

static void dvp_unbind(struct v4l2_async_notifier *nf, struct v4l2_subdev *sd,
		       struct v4l2_async_connection *asc)
{
	struct dvp *dvp = container_of(nf, struct dvp, notifier);

	guard(mutex)(&dvp->lock);
	if (vb2_is_streaming(&dvp->queue)) {
		vb2_streamoff(&dvp->queue, dvp->queue.type);
		vb2_queue_error(&dvp->queue);
	}
	dvp->source = NULL;
}

static const struct v4l2_async_notifier_operations dvp_notify_ops = {
	.bound = dvp_bound,
	.unbind = dvp_unbind,
};

static int dvp_parse_endpoint(struct dvp *dvp, struct device *dev)
{
	struct v4l2_async_connection *asc;
	struct v4l2_fwnode_endpoint ep = {};
	struct fwnode_handle *node __free(fwnode_handle) =
		fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	unsigned int flags;
	int ret;

	if (!node)
		return -ENODEV;
	ret = v4l2_fwnode_endpoint_parse(node, &ep);
	if (ret)
		return ret;
	if ((ep.bus_type != V4L2_MBUS_PARALLEL && ep.bus_type != V4L2_MBUS_BT656) ||
	    ep.bus.parallel.bus_width != 8 || ep.bus.parallel.data_shift)
		return -EINVAL;
	dvp->bus = ep.bus_type == V4L2_MBUS_PARALLEL ? DVP_PARALLEL : DVP_BT656;
	flags = ep.bus.parallel.flags;
	if (flags & V4L2_MBUS_PCLK_SAMPLE_FALLING)
		dvp->input |= DVP_PCLK_FALL;
	if (flags & V4L2_MBUS_HSYNC_ACTIVE_HIGH)
		dvp->input |= DVP_HREF_HIGH;
	if (flags & V4L2_MBUS_VSYNC_ACTIVE_LOW)
		dvp->input |= DVP_VSYNC_FALL;
	asc = v4l2_async_nf_add_fwnode_remote(&dvp->notifier, node, struct v4l2_async_connection);
	return PTR_ERR_OR_ZERO(asc);
}

static void dvp_release(struct v4l2_device *v4l2)
{
	struct dvp *dvp = container_of(v4l2, struct dvp, v4l2);

	media_entity_cleanup(&dvp->video.entity);
	media_device_cleanup(&dvp->media);
	mutex_destroy(&dvp->lock);
	kfree(dvp);
}

static void dvp_put(void *data)
{
	struct dvp *dvp = data;

	v4l2_device_put(&dvp->v4l2);
}

static int dvp_register_video(struct dvp *dvp, struct device *dev)
{
	struct video_device *vdev = &dvp->video;
	struct vb2_queue *q = &dvp->queue;
	int ret;

	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->dev = dev;
	q->drv_priv = dvp;
	q->lock = &dvp->lock;
	q->ops = &dvp_queue_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->buf_struct_size = sizeof(struct dvp_buffer);
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->min_queued_buffers = 1;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	strscpy(vdev->name, "D213 DVP");
	vdev->v4l2_dev = &dvp->v4l2;
	vdev->fops = &dvp_fops;
	vdev->ioctl_ops = &dvp_ioctl_ops;
	vdev->queue = q;
	vdev->lock = &dvp->lock;
	vdev->release = video_device_release_empty;
	vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
	video_set_drvdata(vdev, dvp);
	dvp->pad.flags = MEDIA_PAD_FL_SINK | MEDIA_PAD_FL_MUST_CONNECT;
	ret = media_entity_pads_init(&vdev->entity, 1, &dvp->pad);
	if (ret)
		return ret;
	return video_register_device(vdev, VFL_TYPE_VIDEO, -1);
}

static int dvp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct clk *clk;
	struct dvp *dvp;
	void __iomem *base;
	int irq, ret;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to enable clock\n");
	rst = devm_reset_control_get_exclusive_deasserted(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "failed to deassert reset\n");

	dvp = kzalloc_obj(*dvp);
	if (!dvp)
		return -ENOMEM;
	dvp->base = base;
	mutex_init(&dvp->lock);
	spin_lock_init(&dvp->irq_lock);
	INIT_LIST_HEAD(&dvp->buffers);
	platform_set_drvdata(pdev, dvp);
	dvp->media.dev = dev;
	strscpy(dvp->media.model, "ArtInChip D213 DVP");
	media_device_init(&dvp->media);
	dvp->v4l2.mdev = &dvp->media;
	dvp->v4l2.release = dvp_release;
	ret = v4l2_device_register(dev, &dvp->v4l2);
	if (ret) {
		dvp_release(&dvp->v4l2);
		return ret;
	}
	ret = devm_add_action(dev, dvp_put, dvp);
	if (ret) {
		v4l2_device_unregister(&dvp->v4l2);
		dvp_put(dvp);
		return ret;
	}
	writel(0, base + DVP_IEN);
	writel(0, base + DVP_CTL);
	ret = devm_request_irq(dev, irq, dvp_irq, 0, dev_name(dev), dvp);
	if (ret)
		goto unregister;
	v4l2_async_nf_init(&dvp->notifier, &dvp->v4l2);
	dvp->notifier.ops = &dvp_notify_ops;
	ret = dvp_parse_endpoint(dvp, dev);
	if (ret)
		goto cleanup;
	ret = media_device_register(&dvp->media);
	if (ret)
		goto cleanup;
	ret = dvp_register_video(dvp, dev);
	if (ret)
		goto media;
	ret = v4l2_async_nf_register(&dvp->notifier);
	if (!ret)
		return 0;
	vb2_video_unregister_device(&dvp->video);
media:
	media_device_unregister(&dvp->media);
cleanup:
	v4l2_async_nf_cleanup(&dvp->notifier);
unregister:
	v4l2_device_unregister(&dvp->v4l2);
	return ret;
}

static void dvp_remove(struct platform_device *pdev)
{
	struct dvp *dvp = platform_get_drvdata(pdev);

	v4l2_async_nf_unregister(&dvp->notifier);
	v4l2_async_nf_cleanup(&dvp->notifier);
	vb2_video_unregister_device(&dvp->video);
	media_device_unregister(&dvp->media);
	v4l2_device_unregister(&dvp->v4l2);
}

static const struct of_device_id dvp_match[] = {
	{ .compatible = "artinchip,d213-dvp" },
	{}
};
MODULE_DEVICE_TABLE(of, dvp_match);

static struct platform_driver dvp_driver = {
	.probe = dvp_probe,
	.remove = dvp_remove,
	.driver = {
		.name = "d213-dvp",
		.of_match_table = dvp_match,
	},
};
module_platform_driver(dvp_driver);

MODULE_DESCRIPTION("ArtInChip D213 digital video port");
MODULE_LICENSE("GPL");
