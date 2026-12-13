// SPDX-License-Identifier: GPL-2.0-only
/* ArtInChip D213 display engine */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/reset.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_drv.h>
#include <drm/drm_dumb_buffers.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_module.h>
#include <drm/drm_panel.h>
#include <drm/drm_print.h>
#include <drm/drm_vblank.h>

#define DE_UPDATE		0x008
#define DE_VIDEO_CTRL		0x020
#define DE_UI_CTRL		0x0a0
#define  UI_ENABLE		BIT(0)
#define  UI_FORMAT		GENMASK(14, 8)
#define  UI_XRGB8888		0x04
#define  UI_RGB565		0x0e
#define DE_UI_SIZE		0x0a4
#define DE_UI_RECTS		0x0b0
#define DE_RECT_SIZE		0x0c0
#define DE_RECT_OFFSET		0x0c4
#define DE_RECT_PITCH		0x0c8
#define DE_RECT_ADDR		0x0cc
#define DE_BG_COLOR		0x100
#define DE_OUTPUT_SIZE		0x104
#define DE_UI_OFFSET		0x10c
#define DE_WB_CTRL		0x170
#define  DE_SOFT_RESET_EN	BIT(16)
#define DE_TIMING_CTRL		0x1d0
#define DE_IRQ_ENABLE		0x1d4
#define DE_IRQ_STATUS		0x1d8
#define  DE_VBLANK		BIT(0)
#define  DE_UNDERFLOW		BIT(2)
#define DE_LINE_CTRL		0x1dc
#define  DE_PREFETCH_LINES	GENMASK(28, 16)
#define DE_ACTIVE		0x1e0
#define DE_HPORCH		0x1e4
#define DE_VPORCH		0x1e8
#define DE_SYNC			0x1ec
#define DE_POLARITY		0x1f0
#define  DE_HSYNC_HIGH		BIT(0)
#define  DE_VSYNC_HIGH		BIT(1)
#define DE_TIMING_DEBUG		0x1f4
#define DE_UI_QOS		0x88c
#define  DE_GREEN		GENMASK(31, 28)
#define  DE_HIGH		GENMASK(25, 16)
#define  DE_RED			GENMASK(15, 12)
#define  DE_LOW			GENMASK(9, 0)

#define DE_READ_CTRL		0x890
#define  DE_OUTSTANDING		GENMASK(20, 16)
#define  DE_URGENT_EN		BIT(15)
#define  DE_URGENT_THRESHOLD	GENMASK(9, 0)

#define DE_MAX_SIZE		2048
#define DE_MIN_SIZE		64
#define DE_PITCH_ALIGN		8

struct aic_de {
	struct drm_device drm;
	struct drm_plane primary;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	void __iomem *base;
	struct clk *pix;
	struct reset_control *rst;
	int irq;
	u32 frame_irqs;
	bool running;
};

static inline struct aic_de *to_de(struct drm_device *drm)
{
	return container_of(drm, struct aic_de, drm);
}

static u32 de_pair(u32 lo, u32 hi)
{
	return lo | (hi << 16);
}

static int de_plane_check(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = ps->fb;
	struct drm_crtc_state *cs;
	u64 addr, size;
	int ret;

	if (!ps->crtc)
		return 0;
	if (ps->crtc_x || ps->crtc_y)
		return -EINVAL;

	cs = drm_atomic_get_new_crtc_state(state, ps->crtc);
	ret = drm_atomic_helper_check_plane_state(ps, cs, DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING, false, false);
	if (ret)
		return ret;
	if (!ps->visible || ps->crtc_w != cs->mode.hdisplay || ps->crtc_h != cs->mode.vdisplay)
		return -EINVAL;

	if ((ps->src_x | ps->src_y | ps->src_w | ps->src_h) & 0xffff)
		return -EINVAL;
	if (!IS_ALIGNED(fb->pitches[0], DE_PITCH_ALIGN) || fb->pitches[0] > 0x7fff)
		return -EINVAL;

	/* GEM DMA requires a contiguous mapping even for PRIME imports. */
	addr = drm_fb_dma_get_gem_addr(fb, ps, 0);
	size = (u64)(ps->crtc_h - 1) * fb->pitches[0] + ps->crtc_w * fb->format->cpp[0];
	if (!IS_ALIGNED(addr, fb->format->cpp[0]) || addr + size - 1 > U32_MAX)
		return -EINVAL;

	return 0;
}

static void de_plane_update(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct aic_de *de = to_de(plane->dev);
	struct drm_framebuffer *fb = ps->fb;
	u32 format;

	if (!ps->crtc || !ps->visible) {
		writel(0, de->base + DE_UI_CTRL);
		return;
	}

	format = fb->format->format == DRM_FORMAT_RGB565 ? UI_RGB565 : UI_XRGB8888;
	writel(de_pair(ps->crtc_w, ps->crtc_h), de->base + DE_RECT_SIZE);
	writel(0, de->base + DE_RECT_OFFSET);
	writel(fb->pitches[0], de->base + DE_RECT_PITCH);
	writel(drm_fb_dma_get_gem_addr(fb, ps, 0), de->base + DE_RECT_ADDR);
	writel(BIT(0), de->base + DE_UI_RECTS);
	writel(FIELD_PREP(UI_FORMAT, format) | UI_ENABLE, de->base + DE_UI_CTRL);
}

static const struct drm_plane_helper_funcs de_plane_helpers = {
	.prepare_fb = drm_gem_plane_helper_prepare_fb,
	.atomic_check = de_plane_check,
	.atomic_update = de_plane_update,
};

static const struct drm_plane_funcs de_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.atomic_create_state = drm_atomic_helper_plane_create_state,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

static int de_enable_vblank(struct drm_crtc *crtc)
{
	struct aic_de *de = to_de(crtc->dev);

	writel(DE_VBLANK, de->base + DE_IRQ_STATUS);
	writel(DE_UNDERFLOW | DE_VBLANK, de->base + DE_IRQ_ENABLE);
	return 0;
}

static void de_disable_vblank(struct drm_crtc *crtc)
{
	struct aic_de *de = to_de(crtc->dev);

	writel(DE_UNDERFLOW, de->base + DE_IRQ_ENABLE);
}

static irqreturn_t de_irq(int irq, void *data)
{
	struct aic_de *de = data;
	u32 status = readl(de->base + DE_IRQ_STATUS) & readl(de->base + DE_IRQ_ENABLE);

	if (!status)
		return IRQ_NONE;

	writel(status, de->base + DE_IRQ_STATUS);
	if (status & DE_UNDERFLOW)
		drm_err_ratelimited(&de->drm,
				    "scanout underflow: vblank IRQs=%u line=%#x status=%#x\n",
				    de->frame_irqs, readl(de->base + DE_TIMING_DEBUG), status);
	if (status & DE_VBLANK) {
		de->frame_irqs++;
		drm_crtc_handle_vblank(&de->crtc);
	}

	return IRQ_HANDLED;
}

static enum drm_mode_status de_mode_valid(struct drm_crtc *crtc,
					  const struct drm_display_mode *m)
{
	struct aic_de *de = to_de(crtc->dev);
	long rate, target;

	if (m->flags & DRM_MODE_FLAG_INTERLACE)
		return MODE_NO_INTERLACE;
	if (m->flags & DRM_MODE_FLAG_DBLSCAN)
		return MODE_NO_DBLESCAN;
	if (m->hdisplay < DE_MIN_SIZE || m->hdisplay > DE_MAX_SIZE ||
	    m->hsync_start - m->hdisplay > 0x1fff || m->htotal - m->hsync_end > 0x1fff ||
	    m->hsync_end - m->hsync_start > 0x7ff)
		return MODE_BAD_HVALUE;
	if (m->vdisplay < DE_MIN_SIZE || m->vdisplay > DE_MAX_SIZE ||
	    m->vsync_start - m->vdisplay > 0x1fff || m->vtotal - m->vsync_end > 0x1fff ||
	    m->vsync_end - m->vsync_start > 0x7ff)
		return MODE_BAD_VVALUE;
	if (m->clock <= 0 || m->clock > 148500)
		return MODE_CLOCK_RANGE;

	target = m->clock * 1000L;
	rate = clk_round_rate(de->pix, target);
	if (rate <= 0 || abs(rate - target) > target / 100)
		return MODE_CLOCK_RANGE;

	return MODE_OK;
}

static int de_crtc_check(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);

	if (!cs->enable)
		return 0;
	if (de_mode_valid(crtc, &cs->adjusted_mode) != MODE_OK)
		return -EINVAL;

	return drm_atomic_helper_check_crtc_primary_plane(cs);
}

static void de_crtc_begin(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct aic_de *de = to_de(crtc->dev);

	/* Freeze shadow registers while programming the whole frame. */
	writel(0, de->base + DE_UPDATE);
}

static void de_commit(struct aic_de *de)
{
	struct drm_crtc *crtc = &de->crtc;
	struct drm_pending_vblank_event *event = crtc->state->event;
	unsigned long flags;

	/* Do not let an old pending vblank retire the previous framebuffer.
	 * A boundary during publication can delay the event by one frame.
	 */
	disable_irq(de->irq);
	if (de->running) {
		writel(1, de->base + DE_UPDATE);
		writel(DE_VBLANK, de->base + DE_IRQ_STATUS);
	}
	if (event) {
		spin_lock_irqsave(&de->drm.event_lock, flags);
		crtc->state->event = NULL;
		if (de->running && !drm_crtc_vblank_get(crtc))
			drm_crtc_arm_vblank_event(crtc, event);
		else
			drm_crtc_send_vblank_event(crtc, event);
		spin_unlock_irqrestore(&de->drm.event_lock, flags);
	}
	enable_irq(de->irq);
}

static void de_crtc_flush(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	/* The enable hook publishes the first frame after programming timing. */
	if (!crtc->state->active || !drm_atomic_crtc_needs_modeset(crtc->state))
		de_commit(to_de(crtc->dev));
}

static void de_crtc_enable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	const struct drm_display_mode *m = &crtc->state->adjusted_mode;
	struct aic_de *de = to_de(crtc->dev);
	u32 size = de_pair(m->hdisplay, m->vdisplay);
	u32 polarity = 0, fetch;
	int ret;

	ret = clk_set_rate(de->pix, m->clock * 1000UL);
	if (!ret && abs((long)clk_get_rate(de->pix) - m->clock * 1000L) > m->clock * 10L) {
		drm_err(&de->drm, "pixel clock %lu Hz, requested %d kHz\n",
			clk_get_rate(de->pix), m->clock);
		ret = -ERANGE;
	}
	if (!ret)
		ret = clk_prepare_enable(de->pix);
	if (ret) {
		drm_err(&de->drm, "cannot enable pixel clock: %d\n", ret);
		de_commit(de);
		return;
	}

	if (m->flags & DRM_MODE_FLAG_PHSYNC)
		polarity |= DE_HSYNC_HIGH;
	if (m->flags & DRM_MODE_FLAG_PVSYNC)
		polarity |= DE_VSYNC_HIGH;
	writel(size, de->base + DE_ACTIVE);
	writel(de_pair(m->hsync_start - m->hdisplay, m->htotal - m->hsync_end),
	       de->base + DE_HPORCH);
	writel(de_pair(m->vsync_start - m->vdisplay, m->vtotal - m->vsync_end),
	       de->base + DE_VPORCH);
	writel(de_pair(m->hsync_end - m->hsync_start, m->vsync_end - m->vsync_start),
	       de->base + DE_SYNC);
	writel(polarity, de->base + DE_POLARITY);
	writel(FIELD_PREP(DE_PREFETCH_LINES, 2), de->base + DE_LINE_CTRL);
	writel(DE_SOFT_RESET_EN, de->base + DE_WB_CTRL);

	/* Let the UI fetcher raise urgency before its FIFO drains. */
	writel(FIELD_PREP(DE_GREEN, 13) | FIELD_PREP(DE_HIGH, 96) |
	       FIELD_PREP(DE_RED, 13) | FIELD_PREP(DE_LOW, 64), de->base + DE_UI_QOS);
	fetch = readl(de->base + DE_READ_CTRL);
	fetch &= ~(DE_OUTSTANDING | DE_URGENT_THRESHOLD);
	fetch |= FIELD_PREP(DE_OUTSTANDING, 31) | DE_URGENT_EN |
		 FIELD_PREP(DE_URGENT_THRESHOLD, 64);
	writel(fetch, de->base + DE_READ_CTRL);
	writel(0, de->base + DE_VIDEO_CTRL);
	writel(0, de->base + DE_BG_COLOR);
	writel(size, de->base + DE_OUTPUT_SIZE);
	writel(size, de->base + DE_UI_SIZE);
	writel(0, de->base + DE_UI_OFFSET);
	de->frame_irqs = 0;
	writel(DE_VBLANK | DE_UNDERFLOW, de->base + DE_IRQ_STATUS);
	writel(DE_UNDERFLOW, de->base + DE_IRQ_ENABLE);
	de->running = true;
	drm_crtc_vblank_on(crtc);
	de_commit(de);
}

/* Start scanout after the panel and the output bridge are prepared. */
static void de_encoder_enable(struct drm_encoder *encoder,
			      struct drm_atomic_commit *state)
{
	struct aic_de *de = to_de(encoder->dev);

	if (de->running)
		writel(1, de->base + DE_TIMING_CTRL);
}

static const struct drm_encoder_helper_funcs de_encoder_helpers = {
	.atomic_enable = de_encoder_enable,
};

static void de_crtc_disable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct aic_de *de = to_de(crtc->dev);
	int ret;

	if (!de->running)
		return;

	writel(0, de->base + DE_TIMING_CTRL);
	drm_crtc_vblank_off(crtc);
	writel(0, de->base + DE_IRQ_ENABLE);
	readl(de->base + DE_IRQ_ENABLE);
	synchronize_irq(de->irq);

	/*
	 * Stopping the timing generator alone leaves fetch state behind.
	 * Reset while both clocks are live, before the next atomic commit
	 * stages its primary plane. Page flips never pass through here.
	 */
	ret = reset_control_assert(de->rst);
	if (!ret) {
		usleep_range(2, 5);
		ret = reset_control_deassert(de->rst);
	}
	if (ret)
		drm_err(&de->drm, "cannot reset scanout: %d\n", ret);
	clk_disable_unprepare(de->pix);
	de->running = false;
}

static const struct drm_crtc_helper_funcs de_crtc_helpers = {
	.mode_valid = de_mode_valid,
	.atomic_check = de_crtc_check,
	.atomic_begin = de_crtc_begin,
	.atomic_flush = de_crtc_flush,
	.atomic_enable = de_crtc_enable,
	.atomic_disable = de_crtc_disable,
};

static const struct drm_crtc_funcs de_crtc_funcs = {
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.destroy = drm_crtc_cleanup,
	.atomic_create_state = drm_atomic_helper_crtc_create_state,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = de_enable_vblank,
	.disable_vblank = de_disable_vblank,
};

static const struct drm_mode_config_funcs de_config_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

static const u32 de_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_RGB565,
};

static const u64 de_modifiers[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID,
};

static int de_modeset_init(struct aic_de *de, struct drm_bridge *bridge)
{
	struct drm_device *drm = &de->drm;
	struct drm_connector *connector;
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	drm->mode_config.funcs = &de_config_funcs;
	drm->mode_config.min_width = DE_MIN_SIZE;
	drm->mode_config.min_height = DE_MIN_SIZE;
	drm->mode_config.max_width = DE_MAX_SIZE;
	drm->mode_config.max_height = DE_MAX_SIZE;

	ret = drm_universal_plane_init(drm, &de->primary, BIT(0), &de_plane_funcs,
				       de_formats, ARRAY_SIZE(de_formats), de_modifiers,
				       DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&de->primary, &de_plane_helpers);

	ret = drm_crtc_init_with_planes(drm, &de->crtc, &de->primary, NULL, &de_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&de->crtc, &de_crtc_helpers);

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;
	drm_crtc_vblank_off(&de->crtc);

	ret = drmm_encoder_init(drm, &de->encoder, NULL, DRM_MODE_ENCODER_NONE, NULL);
	if (ret)
		return ret;
	drm_encoder_helper_add(&de->encoder, &de_encoder_helpers);
	de->encoder.possible_crtcs = drm_crtc_mask(&de->crtc);
	ret = drm_bridge_attach(&de->encoder, bridge, NULL, DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret)
		return ret;
	connector = drm_bridge_connector_init(drm, &de->encoder);
	if (IS_ERR(connector))
		return PTR_ERR(connector);

	drm_mode_config_reset(drm);
	return 0;
}

static int de_dumb_create(struct drm_file *file, struct drm_device *drm,
			  struct drm_mode_create_dumb *args)
{
	int ret;

	ret = drm_mode_size_dumb(drm, args, DE_PITCH_ALIGN, 0);
	if (ret)
		return ret;
	return drm_gem_dma_dumb_create_internal(file, drm, args);
}

DEFINE_DRM_GEM_DMA_FOPS(de_fops);

static const struct drm_driver de_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	DRM_GEM_DMA_DRIVER_OPS_WITH_DUMB_CREATE(de_dumb_create),
	DRM_FBDEV_DMA_DRIVER_OPS,
	.fops = &de_fops,
	.name = "artinchip",
	.desc = "ArtInChip D213 display engine",
	.major = 1,
	.minor = 0,
};

static int de_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct drm_bridge *bridge;
	struct clk *core;
	struct aic_de *de;
	int ret;

	bridge = devm_drm_of_get_bridge(dev, dev->of_node, 0, 0);
	if (IS_ERR(bridge))
		return dev_err_probe(dev, PTR_ERR(bridge), "cannot get output bridge\n");

	de = devm_drm_dev_alloc(dev, &de_driver, struct aic_de, drm);
	if (IS_ERR(de))
		return PTR_ERR(de);
	platform_set_drvdata(pdev, de);
	de->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(de->base))
		return PTR_ERR(de->base);
	de->irq = platform_get_irq(pdev, 0);
	if (de->irq < 0)
		return de->irq;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	de->pix = devm_clk_get(dev, "pix");
	if (IS_ERR(de->pix))
		return dev_err_probe(dev, PTR_ERR(de->pix), "cannot get pixel clock\n");
	core = devm_clk_get_enabled(dev, "de");
	if (IS_ERR(core))
		return dev_err_probe(dev, PTR_ERR(core), "cannot enable core clock\n");
	ret = clk_set_rate(core, 200000000);
	if (ret)
		return dev_err_probe(dev, ret, "cannot set core clock rate\n");
	de->rst = devm_reset_control_get_exclusive_deasserted(dev, NULL);
	if (IS_ERR(de->rst))
		return dev_err_probe(dev, PTR_ERR(de->rst), "cannot release reset\n");

	writel(0, de->base + DE_IRQ_ENABLE);
	writel(0, de->base + DE_TIMING_CTRL);
	writel(0, de->base + DE_UPDATE);
	ret = de_modeset_init(de, bridge);
	if (ret)
		return dev_err_probe(dev, ret, "cannot initialise display pipeline\n");
	ret = devm_request_irq(dev, de->irq, de_irq, 0, dev_name(dev), de);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request display interrupt\n");
	ret = drm_dev_register(&de->drm, 0);
	if (ret)
		return ret;
	drm_client_setup_with_fourcc(&de->drm, DRM_FORMAT_XRGB8888);
	return 0;
}

static void de_shutdown(struct platform_device *pdev)
{
	struct aic_de *de = platform_get_drvdata(pdev);

	drm_atomic_helper_shutdown(&de->drm);
}

static void de_remove(struct platform_device *pdev)
{
	struct aic_de *de = platform_get_drvdata(pdev);

	drm_dev_unregister(&de->drm);
	de_shutdown(pdev);
}

static int de_suspend(struct device *dev)
{
	struct aic_de *de = dev_get_drvdata(dev);

	return drm_mode_config_helper_suspend(&de->drm);
}

static int de_resume(struct device *dev)
{
	struct aic_de *de = dev_get_drvdata(dev);

	return drm_mode_config_helper_resume(&de->drm);
}

static DEFINE_SIMPLE_DEV_PM_OPS(de_pm_ops, de_suspend, de_resume);

static const struct of_device_id de_match[] = {
	{ .compatible = "artinchip,d213-de" },
	{ }
};
MODULE_DEVICE_TABLE(of, de_match);

static struct platform_driver de_platform_driver = {
	.probe = de_probe,
	.remove = de_remove,
	.shutdown = de_shutdown,
	.driver = {
		.name = "artinchip-de",
		.of_match_table = de_match,
		.pm = pm_sleep_ptr(&de_pm_ops),
	},
};

drm_module_platform_driver(de_platform_driver);

MODULE_DESCRIPTION("ArtInChip D213 display engine");
MODULE_LICENSE("GPL");
