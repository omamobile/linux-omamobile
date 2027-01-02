// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung ANA6707 DSI command-mode AMOLED panel, the Google Pixel Fold's
 * inner 1840x2208 display
 *
 * Commands from Google's GPL panel driver
 * (kernel/devices/google/felix, display/panel-samsung-ana6707-f10.c),
 * Copyright (c) 2022 Google LLC.
 *
 * The bootloader powers the panel on, configures it (DSC included) and
 * leaves it running. The driver takes it over as it is and never resets
 * it or switches its rails: it sends nothing until the brightness or the
 * power state changes. unprepare() puts the panel to sleep, and
 * prepare() wakes it with Google's initialisation. The sequences are the
 * ones Google sends to DVT1 and later panels, which the phones ship with.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>

#include <video/mipi_display.h>

#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

/* Normal range; 2049..3320 are the high brightness mode (HBM) levels. */
#define ANA6707_MIN_BRIGHTNESS		7
#define ANA6707_MAX_BRIGHTNESS		2047
#define ANA6707_DEFAULT_BRIGHTNESS	1023

#define ANA6707_WRCTRLD_BCTRL		0x20
#define ANA6707_READ_BUILD_CODE		0xdb

struct ana6707 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset_gpio;
	/* keeps the multi-command sequences apart and guards the state below */
	struct mutex lock;
	/* out of sleep: commands reach the panel */
	bool prepared;
	bool display_off;
	bool pixel_off;
	bool rev_read;
};

/* DCS 0x9e and the 128-byte DSC picture parameter set, Google's pps_setting */
static const u8 ana6707_pps[] = {
	0x9e, 0x11, 0x00, 0x00, 0x89, 0x30, 0x80, 0x08, 0xa0,
	0x07, 0x30, 0x00, 0x20, 0x03, 0x98, 0x03, 0x98,
	0x02, 0x00, 0x03, 0x1a, 0x00, 0x20, 0x03, 0x87,
	0x00, 0x0c, 0x00, 0x0e, 0x03, 0x9d, 0x01, 0xda,
	0x18, 0x00, 0x10, 0xe0, 0x03, 0x0c, 0x20, 0x00,
	0x06, 0x0b, 0x0b, 0x33, 0x0e, 0x1c, 0x2a, 0x38,
	0x46, 0x54, 0x62, 0x69, 0x70, 0x77, 0x79, 0x7b,
	0x7d, 0x7e, 0x01, 0x02, 0x01, 0x00, 0x09, 0x40,
	0x09, 0xbe, 0x19, 0xfc, 0x19, 0xfa, 0x19, 0xf8,
	0x1a, 0x38, 0x1a, 0x78, 0x1a, 0xb6, 0x2a, 0xb6,
	0x2a, 0xf4, 0x2a, 0xf4, 0x4b, 0x34, 0x63, 0x74,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

static inline struct ana6707 *to_ana6707(struct drm_panel *panel)
{
	return container_of(panel, struct ana6707, panel);
}

#define ana6707_unlock_lvl2(ctx) \
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0x5a, 0x5a)
#define ana6707_lock_lvl2(ctx) \
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0xa5, 0xa5)
#define ana6707_update_key(ctx) \
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf7, 0x07)

/* Google's 60 Hz manual-mode set: auto mode, early exit and fixed TE off */
static void ana6707_write_60hz(struct mipi_dsi_multi_context *ctx)
{
	ana6707_unlock_lvl2(ctx);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xbd, 0x80);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x0e);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xbd, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
	/* changeable TE */
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb9, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x05);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xbd, 0x80);
	/* OSC */
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x62);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xbd, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x60, 0x08);
	ana6707_update_key(ctx);
	ana6707_lock_lvl2(ctx);
}

/* Google's ana6707_f10_set_voltage() for DVT1 and later panels */
static void ana6707_set_voltage(struct mipi_dsi_multi_context *ctx, bool on)
{
	ana6707_unlock_lvl2(ctx);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x0e);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf3, 0x10);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x9b);
	/* VLIN 7.3 V on, 7.9 V off */
	if (on)
		mipi_dsi_dcs_write_seq_multi(ctx, 0xf3, 0x23, 0x0e);
	else
		mipi_dsi_dcs_write_seq_multi(ctx, 0xf3, 0x23, 0x02);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x9a);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf3, 0xf6);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x16);
	/* VGH 6.7 V on, 7.4 V off */
	if (on)
		mipi_dsi_dcs_write_seq_multi(ctx, 0xf4, 0x00, 0xbb);
	else
		mipi_dsi_dcs_write_seq_multi(ctx, 0xf4, 0x30, 0x22);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x1b);
	/* VREG 6.5 V on, 5.9 V off */
	if (on)
		mipi_dsi_dcs_write_seq_multi(ctx, 0xf4, 0x14);
	else
		mipi_dsi_dcs_write_seq_multi(ctx, 0xf4, 0x0e);
	ana6707_lock_lvl2(ctx);
}

/*
 * Google's ana6707_f10_enable() after its reset, up to display on, for
 * DVT1 and later panels, at 60 Hz. Here it follows a sleep in with the
 * rails on and no reset, so it resends what the panel may have kept.
 */
static void ana6707_init(struct mipi_dsi_multi_context *ctx)
{
	mipi_dsi_dcs_exit_sleep_mode_multi(ctx);
	mipi_dsi_msleep(ctx, 10);
	ana6707_set_voltage(ctx, false);

	/* DSC decoder on, then the PPS */
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9d, 0x01);
	mipi_dsi_dcs_write_buffer_multi(ctx, ana6707_pps, sizeof(ana6707_pps));
	ana6707_update_key(ctx);

	mipi_dsi_dcs_write_seq_multi(ctx, MIPI_DCS_SET_TEAR_ON);
	ana6707_unlock_lvl2(ctx);
	/* TE2 option 3, vsync to TE2 */
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x0a);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb9, 0x7c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x0d);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb9, 0x00, 0x06, 0xe5);
	/* brightness init */
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x96);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x91, 0x81);
	ana6707_lock_lvl2(ctx);

	ana6707_write_60hz(ctx);

	mipi_dsi_dcs_write_seq_multi(ctx, MIPI_DCS_SET_COLUMN_ADDRESS,
				     0x00, 0x00, 0x07, 0x2f);
	mipi_dsi_dcs_write_seq_multi(ctx, MIPI_DCS_SET_PAGE_ADDRESS,
				     0x00, 0x00, 0x08, 0x9f);

	/* SP */
	ana6707_unlock_lvl2(ctx);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf1, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xfc, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf5, 0x08, 0x20, 0x08, 0x20, 0x08, 0x20);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x2b);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf5, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x15);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf5, 0x44, 0x44, 0x44, 0x44, 0x44);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x75);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf5, 0x44, 0x44, 0x44, 0x44, 0x04, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x52);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf5, 0x64);
	ana6707_lock_lvl2(ctx);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf1, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xfc, 0xa5, 0xa5);

	mipi_dsi_dcs_write_seq_multi(ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     ANA6707_WRCTRLD_BCTRL);
	mipi_dsi_msleep(ctx, 132);
	ana6707_set_voltage(ctx, true);
}

static int ana6707_prepare(struct drm_panel *panel)
{
	struct ana6707 *ctx = to_ana6707(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);
	ana6707_init(&dsi_ctx);
	if (dsi_ctx.accum_err)
		return dsi_ctx.accum_err;

	/* display on comes with enable */
	ctx->prepared = true;
	ctx->display_off = true;
	ctx->pixel_off = false;

	return 0;
}

static int ana6707_enable(struct drm_panel *panel)
{
	struct ana6707 *ctx = to_ana6707(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	if (!dsi_ctx.accum_err)
		ctx->display_off = false;

	return dsi_ctx.accum_err;
}

static int ana6707_disable(struct drm_panel *panel)
{
	struct ana6707 *ctx = to_ana6707(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	if (!dsi_ctx.accum_err)
		ctx->display_off = true;

	return dsi_ctx.accum_err;
}

/*
 * The rest of Google's ana6707_f10_off_cmds after display off: the rails'
 * levels down (without the level 2 key, as there), then sleep in.
 */
static int ana6707_unprepare(struct drm_panel *panel)
{
	struct ana6707 *ctx = to_ana6707(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x0e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf3, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x9b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf3, 0x23, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x9a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf3, 0xf6);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf4, 0x30, 0x22);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x1b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf4, 0x0e);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	if (dsi_ctx.accum_err)
		return dsi_ctx.accum_err;

	/* only prepare() brings it back */
	ctx->prepared = false;

	return 0;
}

#define ANA6707_MODE(hz, flags) {					\
	.clock = 1840 * 2250 * (hz) / 1000,				\
	.hdisplay = 1840,						\
	.hsync_start = 1840,						\
	.hsync_end = 1840,						\
	.htotal = 1840,							\
	.vdisplay = 2208,						\
	.vsync_start = 2208 + 7,					\
	.vsync_end = 2208 + 14,						\
	.vtotal = 2250,							\
	.width_mm = 123,						\
	.height_mm = 148,						\
	.type = DRM_MODE_TYPE_DRIVER | (flags),				\
}

/* 1840x2208 at the bootloader's 60 Hz */
static const struct drm_display_mode ana6707_modes[] = {
	ANA6707_MODE(60, DRM_MODE_TYPE_PREFERRED),
};

static int ana6707_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(ana6707_modes); i++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, &ana6707_modes[i]);
		if (!mode)
			return i;
		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}
	connector->display_info.width_mm = ana6707_modes[0].width_mm;
	connector->display_info.height_mm = ana6707_modes[0].height_mm;

	return i;
}

static const struct drm_panel_funcs ana6707_panel_funcs = {
	.prepare = ana6707_prepare,
	.enable = ana6707_enable,
	.disable = ana6707_disable,
	.unprepare = ana6707_unprepare,
	.get_modes = ana6707_get_modes,
};

/*
 * Logged once read. Google's ana6707_f10_get_panel_rev() decodes it:
 * 0x10 is DVT1 and 0x11 PVT, the revisions the sequences here are for.
 */
static void ana6707_read_rev_locked(struct ana6707 *ctx)
{
	u8 build;
	int ret;

	if (ctx->rev_read)
		return;
	ret = mipi_dsi_dcs_read(ctx->dsi, ANA6707_READ_BUILD_CODE, &build, 1);
	if (ret != 1) {
		dev_warn_ratelimited(&ctx->dsi->dev, "build code read failed: %d\n", ret);
		return;
	}
	ctx->rev_read = true;
	dev_info(&ctx->dsi->dev, "build code 0x%02x, revision 0x%02x\n", build,
		 ((build & 0xe0) >> 3) | ((build & 0x0c) >> 2));
}

/*
 * Brightness 0 turns all pixels off (0x22) instead of writing DBV 0, as
 * the vendor driver does; the next non-zero level turns them back on
 * (0x13). A blanked backlight (bl_power) turns the display off, which
 * keeps the panel out of sleep with its registers intact.
 */
static int ana6707_bl_update_locked(struct backlight_device *bl)
{
	struct ana6707 *ctx = bl_get_data(bl);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u16 brightness = backlight_get_brightness(bl);

	/* asleep: keep the new state, enable() applies it */
	if (!ctx->prepared)
		return 0;

	ana6707_read_rev_locked(ctx);

	if (backlight_is_blank(bl)) {
		if (!ctx->display_off) {
			mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
			if (!dsi_ctx.accum_err)
				ctx->display_off = true;
		}
		return dsi_ctx.accum_err;
	}

	if (ctx->display_off) {
		mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
		if (dsi_ctx.accum_err)
			return dsi_ctx.accum_err;
		ctx->display_off = false;
	}

	if (!brightness) {
		if (!ctx->pixel_off) {
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x22);
			if (!dsi_ctx.accum_err)
				ctx->pixel_off = true;
		}
		return dsi_ctx.accum_err;
	}

	if (ctx->pixel_off) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_ENTER_NORMAL_MODE);
		if (dsi_ctx.accum_err)
			return dsi_ctx.accum_err;
		ctx->pixel_off = false;
	}

	brightness = max_t(u16, brightness, ANA6707_MIN_BRIGHTNESS);
	return mipi_dsi_dcs_set_display_brightness_large(ctx->dsi, brightness);
}

static int ana6707_bl_update_status(struct backlight_device *bl)
{
	struct ana6707 *ctx = bl_get_data(bl);

	guard(mutex)(&ctx->lock);
	return ana6707_bl_update_locked(bl);
}

static const struct backlight_ops ana6707_bl_ops = {
	.update_status = ana6707_bl_update_status,
};

static int ana6707_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = ANA6707_DEFAULT_BRIGHTNESS,
		.max_brightness = ANA6707_MAX_BRIGHTNESS,
		.scale = BACKLIGHT_SCALE_NON_LINEAR,
	};
	struct backlight_device *bl;
	struct ana6707 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct ana6707, panel,
				   &ana6707_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_mutex_init(dev, &ctx->lock);
	if (ret)
		return ret;

	/* driving the line here would reset a running panel */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset-gpios\n");

	ret = gpiod_get_value_cansleep(ctx->reset_gpio);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to read reset-gpios\n");
	/* no cold init yet: a panel in reset stays dark */
	if (ret)
		return dev_err_probe(dev, -ENODEV,
				     "panel held in reset: not set up by the bootloader\n");

	ctx->prepared = true;
	ctx->panel.prepared = true;
	ctx->panel.enabled = true;

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;

	ctx->panel.prepare_prev_first = true;

	bl = devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
					    &ana6707_bl_ops, &props);
	if (IS_ERR(bl))
		return dev_err_probe(dev, PTR_ERR(bl),
				     "failed to register backlight\n");
	ctx->panel.backlight = bl;

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");
	}

	dev_info(dev, "taken over from the bootloader\n");

	return 0;
}

static void ana6707_remove(struct mipi_dsi_device *dsi)
{
	struct ana6707 *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id ana6707_of_match[] = {
	{ .compatible = "samsung,ana6707-f10" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ana6707_of_match);

static struct mipi_dsi_driver ana6707_driver = {
	.probe = ana6707_probe,
	.remove = ana6707_remove,
	.driver = {
		.name = "panel-samsung-ana6707",
		.of_match_table = ana6707_of_match,
	},
};
module_mipi_dsi_driver(ana6707_driver);

MODULE_DESCRIPTION("DRM driver for the Samsung ANA6707 DSI command-mode panel");
MODULE_LICENSE("GPL");
