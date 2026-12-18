// SPDX-License-Identifier: GPL-2.0-only
/*
 * Ilitek ILI9882N MIPI-DSI TFT-LCD panel driver (e.g. TXD HDP 720x1600 on Realme Narzo 30A).
 *
 * Includes integrated MIPI DCS 0x51 12-bit backlight control used on
 * MT65XX_LED_MODE_CUST_LCM panels without an external BL/PWM IC.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#define ILI9882N_DCS_SWITCH_PAGE	0xff
#define ili9882n_switch_page(ctx, page) \
	mipi_dsi_dcs_write_seq_multi(ctx, ILI9882N_DCS_SWITCH_PAGE, 0x98, 0x82, (page))

struct ili9882n_reg {
	u8 reg;
	u8 val;
};

struct ili9882n_panel_desc {
	const struct drm_display_mode *mode;
	unsigned int lanes;
	enum mipi_dsi_pixel_format format;
	unsigned long mode_flags;
	u16 max_brightness;
	u16 default_brightness;
	int (*init)(struct mipi_dsi_device *dsi);
};

struct ili9882n_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	const struct ili9882n_panel_desc *desc;

	struct regulator *vddi;
	struct regulator *avdd;
	struct regulator *avee;
	struct gpio_desc *reset_gpio;

	struct mutex lock;
	bool prepared;
	u16 last_bl;
};

static inline struct ili9882n_panel *to_ili9882n_panel(struct drm_panel *panel)
{
	return container_of(panel, struct ili9882n_panel, panel);
}

static void ili9882n_write_table_multi(struct mipi_dsi_multi_context *ctx,
				       const struct ili9882n_reg *regs,
				       size_t count)
{
	size_t i;

	for (i = 0; i < count; i++) {
		u8 buf[2] = { regs[i].reg, regs[i].val };

		mipi_dsi_dcs_write_buffer_multi(ctx, buf, sizeof(buf));
	}
}

/* Verified byte-for-byte against stock RMX3171 boot.img and lk.img (205-entry table). */
static const struct ili9882n_reg txd_ili9882n_page01[] = {
	{ 0x00, 0x4a }, { 0x01, 0x33 }, { 0x02, 0x35 }, { 0x03, 0x00 },
	{ 0x08, 0x86 }, { 0x09, 0x01 }, { 0x0a, 0x73 }, { 0x0b, 0x00 },
	{ 0x0c, 0x35 }, { 0x0d, 0x35 }, { 0x0e, 0x00 }, { 0x0f, 0x00 },
	{ 0x28, 0x53 }, { 0x29, 0x86 }, { 0x2a, 0x53 }, { 0x2b, 0x86 },
	{ 0xf0, 0x4f },
	{ 0x31, 0x07 }, { 0x32, 0x00 }, { 0x33, 0x23 }, { 0x34, 0x02 },
	{ 0x35, 0x09 }, { 0x36, 0x0b }, { 0x37, 0x01 }, { 0x38, 0x22 },
	{ 0x39, 0x15 }, { 0x3a, 0x17 }, { 0x3b, 0x11 }, { 0x3c, 0x13 },
	{ 0x3d, 0x07 }, { 0x3e, 0x07 }, { 0x3f, 0x07 }, { 0x40, 0x07 },
	{ 0x41, 0x07 }, { 0x42, 0x07 }, { 0x43, 0x07 }, { 0x44, 0x07 },
	{ 0x45, 0x07 }, { 0x46, 0x07 }, { 0x47, 0x07 },
	{ 0x48, 0x00 }, { 0x49, 0x23 }, { 0x4a, 0x02 }, { 0x4b, 0x08 },
	{ 0x4c, 0x0a }, { 0x4d, 0x01 }, { 0x4e, 0x22 }, { 0x4f, 0x14 },
	{ 0x50, 0x16 }, { 0x51, 0x10 }, { 0x52, 0x12 },
	{ 0x53, 0x07 }, { 0x54, 0x07 }, { 0x55, 0x07 }, { 0x56, 0x07 },
	{ 0x57, 0x07 }, { 0x58, 0x07 }, { 0x59, 0x07 }, { 0x5a, 0x07 },
	{ 0x5b, 0x07 }, { 0x5c, 0x07 },
	{ 0x61, 0x07 }, { 0x62, 0x00 }, { 0x63, 0x23 }, { 0x64, 0x02 },
	{ 0x65, 0x0a }, { 0x66, 0x08 }, { 0x67, 0x01 }, { 0x68, 0x22 },
	{ 0x69, 0x12 }, { 0x6a, 0x10 }, { 0x6b, 0x16 }, { 0x6c, 0x14 },
	{ 0x6d, 0x07 }, { 0x6e, 0x07 }, { 0x6f, 0x07 }, { 0x70, 0x07 },
	{ 0x71, 0x07 }, { 0x72, 0x07 }, { 0x73, 0x07 }, { 0x74, 0x07 },
	{ 0x75, 0x07 }, { 0x76, 0x07 }, { 0x77, 0x07 },
	{ 0x78, 0x00 }, { 0x79, 0x23 }, { 0x7a, 0x02 }, { 0x7b, 0x0b },
	{ 0x7c, 0x09 }, { 0x7d, 0x01 }, { 0x7e, 0x22 }, { 0x7f, 0x13 },
	{ 0x80, 0x11 }, { 0x81, 0x17 }, { 0x82, 0x15 },
	{ 0x83, 0x07 }, { 0x84, 0x07 }, { 0x85, 0x07 }, { 0x86, 0x07 },
	{ 0x87, 0x07 }, { 0x88, 0x07 }, { 0x89, 0x07 }, { 0x8a, 0x07 },
	{ 0x8b, 0x07 }, { 0x8c, 0x07 },
	{ 0xb9, 0x10 }, { 0xd0, 0x01 }, { 0xd1, 0x00 }, { 0xe2, 0x00 },
	{ 0xe6, 0x22 }, { 0xe7, 0x54 }, { 0xb0, 0x33 }, { 0xb1, 0x33 },
	{ 0xb2, 0x00 }, { 0xe7, 0x54 },
};

static const struct ili9882n_reg txd_ili9882n_page02[] = {
	{ 0xf1, 0x1c }, { 0x4b, 0x5a }, { 0x50, 0xca }, { 0x51, 0x00 },
	{ 0x06, 0x8f }, { 0x0b, 0xa0 }, { 0x0c, 0x00 }, { 0x0d, 0x14 },
	{ 0x0e, 0xe6 }, { 0x4e, 0x11 }, { 0x40, 0x54 },
};

static const struct ili9882n_reg txd_ili9882n_page03[] = {
	{ 0x80, 0x35 }, { 0x81, 0x35 }, { 0x82, 0x35 }, { 0x83, 0x20 },
	{ 0x84, 0x00 }, { 0x85, 0x40 }, { 0x86, 0x10 }, { 0x87, 0x10 },
	{ 0xaf, 0x18 }, { 0x88, 0xcc }, { 0x89, 0xed }, { 0x8a, 0xe5 },
	{ 0x8b, 0xe5 }, { 0x8c, 0x9b }, { 0x8d, 0xba }, { 0x8e, 0x99 },
	{ 0x8f, 0xa7 }, { 0x90, 0xb2 }, { 0x91, 0xb2 }, { 0x92, 0xd5 },
	{ 0x93, 0xe6 }, { 0x94, 0xf6 }, { 0x95, 0xf6 }, { 0x96, 0x70 },
	{ 0x97, 0xad }, { 0x98, 0x93 }, { 0x99, 0xa0 }, { 0x9a, 0xa3 },
	{ 0x9b, 0xa3 }, { 0x9c, 0xcd }, { 0x9d, 0xdd }, { 0x9e, 0xee },
	{ 0x9f, 0xee }, { 0xac, 0xfa }, { 0xad, 0xe0 }, { 0xae, 0xd3 },
};

static const struct ili9882n_reg txd_ili9882n_page05[] = {
	{ 0x03, 0x00 }, { 0x04, 0xf5 }, { 0x63, 0x9c }, { 0x64, 0x9c },
	{ 0x68, 0x65 }, { 0x69, 0x6b }, { 0x6a, 0xc9 }, { 0x6b, 0xbb },
	{ 0x85, 0x37 },
};

static const struct ili9882n_reg txd_ili9882n_page06[] = {
	{ 0xd9, 0x10 }, { 0xc0, 0x40 }, { 0xc1, 0x16 }, { 0x06, 0xa4 },
};

static const struct ili9882n_reg txd_ili9882n_page0b[] = {
	{ 0x9a, 0x44 }, { 0x9b, 0x81 }, { 0x9c, 0x03 }, { 0x9d, 0x03 },
	{ 0x9e, 0x70 }, { 0x9f, 0x70 }, { 0xab, 0xe0 },
};

static const struct ili9882n_reg txd_ili9882n_page0e[] = {
	{ 0x11, 0x10 }, { 0x13, 0x10 }, { 0x00, 0xa0 },
};

static int txd_ili9882n_init(struct mipi_dsi_device *dsi)
{
	struct mipi_dsi_multi_context ctx = { .dsi = dsi };

	ili9882n_switch_page(&ctx, 0x01);
	ili9882n_write_table_multi(&ctx, txd_ili9882n_page01,
				   ARRAY_SIZE(txd_ili9882n_page01));

	ili9882n_switch_page(&ctx, 0x02);
	ili9882n_write_table_multi(&ctx, txd_ili9882n_page02,
				   ARRAY_SIZE(txd_ili9882n_page02));

	ili9882n_switch_page(&ctx, 0x03);
	ili9882n_write_table_multi(&ctx, txd_ili9882n_page03,
				   ARRAY_SIZE(txd_ili9882n_page03));

	ili9882n_switch_page(&ctx, 0x05);
	ili9882n_write_table_multi(&ctx, txd_ili9882n_page05,
				   ARRAY_SIZE(txd_ili9882n_page05));

	ili9882n_switch_page(&ctx, 0x06);
	ili9882n_write_table_multi(&ctx, txd_ili9882n_page06,
				   ARRAY_SIZE(txd_ili9882n_page06));

	ili9882n_switch_page(&ctx, 0x08);
	mipi_dsi_dcs_write_seq_multi(&ctx, 0xe0,
				     0x00, 0x24, 0x4f, 0x74, 0xa6, 0x50, 0xd3,
				     0xf9, 0x26, 0x4c, 0x95, 0x8b, 0xbf, 0xef,
				     0x1f, 0xaa, 0x51, 0x8c, 0xb1, 0xdf, 0xff,
				     0x05, 0x36, 0x72, 0xa4, 0x03, 0xec);
	mipi_dsi_dcs_write_seq_multi(&ctx, 0xe1,
				     0x00, 0x24, 0x4f, 0x74, 0xa6, 0x50, 0xd3,
				     0xf9, 0x26, 0x4c, 0x95, 0x8b, 0xbf, 0xef,
				     0x1f, 0xaa, 0x51, 0x8c, 0xb1, 0xdf, 0xff,
				     0x05, 0x36, 0x72, 0xa4, 0x03, 0xec);

	ili9882n_switch_page(&ctx, 0x0b);
	ili9882n_write_table_multi(&ctx, txd_ili9882n_page0b,
				   ARRAY_SIZE(txd_ili9882n_page0b));

	ili9882n_switch_page(&ctx, 0x0e);
	ili9882n_write_table_multi(&ctx, txd_ili9882n_page0e,
				   ARRAY_SIZE(txd_ili9882n_page0e));

	ili9882n_switch_page(&ctx, 0x00);
	mipi_dsi_dcs_write_seq_multi(&ctx, 0x68, 0x04, 0x01);
	mipi_dsi_dcs_write_seq_multi(&ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
				     0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x24);
	mipi_dsi_dcs_set_tear_on_multi(&ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);

	mipi_dsi_dcs_exit_sleep_mode_multi(&ctx);
	mipi_dsi_msleep(&ctx, 120);

	mipi_dsi_dcs_set_display_on_multi(&ctx);
	mipi_dsi_msleep(&ctx, 20);

	return ctx.accum_err;
}

static int ili9882n_prepare(struct drm_panel *panel)
{
	struct ili9882n_panel *ctx = to_ili9882n_panel(panel);
	int ret;

	ret = regulator_enable(ctx->vddi);
	if (ret < 0)
		return ret;

	ret = regulator_enable(ctx->avdd);
	if (ret < 0)
		goto err_disable_vddi;
	usleep_range(3000, 4000);

	ret = regulator_enable(ctx->avee);
	if (ret < 0)
		goto err_disable_avdd;
	usleep_range(5000, 6000);

	/* Stock lcm_init reset sequence: LOW -> 2ms -> HIGH -> 10ms */
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);

	ret = ctx->desc->init(ctx->dsi);
	if (ret < 0) {
		dev_err(panel->dev, "failed to initialise panel: %d\n", ret);
		goto err_power_off;
	}

	mutex_lock(&ctx->lock);
	ctx->prepared = true;
	ctx->last_bl = 0;
	mutex_unlock(&ctx->lock);

	return 0;

err_power_off:
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_disable(ctx->avee);
	usleep_range(2000, 3000);
err_disable_avdd:
	regulator_disable(ctx->avdd);
err_disable_vddi:
	regulator_disable(ctx->vddi);
	return ret;
}

static int ili9882n_unprepare(struct drm_panel *panel)
{
	struct ili9882n_panel *ctx = to_ili9882n_panel(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mutex_lock(&ctx->lock);
	ctx->prepared = false;
	ctx->last_bl = 0;
	mutex_unlock(&ctx->lock);

	ili9882n_switch_page(&dsi_ctx, 0x00);
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_disable(ctx->avee);
	usleep_range(2000, 3000);
	regulator_disable(ctx->avdd);
	regulator_disable(ctx->vddi);

	return 0;
}

static int ili9882n_get_modes(struct drm_panel *panel,
			      struct drm_connector *connector)
{
	struct ili9882n_panel *ctx = to_ili9882n_panel(panel);

	return drm_connector_helper_get_modes_fixed(connector, ctx->desc->mode);
}

static const struct drm_panel_funcs ili9882n_panel_funcs = {
	.prepare = ili9882n_prepare,
	.unprepare = ili9882n_unprepare,
	.get_modes = ili9882n_get_modes,
};

static int ili9882n_bl_update_status(struct backlight_device *bl)
{
	struct ili9882n_panel *ctx = bl_get_data(bl);
	u16 level = backlight_get_brightness(bl) & 0x0fff;
	int ret;

	mutex_lock(&ctx->lock);
	if (!ctx->prepared) {
		mutex_unlock(&ctx->lock);
		return 0;
	}

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ret = mipi_dsi_dcs_set_display_brightness_large(ctx->dsi, level);
	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	if (!ret && level > 0 && ctx->last_bl == 0)
		usleep_range(16000, 17000);
	if (!ret)
		ctx->last_bl = level;
	mutex_unlock(&ctx->lock);

	return ret;
}

static const struct backlight_ops ili9882n_bl_ops = {
	.update_status = ili9882n_bl_update_status,
};

static struct backlight_device *
ili9882n_create_backlight(struct ili9882n_panel *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = ctx->desc->default_brightness,
		.max_brightness = ctx->desc->max_brightness,
	};

	return devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
					      &ili9882n_bl_ops, &props);
}

/*
 * Stock lcm_get_params reports hsa=8, hbp=26, hfp=24 at 733 Mbps on 3 lanes.
 * mtk_dsi's per-line LP timing subtracts data_phy_cycles_byte (~131 B, ~44 px)
 * from HFP_WC + HBP_WC, so horizontal porches are padded accordingly to keep
 * exact 733 Mbps (clock = 91625 kHz) and ~60.0 Hz refresh.
 */
static const struct drm_display_mode txd_ili9882n_mode = {
	.clock = 91625,

	.hdisplay = 720,
	.hsync_start = 720 + 46,
	.hsync_end = 720 + 46 + 8,
	.htotal = 720 + 46 + 8 + 48,

	.vdisplay = 1600,
	.vsync_start = 1600 + 240,
	.vsync_end = 1600 + 240 + 2,
	.vtotal = 1600 + 240 + 2 + 16,

	.width_mm = 67,
	.height_mm = 150,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static const struct ili9882n_panel_desc txd_ili9882n_desc = {
	.mode = &txd_ili9882n_mode,
	.lanes = 3,
	.format = MIPI_DSI_FMT_RGB888,
	.mode_flags = MIPI_DSI_MODE_VIDEO |
		      MIPI_DSI_MODE_VIDEO_SYNC_PULSE |
		      MIPI_DSI_CLOCK_NON_CONTINUOUS,
	.max_brightness = 4095,
	.default_brightness = 2048,
	.init = txd_ili9882n_init,
};

static int ili9882n_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct ili9882n_panel_desc *desc;
	struct ili9882n_panel *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct ili9882n_panel, panel,
				   &ili9882n_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	desc = of_device_get_match_data(dev);
	if (!desc)
		return -ENODEV;

	ctx->desc = desc;
	ctx->dsi = dsi;
	mutex_init(&ctx->lock);
	mipi_dsi_set_drvdata(dsi, ctx);

	ctx->vddi = devm_regulator_get(dev, "vddi");
	if (IS_ERR(ctx->vddi))
		return dev_err_probe(dev, PTR_ERR(ctx->vddi),
				     "failed to get vddi regulator\n");

	ctx->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(ctx->avdd))
		return dev_err_probe(dev, PTR_ERR(ctx->avdd),
				     "failed to get avdd regulator\n");

	ctx->avee = devm_regulator_get(dev, "avee");
	if (IS_ERR(ctx->avee))
		return dev_err_probe(dev, PTR_ERR(ctx->avee),
				     "failed to get avee regulator\n");

	/* Keep bootloader state intact until DRM prepare() re-initialises the panel. */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset gpio\n");

	dsi->lanes = desc->lanes;
	dsi->format = desc->format;
	dsi->mode_flags = desc->mode_flags | MIPI_DSI_MODE_LPM;

	ctx->panel.prepare_prev_first = true;

	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		return ret;

	if (!ctx->panel.backlight) {
		ctx->panel.backlight = ili9882n_create_backlight(ctx);
		if (IS_ERR(ctx->panel.backlight))
			return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
					     "failed to create backlight\n");
	}

	ret = devm_drm_panel_add(dev, &ctx->panel);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to add panel\n");

	return devm_mipi_dsi_attach(dev, dsi);
}

static const struct of_device_id ili9882n_of_match[] = {
	{ .compatible = "txd,ili9882n", .data = &txd_ili9882n_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, ili9882n_of_match);

static struct mipi_dsi_driver ili9882n_dsi_driver = {
	.probe = ili9882n_probe,
	.driver = {
		.name = "panel-ilitek-ili9882n",
		.of_match_table = ili9882n_of_match,
	},
};
module_mipi_dsi_driver(ili9882n_dsi_driver);

MODULE_AUTHOR("Realme Narzo 30A Mainline Port");
MODULE_DESCRIPTION("Ilitek ILI9882N MIPI-DSI LCD panel driver");
MODULE_LICENSE("GPL");
