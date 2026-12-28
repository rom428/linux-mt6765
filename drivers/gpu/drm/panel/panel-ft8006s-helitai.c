// SPDX-License-Identifier: GPL-2.0
/* FT8006S AC, BOE + Helitai (Redmi 9A). Sequence from the vendor LCM driver. */
#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

struct ft8006s {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset;
	struct regulator_bulk_data supplies[2];
	bool powered;
};

#define to_ft8006s(p) container_of(p, struct ft8006s, panel)
#define dcs(dsi, ...) do {						\
	static const u8 d[] = { __VA_ARGS__ };				\
	ssize_t r = mipi_dsi_dcs_write_buffer(dsi, d, sizeof(d));	\
	if (r < 0) {							\
		dev_err(&(dsi)->dev, "cmd 0x%02x failed: %zd\n", d[0], r); \
		return r;						\
	}								\
} while (0)

static int ft8006s_prepare(struct drm_panel *panel)
{
	struct ft8006s *ctx = to_ft8006s(panel);
	struct mipi_dsi_device *dsi = ctx->dsi;
	int ret;

	gpiod_set_value_cansleep(ctx->reset, 1);	/* assert */
	msleep(5);
	if (!ctx->powered) {
		ret = regulator_bulk_enable(2, ctx->supplies);
		if (ret)
			return ret;
		ctx->powered = true;
	}
	msleep(6);
	gpiod_set_value_cansleep(ctx->reset, 0);
	msleep(35);

	dcs(dsi, 0x41, 0x5a, 0x19);
	dcs(dsi, 0xa0, 0x00, 0x00, 0x46, 0x00);
	dcs(dsi, 0x41, 0x5a, 0x24);
	dcs(dsi, 0x42, 0x24);
	dcs(dsi, 0x8d, 0x5a);
	dcs(dsi, 0x41, 0x5a, 0x2f);
	dcs(dsi, 0x19, 0x01);
	dcs(dsi, 0x4c, 0x03);
	dcs(dsi, 0x11);
	msleep(120);
	dcs(dsi, 0x29);
	dcs(dsi, 0x51, 0x70, 0x00);	/* medium brightness */
	dcs(dsi, 0x53, 0x2c);
	dcs(dsi, 0x55, 0x00);
	msleep(10);
	return 0;
}

/* Keep bias and reset up: the touch controller lives in the same chip. */
static int ft8006s_unprepare(struct drm_panel *panel)
{
	struct mipi_dsi_device *dsi = to_ft8006s(panel)->dsi;

	mipi_dsi_dcs_set_display_off(dsi);
	mipi_dsi_dcs_enter_sleep_mode(dsi);
	msleep(120);
	return 0;
}

static const struct drm_display_mode ft8006s_mode = {
	.clock = 87940,
	.hdisplay = 720,
	.hsync_start = 720 + 48,
	.hsync_end = 720 + 48 + 16,
	.htotal = 720 + 48 + 16 + 45,
	.vdisplay = 1600,
	.vsync_start = 1600 + 115,
	.vsync_end = 1600 + 115 + 8,
	.vtotal = 1600 + 115 + 8 + 45,
	.width_mm = 68,
	.height_mm = 151,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int ft8006s_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	struct drm_display_mode *mode = drm_mode_duplicate(connector->dev, &ft8006s_mode);

	if (!mode)
		return -ENOMEM;
	drm_mode_set_name(mode);
	connector->display_info.width_mm = mode->width_mm;
	connector->display_info.height_mm = mode->height_mm;
	drm_mode_probed_add(connector, mode);
	return 1;
}

static const struct drm_panel_funcs ft8006s_funcs = {
	.prepare = ft8006s_prepare,
	.unprepare = ft8006s_unprepare,
	.get_modes = ft8006s_get_modes,
};

static int ft8006s_bl_update(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	unsigned int v = (backlight_get_brightness(bl) * 72 / 100) << 1;
	u8 d[] = { 0x51, v >> 4, v & 0x0e };
	ssize_t r = mipi_dsi_dcs_write_buffer(dsi, d, sizeof(d));

	return r < 0 ? r : 0;
}

static const struct backlight_ops ft8006s_bl_ops = {
	.update_status = ft8006s_bl_update,
};

static int ft8006s_probe(struct mipi_dsi_device *dsi)
{
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW, .brightness = 1200, .max_brightness = 2047,
	};
	struct device *dev = &dsi->dev;
	struct ft8006s *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct ft8006s, panel, &ft8006s_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);
	ctx->dsi = dsi;
	ctx->supplies[0].supply = "vsp";
	ctx->supplies[1].supply = "vsn";
	ret = devm_regulator_bulk_get(dev, 2, ctx->supplies);
	if (ret)
		return ret;
	ctx->reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset))
		return dev_err_probe(dev, PTR_ERR(ctx->reset), "no reset gpio\n");
	gpiod_direction_output(ctx->reset, 0);
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE |
			  MIPI_DSI_MODE_LPM;
	ctx->panel.prepare_prev_first = true;
	ctx->panel.backlight = devm_backlight_device_register(dev, "ft8006s", dev,
						dsi, &ft8006s_bl_ops, &props);
	if (IS_ERR(ctx->panel.backlight))
		return PTR_ERR(ctx->panel.backlight);

	drm_panel_add(&ctx->panel);
	ret = mipi_dsi_attach(dsi);
	if (ret)
		drm_panel_remove(&ctx->panel);
	return ret;
}

static void ft8006s_remove(struct mipi_dsi_device *dsi)
{
	struct ft8006s *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id ft8006s_of_match[] = {
	{ .compatible = "helitai,ft8006s-ac" },
	{ }
};
MODULE_DEVICE_TABLE(of, ft8006s_of_match);

static struct mipi_dsi_driver ft8006s_driver = {
	.probe = ft8006s_probe,
	.remove = ft8006s_remove,
	.driver = { .name = "panel-ft8006s-helitai", .of_match_table = ft8006s_of_match },
};
module_mipi_dsi_driver(ft8006s_driver);

MODULE_DESCRIPTION("FT8006S Helitai DSI panel");
MODULE_LICENSE("GPL");
