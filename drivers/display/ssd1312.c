/*
 * SSD1312 OLED display driver (I2C) for 64x128 portrait panels, e.g. the GME64128-02 module.
 *
 * Derived from Zephyr's drivers/display/ssd1306.c (Copyright (c) 2018 PHYTEC Messtechnik GmbH),
 * licensed under Apache-2.0. Written for ZMK v0.3.0 (Zephyr 3.5).
 *
 * Why a separate driver: the SSD1312 is a 128 segment x 64 common controller and differs from the
 * SSD1306 that Zephyr's driver assumes:
 *  - The charge pump is enabled with 8Dh followed by 12h / 52h / 72h / 92h. Zephyr sends 14h, which is
 *    not a valid SSD1312 code, so the pump never starts.
 *  - The reset state selects an EXTERNAL current reference (IREF). Modules with no IREF resistor need
 *    the internal one selected with ADh 50h.
 *  - A portrait 64x128 panel is the 128x64 matrix turned on its side. This driver presents a 64 wide
 *    by 128 high display to LVGL and transposes it into the controller's RAM itself.
 *
 * Geometry: logical x (0..63) runs along the COMMON (row) direction, logical y (0..127) runs along the
 * SEGMENT (column) direction. CONFIG_SSD1312_FLIP_X / FLIP_Y mirror them if the picture is reversed.
 */

#define DT_DRV_COMPAT solomon_ssd1312

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(ssd1312, CONFIG_DISPLAY_LOG_LEVEL);

#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/display.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>

/* I2C control bytes */
#define SSD1312_CONTROL_ALL_BYTES_CMD  0x00
#define SSD1312_CONTROL_ALL_BYTES_DATA 0x40

/* Commands (SSD1312 datasheet Rev 1.0, command table) */
#define SSD1312_SET_CONTRAST         0x81
#define SSD1312_ENTIRE_DISPLAY_FOLLOWS_RAM 0xA4
#define SSD1312_SET_NORMAL_DISPLAY   0xA6
#define SSD1312_SET_REVERSE_DISPLAY  0xA7
#define SSD1312_DISPLAY_OFF          0xAE
#define SSD1312_DISPLAY_ON           0xAF
#define SSD1312_SET_MEM_ADDR_MODE    0x20
#define SSD1312_MEM_ADDR_PAGE        0x02
#define SSD1312_SET_PAGE_START       0xB0
#define SSD1312_SET_LOW_COL          0x00
#define SSD1312_SET_HIGH_COL         0x10
#define SSD1312_SET_START_LINE       0x40
#define SSD1312_SET_SEG_NORMAL       0xA0
#define SSD1312_SET_MULTIPLEX        0xA8
#define SSD1312_SET_COM_NORMAL       0xC0
#define SSD1312_SET_DISPLAY_OFFSET   0xD3
#define SSD1312_SET_CLOCK            0xD5
#define SSD1312_SET_PRECHARGE        0xD9
#define SSD1312_SET_VCOMH            0xDB
#define SSD1312_SET_IREF             0xAD
#define SSD1312_IREF_INTERNAL        0x50
#define SSD1312_SET_CHARGE_PUMP      0x8D
#define SSD1312_CHARGE_PUMP_OFF      0x10

/* Controller RAM: 128 columns (segments) x 8 pages (64 commons) */
#define SSD1312_COLS  128
#define SSD1312_ROWS  64
#define SSD1312_PAGES (SSD1312_ROWS / 8)

/* Logical (LVGL) size of the portrait panel */
#define SSD1312_WIDTH  SSD1312_ROWS
#define SSD1312_HEIGHT SSD1312_COLS

struct ssd1312_config {
	struct i2c_dt_spec bus;
	struct gpio_dt_spec reset;
	uint16_t width;
	uint16_t height;
	bool color_inversion;
	int ready_time_ms;
};

struct ssd1312_data {
	/* Shadow copy of the controller RAM, [page][column]. */
	uint8_t fb[SSD1312_PAGES][SSD1312_COLS];
};

static int ssd1312_write_bus(const struct device *dev, uint8_t *buf, size_t len, bool command)
{
	const struct ssd1312_config *config = dev->config;

	return i2c_burst_write_dt(&config->bus,
				  command ? SSD1312_CONTROL_ALL_BYTES_CMD
					  : SSD1312_CONTROL_ALL_BYTES_DATA,
				  buf, len);
}

static int ssd1312_resume(const struct device *dev)
{
	uint8_t cmd[] = {SSD1312_DISPLAY_ON};

	return ssd1312_write_bus(dev, cmd, sizeof(cmd), true);
}

static int ssd1312_suspend(const struct device *dev)
{
	uint8_t cmd[] = {SSD1312_DISPLAY_OFF};

	return ssd1312_write_bus(dev, cmd, sizeof(cmd), true);
}

static int ssd1312_set_contrast(const struct device *dev, const uint8_t contrast)
{
	uint8_t cmd[] = {SSD1312_SET_CONTRAST, contrast};

	return ssd1312_write_bus(dev, cmd, sizeof(cmd), true);
}

/* Map a logical x (0..63) to a controller row (0..63). */
static inline uint16_t ssd1312_row(uint16_t lx)
{
	return IS_ENABLED(CONFIG_SSD1312_FLIP_X) ? (SSD1312_ROWS - 1 - lx) : lx;
}

/* Map a logical y (0..127) to a controller column (0..127). */
static inline uint16_t ssd1312_col(uint16_t ly)
{
	return IS_ENABLED(CONFIG_SSD1312_FLIP_Y) ? (SSD1312_COLS - 1 - ly) : ly;
}

static inline void ssd1312_set_px(struct ssd1312_data *data, uint16_t lx, uint16_t ly, bool on)
{
	uint16_t row = ssd1312_row(lx);
	uint16_t col = ssd1312_col(ly);
	uint8_t mask = BIT(row & 7);

	if (on) {
		data->fb[row >> 3][col] |= mask;
	} else {
		data->fb[row >> 3][col] &= (uint8_t)~mask;
	}
}

#if CONFIG_SSD1312_TEST_PATTERN
/* Known picture, drawn in logical (portrait) coordinates through the same mapping as LVGL's output:
 * border, rulers (long tick every 32, medium every 16, short every 8), a filled 10x10 square at the
 * top right, a 4x4 square at the bottom left, a diagonal from the top left, and a letter F, scaled
 * by 3, at the top left. If the controller maps the screen as assumed, the F reads upright.
 */
static const char test_glyph_f[7][6] = {"XXXXX", "X....", "XXXX.", "X....", "X....", "X....", "X...."};

static void ssd1312_draw_test_pattern(struct ssd1312_data *data)
{
	memset(data->fb, 0, sizeof(data->fb));

	for (uint16_t x = 0; x < SSD1312_WIDTH; x++) {
		ssd1312_set_px(data, x, 0, true);
		ssd1312_set_px(data, x, SSD1312_HEIGHT - 1, true);
	}
	for (uint16_t y = 0; y < SSD1312_HEIGHT; y++) {
		ssd1312_set_px(data, 0, y, true);
		ssd1312_set_px(data, SSD1312_WIDTH - 1, y, true);
	}
	/* ruler down the left edge */
	for (uint16_t y = 0; y < SSD1312_HEIGHT; y += 8) {
		uint16_t len = (y % 32 == 0) ? 10 : (y % 16 == 0) ? 6 : 3;

		for (uint16_t t = 1; t <= len; t++) {
			ssd1312_set_px(data, t, y, true);
		}
	}
	/* ruler along the top edge */
	for (uint16_t x = 0; x < SSD1312_WIDTH; x += 8) {
		uint16_t len = (x % 32 == 0) ? 10 : (x % 16 == 0) ? 6 : 3;

		for (uint16_t t = 1; t <= len; t++) {
			ssd1312_set_px(data, x, t, true);
		}
	}
	/* filled 10x10 square at the top right */
	for (uint16_t y = 14; y < 24; y++) {
		for (uint16_t x = 50; x < 60; x++) {
			ssd1312_set_px(data, x, y, true);
		}
	}
	/* 4x4 square at the bottom left */
	for (uint16_t y = 120; y < 124; y++) {
		for (uint16_t x = 3; x < 7; x++) {
			ssd1312_set_px(data, x, y, true);
		}
	}
	/* diagonal */
	for (uint16_t i = 0; i < SSD1312_WIDTH; i++) {
		ssd1312_set_px(data, i, 60 + i, true);
	}
	/* letter F, 3x scale, at (14, 30) */
	for (uint16_t gy = 0; gy < 7; gy++) {
		for (uint16_t gx = 0; gx < 5; gx++) {
			if (test_glyph_f[gy][gx] != 'X') {
				continue;
			}
			for (uint16_t dy = 0; dy < 3; dy++) {
				for (uint16_t dx = 0; dx < 3; dx++) {
					ssd1312_set_px(data, 14 + gx * 3 + dx, 30 + gy * 3 + dy, true);
				}
			}
		}
	}
}
#endif /* CONFIG_SSD1312_TEST_PATTERN */

/* Send controller pages [page0, page1], columns [col0, col1], from the shadow buffer. */
static int ssd1312_push(const struct device *dev, uint8_t page0, uint8_t page1, uint8_t col0,
			uint8_t col1)
{
	struct ssd1312_data *data = dev->data;

	for (uint8_t page = page0; page <= page1; page++) {
		uint8_t cmd[] = {
			SSD1312_SET_PAGE_START | page,
			SSD1312_SET_LOW_COL | (col0 & 0x0F),
			SSD1312_SET_HIGH_COL | (col0 >> 4),
		};

		if (ssd1312_write_bus(dev, cmd, sizeof(cmd), true)) {
			return -EIO;
		}

		if (ssd1312_write_bus(dev, &data->fb[page][col0], col1 - col0 + 1, false)) {
			return -EIO;
		}
	}

	return 0;
}

static int ssd1312_write(const struct device *dev, const uint16_t x, const uint16_t y,
			 const struct display_buffer_descriptor *desc, const void *buf)
{
	const struct ssd1312_config *config = dev->config;
	struct ssd1312_data *data = dev->data;
	const uint8_t *src = buf;

	if (IS_ENABLED(CONFIG_SSD1312_TEST_PATTERN)) {
		return 0; /* keep the test pattern on screen */
	}

	if (buf == NULL || desc->width == 0U || desc->height == 0U) {
		LOG_ERR("Display buffer is not available");
		return -EINVAL;
	}

	if (desc->pitch != desc->width) {
		LOG_ERR("Unsupported pitch");
		return -ENOTSUP;
	}

	if ((y & 0x7) != 0U || (desc->height & 0x7) != 0U) {
		LOG_ERR("Unsupported origin or height");
		return -ENOTSUP;
	}

	if ((x + desc->width) > config->width || (y + desc->height) > config->height) {
		LOG_ERR("Write outside the display");
		return -EINVAL;
	}

	if (desc->buf_size < (desc->width * desc->height / 8U)) {
		LOG_ERR("Buffer too small");
		return -EINVAL;
	}

	/* LVGL gives vertical 8-pixel tiles: one byte = 8 pixels of one logical column x, bit 0 on top.
	 * The controller wants one byte = 8 pixels of one controller column, i.e. 8 consecutive logical x
	 * values for one logical y. Transpose pixel by pixel into the shadow buffer.
	 */
	for (uint16_t tile = 0; tile < desc->height / 8U; tile++) {
		for (uint16_t cx = 0; cx < desc->width; cx++) {
			uint8_t b = src[tile * desc->width + cx];
			uint16_t row = ssd1312_row(x + cx);
			uint8_t mask = BIT(row & 7);
			uint8_t page = row >> 3;

			for (uint8_t k = 0; k < 8; k++) {
				uint16_t col = ssd1312_col(y + tile * 8U + k);

				if (b & BIT(k)) {
					data->fb[page][col] |= mask;
				} else {
					data->fb[page][col] &= (uint8_t)~mask;
				}
			}
		}
	}

	/* Work out which controller pages and columns were touched, and send only those. */
	uint16_t r_a = ssd1312_row(x);
	uint16_t r_b = ssd1312_row(x + desc->width - 1);
	uint16_t c_a = ssd1312_col(y);
	uint16_t c_b = ssd1312_col(y + desc->height - 1);
	uint8_t page0 = MIN(r_a, r_b) >> 3;
	uint8_t page1 = MAX(r_a, r_b) >> 3;
	uint8_t col0 = MIN(c_a, c_b);
	uint8_t col1 = MAX(c_a, c_b);

	return ssd1312_push(dev, page0, page1, col0, col1);
}

static int ssd1312_read(const struct device *dev, const uint16_t x, const uint16_t y,
			const struct display_buffer_descriptor *desc, void *buf)
{
	return -ENOTSUP;
}

static void *ssd1312_get_framebuffer(const struct device *dev)
{
	return NULL;
}

static int ssd1312_set_brightness(const struct device *dev, const uint8_t brightness)
{
	return -ENOTSUP;
}

static void ssd1312_get_capabilities(const struct device *dev, struct display_capabilities *caps)
{
	const struct ssd1312_config *config = dev->config;

	memset(caps, 0, sizeof(struct display_capabilities));
	caps->x_resolution = config->width;
	caps->y_resolution = config->height;
	caps->supported_pixel_formats = PIXEL_FORMAT_MONO10;
	caps->current_pixel_format = PIXEL_FORMAT_MONO10;
	caps->screen_info = SCREEN_INFO_MONO_VTILED;
}

static int ssd1312_set_orientation(const struct device *dev,
				   const enum display_orientation orientation)
{
	return -ENOTSUP;
}

static int ssd1312_set_pixel_format(const struct device *dev, const enum display_pixel_format pf)
{
	return pf == PIXEL_FORMAT_MONO10 ? 0 : -ENOTSUP;
}

static int ssd1312_init_device(const struct device *dev)
{
	const struct ssd1312_config *config = dev->config;
	struct ssd1312_data *data = dev->data;
	uint8_t cmd[32];
	size_t n = 0;

	if (config->reset.port) {
		k_sleep(K_MSEC(1));
		gpio_pin_set_dt(&config->reset, 1);
		k_sleep(K_MSEC(1));
		gpio_pin_set_dt(&config->reset, 0);
		k_sleep(K_MSEC(1));
	}

	cmd[n++] = SSD1312_DISPLAY_OFF;
	cmd[n++] = SSD1312_SET_CLOCK;
	cmd[n++] = 0x80;
	cmd[n++] = SSD1312_SET_MULTIPLEX;
	cmd[n++] = SSD1312_ROWS - 1;
	cmd[n++] = SSD1312_SET_DISPLAY_OFFSET;
	cmd[n++] = 0x00;
	cmd[n++] = SSD1312_SET_START_LINE;
	cmd[n++] = SSD1312_SET_SEG_NORMAL;
	cmd[n++] = SSD1312_SET_COM_NORMAL;
	cmd[n++] = SSD1312_SET_MEM_ADDR_MODE;
	cmd[n++] = SSD1312_MEM_ADDR_PAGE;
	cmd[n++] = SSD1312_SET_PRECHARGE;
	cmd[n++] = CONFIG_SSD1312_PRECHARGE;
	cmd[n++] = SSD1312_SET_VCOMH;
	cmd[n++] = 0x20;
	cmd[n++] = SSD1312_SET_CONTRAST;
	cmd[n++] = CONFIG_SSD1312_CONTRAST;
#if CONFIG_SSD1312_INTERNAL_IREF
	cmd[n++] = SSD1312_SET_IREF;
	cmd[n++] = SSD1312_IREF_INTERNAL;
#endif
	cmd[n++] = SSD1312_SET_CHARGE_PUMP;
#if CONFIG_SSD1312_EXTERNAL_VCC
	cmd[n++] = SSD1312_CHARGE_PUMP_OFF;
#else
	cmd[n++] = CONFIG_SSD1312_CHARGE_PUMP_LEVEL;
#endif
	cmd[n++] = SSD1312_ENTIRE_DISPLAY_FOLLOWS_RAM;
	cmd[n++] = (config->color_inversion && !IS_ENABLED(CONFIG_SSD1312_TEST_PATTERN))
			   ? SSD1312_SET_REVERSE_DISPLAY
			   : SSD1312_SET_NORMAL_DISPLAY;

	if (ssd1312_write_bus(dev, cmd, n, true)) {
		return -EIO;
	}

	/* Clear the controller RAM so it does not show random data at power-on. */
	memset(data->fb, 0, sizeof(data->fb));
#if CONFIG_SSD1312_TEST_PATTERN
	ssd1312_draw_test_pattern(data);
#endif
	if (ssd1312_push(dev, 0, SSD1312_PAGES - 1, 0, SSD1312_COLS - 1)) {
		return -EIO;
	}

	k_sleep(K_MSEC(20));

	return ssd1312_resume(dev);
}

static int ssd1312_init(const struct device *dev)
{
	const struct ssd1312_config *config = dev->config;

	k_sleep(K_TIMEOUT_ABS_MS(config->ready_time_ms));

	if (!i2c_is_ready_dt(&config->bus)) {
		LOG_ERR("I2C bus %s not ready", config->bus.bus->name);
		return -EINVAL;
	}

	if (config->reset.port) {
		int ret = gpio_pin_configure_dt(&config->reset, GPIO_OUTPUT_INACTIVE);

		if (ret < 0) {
			return ret;
		}
	}

	if (ssd1312_init_device(dev)) {
		LOG_ERR("Failed to initialize device");
		return -EIO;
	}

	LOG_INF("SSD1312 %ux%u ready (ext VCC %d, internal IREF %d)", config->width, config->height,
		IS_ENABLED(CONFIG_SSD1312_EXTERNAL_VCC), IS_ENABLED(CONFIG_SSD1312_INTERNAL_IREF));

	return 0;
}

static struct display_driver_api ssd1312_driver_api = {
	.blanking_on = ssd1312_suspend,
	.blanking_off = ssd1312_resume,
	.write = ssd1312_write,
	.read = ssd1312_read,
	.get_framebuffer = ssd1312_get_framebuffer,
	.set_brightness = ssd1312_set_brightness,
	.set_contrast = ssd1312_set_contrast,
	.get_capabilities = ssd1312_get_capabilities,
	.set_pixel_format = ssd1312_set_pixel_format,
	.set_orientation = ssd1312_set_orientation,
};

#define SSD1312_DEFINE(n)                                                                          \
	BUILD_ASSERT(DT_INST_PROP(n, width) == SSD1312_WIDTH &&                                    \
			     DT_INST_PROP(n, height) == SSD1312_HEIGHT,                            \
		     "SSD1312 driver needs width = <64> and height = <128>");                      \
	static struct ssd1312_data ssd1312_data_##n;                                               \
	static const struct ssd1312_config ssd1312_config_##n = {                                  \
		.bus = I2C_DT_SPEC_INST_GET(n),                                                    \
		.reset = GPIO_DT_SPEC_INST_GET_OR(n, reset_gpios, {0}),                            \
		.width = DT_INST_PROP(n, width),                                                   \
		.height = DT_INST_PROP(n, height),                                                 \
		.color_inversion = DT_INST_PROP(n, inversion_on),                                  \
		.ready_time_ms = DT_INST_PROP(n, ready_time_ms),                                   \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(n, ssd1312_init, NULL, &ssd1312_data_##n, &ssd1312_config_##n,       \
			      POST_KERNEL, CONFIG_DISPLAY_INIT_PRIORITY, &ssd1312_driver_api);

DT_INST_FOREACH_STATUS_OKAY(SSD1312_DEFINE)
