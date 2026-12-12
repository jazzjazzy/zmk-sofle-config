/*
 * OLED display driver (I2C) for the GME64128-02 module: 1.3 inch, 64 wide x 128 high.
 *
 * The vendor lists this module as an SSD1312, but on the real module (11/12/2026) it behaves as an
 * SH1107: page addresses B0h..BFh (16 pages) work, the SSD1312 "H" addressing modes do nothing, and
 * the board carries the inductor/diode/transistor booster that SH110x chips drive. So this driver
 * uses the SH1107 64x128 setup from u8g2 (csrc/u8x8_d_sh1107.c, u8x8_d_sh1107_64x128_noname_init_seq):
 *   AEh, DCh 00h (start line), 81h contrast, 20h (page addressing), A0h, C0h, A8h 7Fh (128 lines),
 *   D3h 60h (display offset), D5h 51h, D9h 22h, DBh 35h, B0h, DAh 12h, A4h, A6h, then AFh.
 * Writing: page = 8 pixel rows down the screen (B0h + 0..15), column = pixel across (10h/00h
 * nibbles). One memory byte is 8 pixels DOWN, bit 0 on top, which is LVGL's vertical-tile format,
 * so the picture goes straight through.
 *
 * Earlier versions sent SSD1312 commands (8Dh charge pump, ADh 50h IREF). On an SH1107, ADh is the
 * DC-DC booster control, so ADh 50h may have switched the booster off; it is no longer sent.
 *
 * The panel keeps its memory and settings while powered (battery fitted), so the power rail is
 * cycled at boot for a true power-on reset.
 *
 * Derived from Zephyr's drivers/display/ssd1306.c (Copyright (c) 2018 PHYTEC Messtechnik GmbH),
 * licensed under Apache-2.0. Written for ZMK v0.3.0 (Zephyr 3.5).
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
#include <zephyr/sys/printk.h>

/* I2C control bytes */
#define OLED_CONTROL_ALL_BYTES_CMD  0x00
#define OLED_CONTROL_ALL_BYTES_DATA 0x40

/* SH1107 commands */
#define OLED_DISPLAY_OFF          0xAE
#define OLED_DISPLAY_ON           0xAF
#define OLED_SET_START_LINE       0xDC /* double byte */
#define OLED_SET_CONTRAST         0x81 /* double byte */
#define OLED_PAGE_ADDRESSING      0x20
#define OLED_SEG_NORMAL           0xA0
#define OLED_SEG_REMAP            0xA1
#define OLED_COM_NORMAL           0xC0
#define OLED_COM_REVERSE          0xC8
#define OLED_SET_MULTIPLEX        0xA8 /* double byte */
#define OLED_SET_DISPLAY_OFFSET   0xD3 /* double byte */
#define OLED_SET_CLOCK            0xD5 /* double byte */
#define OLED_SET_PRECHARGE        0xD9 /* double byte */
#define OLED_SET_VCOMH            0xDB /* double byte */
#define OLED_SET_DCDC             0xAD /* double byte: 8Ah off, 8Bh on */
#define OLED_SET_COM_PINS         0xDA /* double byte */
#define OLED_FOLLOW_RAM           0xA4
#define OLED_NORMAL_DISPLAY       0xA6
#define OLED_REVERSE_DISPLAY      0xA7
#define OLED_SET_PAGE             0xB0 /* + 0..15 */
#define OLED_SET_LOW_COL          0x00 /* + low nibble */
#define OLED_SET_HIGH_COL         0x10 /* + high nibble */

#define OLED_WIDTH  64
#define OLED_HEIGHT 128
#define OLED_PAGES  (OLED_HEIGHT / 8)

struct ssd1312_config {
	struct i2c_dt_spec bus;
	struct gpio_dt_spec reset;
	uint16_t width;
	uint16_t height;
	bool color_inversion;
	int ready_time_ms;
};

struct ssd1312_data {
	/* Diagnostics, reported over the USB log every 10 s for the first minute or so. */
	const struct device *dev;
	struct k_work_delayable report_work;
	uint32_t ok;
	uint32_t fail;
	uint32_t first_fail; /* number of the first failed I2C write, 0 if none */
	int last_err;
	uint16_t last_len;
	bool last_cmd;
	uint8_t stage; /* 0 not started, 1 commands, 2 clearing/test pattern, 3 display on */
	uint8_t reports;
#if CONFIG_SSD1312_TEST_PATTERN
	/* Test picture in LVGL's vertical-tile layout: 16 pages of 64 bytes. */
	uint8_t fb[OLED_PAGES * OLED_WIDTH];
#endif
};

static int oled_write_bus(const struct device *dev, const uint8_t *buf, size_t len, bool command)
{
	const struct ssd1312_config *config = dev->config;
	struct ssd1312_data *data = dev->data;
	int ret = i2c_burst_write_dt(&config->bus,
				     command ? OLED_CONTROL_ALL_BYTES_CMD : OLED_CONTROL_ALL_BYTES_DATA,
				     buf, len);

	if (ret) {
		if (data->fail == 0U) {
			data->first_fail = data->ok + 1U;
		}
		data->fail++;
		data->last_err = ret;
		data->last_len = len;
		data->last_cmd = command;
	} else {
		data->ok++;
	}

	return ret;
}

static void oled_report(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct ssd1312_data *data = CONTAINER_OF(dwork, struct ssd1312_data, report_work);

	LOG_ERR("OLED status: stage %u, I2C writes ok %u failed %u, first failure at write %u, last "
		"error %d on a %u byte %s write",
		data->stage, data->ok, data->fail, data->first_fail, data->last_err, data->last_len,
		data->last_cmd ? "command" : "data");

	if (++data->reports < 8U) {
		k_work_reschedule(&data->report_work, K_SECONDS(10));
	}
}

static int oled_resume(const struct device *dev)
{
	uint8_t cmd[] = {OLED_DISPLAY_ON};

	return oled_write_bus(dev, cmd, sizeof(cmd), true);
}

static int oled_suspend(const struct device *dev)
{
	uint8_t cmd[] = {OLED_DISPLAY_OFF};

	return oled_write_bus(dev, cmd, sizeof(cmd), true);
}

static int oled_set_contrast(const struct device *dev, const uint8_t contrast)
{
	uint8_t cmd[] = {OLED_SET_CONTRAST, contrast};

	return oled_write_bus(dev, cmd, sizeof(cmd), true);
}

/* Send one run of bytes to a page, starting at a column. */
static int oled_send_run(const struct device *dev, uint8_t page, uint8_t col, const uint8_t *buf,
			 size_t n)
{
	uint8_t c = col + CONFIG_SSD1312_COLUMN_OFFSET;
	uint8_t cmd[] = {
		OLED_SET_PAGE | (page & 0x0F),
		OLED_SET_LOW_COL | (c & 0x0F),
		OLED_SET_HIGH_COL | ((c >> 4) & 0x07),
	};

	if (oled_write_bus(dev, cmd, sizeof(cmd), true)) {
		return -EIO;
	}

	return oled_write_bus(dev, buf, n, false) ? -EIO : 0;
}

static inline uint8_t oled_reverse_bits(uint8_t b)
{
	b = (uint8_t)((b & 0xF0) >> 4 | (b & 0x0F) << 4);
	b = (uint8_t)((b & 0xCC) >> 2 | (b & 0x33) << 2);
	b = (uint8_t)((b & 0xAA) >> 1 | (b & 0x55) << 1);
	return b;
}

/* Write a window of LVGL vertical tiles: one byte = 8 pixels down, bit 0 on top.
 * x, w in pixels (0..63); y, h in pixels, multiples of 8.
 *
 * With CONFIG_SSD1312_ROTATE_180 the picture is turned in software: page 15 - p, columns in
 * reverse order, and the 8 pixels in each byte upside down. Measured 11/12/2026: with A0h/C0h and
 * no rotation the picture is upside down when the module's ribbon end is at the top.
 */
static int oled_write_tiles(const struct device *dev, uint16_t x, uint16_t y, uint16_t w,
			    uint16_t h, const uint8_t *buf)
{
	uint8_t tmp[OLED_WIDTH];

	for (uint16_t t = 0; t < h / 8U; t++) {
		const uint8_t *row = buf + t * w;
		uint8_t page = (y / 8U) + t;

		if (IS_ENABLED(CONFIG_SSD1312_ROTATE_180)) {
			for (uint16_t i = 0; i < w; i++) {
				tmp[w - 1U - i] = oled_reverse_bits(row[i]);
			}
			if (oled_send_run(dev, OLED_PAGES - 1U - page, OLED_WIDTH - (x + w), tmp, w)) {
				return -EIO;
			}
		} else if (oled_send_run(dev, page, x, row, w)) {
			return -EIO;
		}
	}

	return 0;
}

#if CONFIG_SSD1312_TEST_PATTERN
static inline void test_px(struct ssd1312_data *data, uint16_t x, uint16_t y)
{
	data->fb[(y / 8) * OLED_WIDTH + x] |= BIT(y & 7);
}

/* Known picture, x 0..63 to the right, y 0..127 down, USB end of the module at the top: border;
 * rulers down the left edge and along the top edge (long tick every 32, medium every 16, short
 * every 8); a filled 10x10 square at the top right; a 4x4 square at the bottom left; a diagonal
 * from (0,60); and a letter F, scaled by 3, near the top left. Correct when the F reads upright
 * near the top left.
 */
static const char test_glyph_f[7][6] = {"XXXXX", "X....", "XXXX.", "X....", "X....", "X....", "X...."};

static void oled_draw_test_pattern(struct ssd1312_data *data)
{
	memset(data->fb, 0, sizeof(data->fb));

	for (uint16_t x = 0; x < OLED_WIDTH; x++) {
		test_px(data, x, 0);
		test_px(data, x, OLED_HEIGHT - 1);
	}
	for (uint16_t y = 0; y < OLED_HEIGHT; y++) {
		test_px(data, 0, y);
		test_px(data, OLED_WIDTH - 1, y);
	}
	for (uint16_t y = 0; y < OLED_HEIGHT; y += 8) {
		uint16_t len = (y % 32 == 0) ? 10 : (y % 16 == 0) ? 6 : 3;

		for (uint16_t t = 1; t <= len; t++) {
			test_px(data, t, y);
		}
	}
	for (uint16_t x = 0; x < OLED_WIDTH; x += 8) {
		uint16_t len = (x % 32 == 0) ? 10 : (x % 16 == 0) ? 6 : 3;

		for (uint16_t t = 1; t <= len; t++) {
			test_px(data, x, t);
		}
	}
	for (uint16_t y = 14; y < 24; y++) {
		for (uint16_t x = 50; x < 60; x++) {
			test_px(data, x, y);
		}
	}
	for (uint16_t y = 120; y < 124; y++) {
		for (uint16_t x = 3; x < 7; x++) {
			test_px(data, x, y);
		}
	}
	for (uint16_t i = 0; i < OLED_WIDTH; i++) {
		test_px(data, i, 60 + i);
	}
	for (uint16_t gy = 0; gy < 7; gy++) {
		for (uint16_t gx = 0; gx < 5; gx++) {
			if (test_glyph_f[gy][gx] != 'X') {
				continue;
			}
			for (uint16_t dy = 0; dy < 3; dy++) {
				for (uint16_t dx = 0; dx < 3; dx++) {
					test_px(data, 14 + gx * 3 + dx, 30 + gy * 3 + dy);
				}
			}
		}
	}
}
#endif /* CONFIG_SSD1312_TEST_PATTERN */

static int ssd1312_write(const struct device *dev, const uint16_t x, const uint16_t y,
			 const struct display_buffer_descriptor *desc, const void *buf)
{
	const struct ssd1312_config *config = dev->config;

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

	return oled_write_tiles(dev, x, y, desc->width, desc->height, buf);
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

static int oled_init_device(const struct device *dev)
{
	const struct ssd1312_config *config = dev->config;
	struct ssd1312_data *data = dev->data;
	uint8_t cmd[40];
	size_t n = 0;

	if (config->reset.port) {
		k_sleep(K_MSEC(1));
		gpio_pin_set_dt(&config->reset, 1);
		k_sleep(K_MSEC(1));
		gpio_pin_set_dt(&config->reset, 0);
		k_sleep(K_MSEC(1));
	}

	/* u8g2 SH1107 64x128 init, with the values switchable in Kconfig. */
	data->stage = 1;
	cmd[n++] = OLED_DISPLAY_OFF;
	cmd[n++] = OLED_SET_START_LINE;
	cmd[n++] = 0x00;
	cmd[n++] = OLED_SET_CONTRAST;
	cmd[n++] = CONFIG_SSD1312_CONTRAST;
	cmd[n++] = OLED_PAGE_ADDRESSING;
	cmd[n++] = IS_ENABLED(CONFIG_SSD1312_SEG_REMAP) ? OLED_SEG_REMAP : OLED_SEG_NORMAL;
	cmd[n++] = IS_ENABLED(CONFIG_SSD1312_COM_REVERSE) ? OLED_COM_REVERSE : OLED_COM_NORMAL;
	cmd[n++] = OLED_SET_MULTIPLEX;
	cmd[n++] = 0x7F; /* 128 lines */
	cmd[n++] = OLED_SET_DISPLAY_OFFSET;
	cmd[n++] = CONFIG_SSD1312_DISPLAY_OFFSET;
	cmd[n++] = OLED_SET_CLOCK;
	cmd[n++] = 0x51;
	cmd[n++] = OLED_SET_PRECHARGE;
	cmd[n++] = CONFIG_SSD1312_PRECHARGE;
	cmd[n++] = OLED_SET_VCOMH;
	cmd[n++] = 0x35;
#if CONFIG_SSD1312_DCDC_COMMAND
	cmd[n++] = OLED_SET_DCDC;
	cmd[n++] = CONFIG_SSD1312_DCDC_COMMAND;
#endif
	cmd[n++] = OLED_SET_PAGE;
	cmd[n++] = OLED_SET_COM_PINS;
	cmd[n++] = 0x12;
	cmd[n++] = OLED_FOLLOW_RAM;
	cmd[n++] = (config->color_inversion && !IS_ENABLED(CONFIG_SSD1312_TEST_PATTERN))
			   ? OLED_REVERSE_DISPLAY
			   : OLED_NORMAL_DISPLAY;

	if (oled_write_bus(dev, cmd, n, true)) {
		return -EIO;
	}

	data->stage = 2;

	/* Clear the panel: 16 pages x 64 columns. Kept in RAM, not flash, because the nRF I2C
	 * hardware reads its data by DMA from RAM.
	 */
	static uint8_t zeros[OLED_WIDTH];

	for (uint8_t page = 0; page < OLED_PAGES; page++) {
		if (oled_send_run(dev, page, 0, zeros, sizeof(zeros))) {
			return -EIO;
		}
	}

#if CONFIG_SSD1312_TEST_PATTERN
	oled_draw_test_pattern(data);
	if (oled_write_tiles(dev, 0, 0, OLED_WIDTH, OLED_HEIGHT, data->fb)) {
		return -EIO;
	}
#endif

	k_sleep(K_MSEC(100));
	data->stage = 3;

	return oled_resume(dev);
}

static int ssd1312_init(const struct device *dev)
{
	const struct ssd1312_config *config = dev->config;
	struct ssd1312_data *data = dev->data;

	data->dev = dev;
	k_work_init_delayable(&data->report_work, oled_report);
	k_work_schedule(&data->report_work, K_SECONDS(3));

#if CONFIG_SSD1312_POWER_CYCLE && DT_HAS_COMPAT_STATUS_OKAY(zmk_ext_power_generic)
	/* The OLED hangs off the nice!nano's switched VCC pin, which stays powered across a reflash (and
	 * with a battery fitted, across unplugging the USB cable), so the OLED keeps its memory and
	 * settings. Cut the rail for a second and restore it, for a true power-on reset every boot.
	 */
	{
		static const struct gpio_dt_spec oled_power = GPIO_DT_SPEC_GET_BY_IDX(
			DT_COMPAT_GET_ANY_STATUS_OKAY(zmk_ext_power_generic), control_gpios, 0);

		if (gpio_is_ready_dt(&oled_power) &&
		    gpio_pin_configure_dt(&oled_power, GPIO_OUTPUT_INACTIVE) == 0) {
			k_sleep(K_MSEC(1000));
			gpio_pin_set_dt(&oled_power, 1);
			k_sleep(K_MSEC(500));
			LOG_ERR("OLED: power rail cycled");
		} else {
			LOG_ERR("OLED: could not cycle the power rail");
		}
	}
#endif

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

	if (oled_init_device(dev)) {
		LOG_ERR("Failed to initialize device (stage %u)", data->stage);
		return -EIO;
	}

	LOG_INF("OLED %ux%u ready (SH1107 setup, offset %d, column offset %d)", config->width,
		config->height, CONFIG_SSD1312_DISPLAY_OFFSET, CONFIG_SSD1312_COLUMN_OFFSET);

	return 0;
}

static struct display_driver_api ssd1312_driver_api = {
	.blanking_on = oled_suspend,
	.blanking_off = oled_resume,
	.write = ssd1312_write,
	.read = ssd1312_read,
	.get_framebuffer = ssd1312_get_framebuffer,
	.set_brightness = ssd1312_set_brightness,
	.set_contrast = oled_set_contrast,
	.get_capabilities = ssd1312_get_capabilities,
	.set_pixel_format = ssd1312_set_pixel_format,
	.set_orientation = ssd1312_set_orientation,
};

#define SSD1312_DEFINE(n)                                                                          \
	BUILD_ASSERT(DT_INST_PROP(n, width) == OLED_WIDTH && DT_INST_PROP(n, height) == OLED_HEIGHT, \
		     "This driver needs width = <64> and height = <128>");                         \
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
