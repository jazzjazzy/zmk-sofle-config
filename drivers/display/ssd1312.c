/*
 * SSD1312 OLED display driver (I2C) for the GME64128-02 module: 1.3 inch, 64 wide x 128 high.
 *
 * Derived from Zephyr's drivers/display/ssd1306.c (Copyright (c) 2018 PHYTEC Messtechnik GmbH),
 * licensed under Apache-2.0. Written for ZMK v0.3.0 (Zephyr 3.5).
 *
 * Measured on the real module (11/12/2026), not taken from the datasheet:
 *  - Only page addressing works (20h 02h, then B0h+page and 00h/10h column). The COM-Page H and
 *    SEG-Page H modes the datasheet describes, and their 21h/22h windows, change nothing.
 *  - The 128 x 64 matrix is folded: the 64 COM lines run DOWN the screen, and the 128 SEG lines
 *    are split in two, SEG 0..63 across the bottom half and SEG 64..127 across the top half
 *    (USB end of the module at the top).
 *  - A data write never runs on past column 63 into the other half, so every data chunk is sent
 *    with its own page and column address and never crosses a half.
 *  - The panel keeps its memory and settings while powered (battery fitted), so the power rail is
 *    cycled at boot for a true power-on reset.
 *
 * So LVGL's vertical-tile buffer (one byte = 8 pixels down) maps straight on: the 8-pixel stripe at
 * logical y is page (y % 64) / 8, at column 64 + x in the top half or column x in the bottom half.
 *
 * From the SSD1312 datasheet: charge pump on with 8Dh 12h/52h/72h/92h or off with 8Dh 10h; the
 * reset state uses an external current reference, ADh 50h selects the internal one.
 *
 * Orientation switches: CONFIG_SSD1312_FLIP_X mirrors left-right (in software),
 * CONFIG_SSD1312_FLIP_Y mirrors each half top-bottom (COM scan, C8h),
 * CONFIG_SSD1312_SWAP_HALVES puts SEG 0..63 in the top half instead.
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
#define SSD1312_CONTROL_ALL_BYTES_CMD  0x00
#define SSD1312_CONTROL_ALL_BYTES_DATA 0x40

/* Commands (SSD1312 datasheet Rev 1.0, command table) */
#define SSD1312_SET_CONTRAST               0x81
#define SSD1312_ENTIRE_DISPLAY_FOLLOWS_RAM 0xA4
#define SSD1312_SET_NORMAL_DISPLAY         0xA6
#define SSD1312_SET_REVERSE_DISPLAY        0xA7
#define SSD1312_DISPLAY_OFF                0xAE
#define SSD1312_DISPLAY_ON                 0xAF
#define SSD1312_SET_MEM_ADDR_MODE          0x20
#define SSD1312_MEM_ADDR_PAGE              0x02
#define SSD1312_SET_PAGE_START             0xB0
#define SSD1312_SET_LOW_COL                0x00
#define SSD1312_SET_HIGH_COL               0x10
#define SSD1312_SET_START_LINE             0x40
#define SSD1312_SET_SEG_NORMAL             0xA0
#define SSD1312_SET_MULTIPLEX              0xA8
#define SSD1312_SET_COM_NORMAL             0xC0
#define SSD1312_SET_COM_FLIPPED            0xC8
#define SSD1312_SET_DISPLAY_OFFSET         0xD3
#define SSD1312_SET_CLOCK                  0xD5
#define SSD1312_SET_PRECHARGE              0xD9
#define SSD1312_SET_VCOMH                  0xDB
#define SSD1312_SET_IREF                   0xAD
#define SSD1312_IREF_INTERNAL              0x50
#define SSD1312_SET_CHARGE_PUMP            0x8D
#define SSD1312_CHARGE_PUMP_OFF            0x10

#define SSD1312_WIDTH  64
#define SSD1312_HEIGHT 128
#define SSD1312_HALF   64 /* rows per half, and SEG lines per half */
#define SSD1312_PAGES  8  /* 64 COM lines / 8 */

/* Largest data burst sent in one I2C transaction; also never more than one half. */
#define SSD1312_CHUNK 64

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
	/* Test picture in LVGL's layout: 16 stripes of 8 rows, 64 bytes each. */
	uint8_t fb[(SSD1312_HEIGHT / 8) * SSD1312_WIDTH];
#endif
};

static int ssd1312_write_bus(const struct device *dev, const uint8_t *buf, size_t len, bool command)
{
	const struct ssd1312_config *config = dev->config;
	struct ssd1312_data *data = dev->data;
	int ret = i2c_burst_write_dt(&config->bus,
				     command ? SSD1312_CONTROL_ALL_BYTES_CMD
					     : SSD1312_CONTROL_ALL_BYTES_DATA,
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

static void ssd1312_report(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct ssd1312_data *data = CONTAINER_OF(dwork, struct ssd1312_data, report_work);

	LOG_ERR("SSD1312 status: stage %u, I2C writes ok %u failed %u, first failure at write %u, last "
		"error %d on a %u byte %s write",
		data->stage, data->ok, data->fail, data->first_fail, data->last_err, data->last_len,
		data->last_cmd ? "command" : "data");

	if (++data->reports < 8U) {
		k_work_reschedule(&data->report_work, K_SECONDS(10));
	}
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

/* Send one run of bytes to a page, starting at a column, in page addressing mode. */
static int ssd1312_send_run(const struct device *dev, uint8_t page, uint8_t col,
			    const uint8_t *data, size_t n)
{
	uint8_t cmd[] = {
		SSD1312_SET_PAGE_START | page,
		SSD1312_SET_LOW_COL | (col & 0x0F),
		SSD1312_SET_HIGH_COL | (col >> 4),
	};

	if (ssd1312_write_bus(dev, cmd, sizeof(cmd), true)) {
		return -EIO;
	}

	return ssd1312_write_bus(dev, data, n, false) ? -EIO : 0;
}

/* Write a window of LVGL vertical tiles (one byte = 8 pixels down, bit 0 on top).
 * x, w in pixels (0..63); y, h in pixels, multiples of 8.
 */
static int ssd1312_write_tiles(const struct device *dev, uint16_t x, uint16_t y, uint16_t w,
			       uint16_t h, const uint8_t *buf)
{
	uint8_t tmp[SSD1312_CHUNK];

	for (uint16_t t = 0; t < h / 8U; t++) {
		uint16_t ly = y + t * 8U;
		bool top = ly < SSD1312_HALF;
		uint8_t seg_base = (top != IS_ENABLED(CONFIG_SSD1312_SWAP_HALVES)) ? SSD1312_HALF : 0;
		uint8_t page = (ly % SSD1312_HALF) / 8U;
		const uint8_t *src = buf + t * w;

		for (uint16_t off = 0; off < w; off += SSD1312_CHUNK) {
			uint16_t n = MIN((uint16_t)SSD1312_CHUNK, (uint16_t)(w - off));
			uint16_t lx = x + off;
			const uint8_t *run = src + off;
			uint8_t col;

			if (IS_ENABLED(CONFIG_SSD1312_FLIP_X)) {
				for (uint16_t i = 0; i < n; i++) {
					tmp[i] = run[n - 1U - i];
				}
				run = tmp;
				col = seg_base + (SSD1312_WIDTH - (lx + n));
			} else {
				col = seg_base + lx;
			}

			if (ssd1312_send_run(dev, page, col, run, n)) {
				return -EIO;
			}
		}
	}

	return 0;
}

#if CONFIG_SSD1312_TEST_PATTERN
static inline void test_px(struct ssd1312_data *data, uint16_t x, uint16_t y)
{
	data->fb[(y / 8) * SSD1312_WIDTH + x] |= BIT(y & 7);
}

/* Known picture in logical (portrait) coordinates, x 0..63 to the right, y 0..127 down, USB end
 * of the module at the top: border; rulers down the left edge and along the top edge (long tick
 * every 32, medium every 16, short every 8); a filled 10x10 square at the top right; a 4x4 square
 * at the bottom left; a diagonal from (0,60); and a letter F, scaled by 3, near the top left.
 * Correct when the F reads upright near the top left and the long ticks start at the top-left
 * corner.
 */
static const char test_glyph_f[7][6] = {"XXXXX", "X....", "XXXX.", "X....", "X....", "X....", "X...."};

static void ssd1312_draw_test_pattern(struct ssd1312_data *data)
{
	memset(data->fb, 0, sizeof(data->fb));

	for (uint16_t x = 0; x < SSD1312_WIDTH; x++) {
		test_px(data, x, 0);
		test_px(data, x, SSD1312_HEIGHT - 1);
	}
	for (uint16_t y = 0; y < SSD1312_HEIGHT; y++) {
		test_px(data, 0, y);
		test_px(data, SSD1312_WIDTH - 1, y);
	}
	for (uint16_t y = 0; y < SSD1312_HEIGHT; y += 8) {
		uint16_t len = (y % 32 == 0) ? 10 : (y % 16 == 0) ? 6 : 3;

		for (uint16_t t = 1; t <= len; t++) {
			test_px(data, t, y);
		}
	}
	for (uint16_t x = 0; x < SSD1312_WIDTH; x += 8) {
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
	for (uint16_t i = 0; i < SSD1312_WIDTH; i++) {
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

	return ssd1312_write_tiles(dev, x, y, desc->width, desc->height, buf);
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
	uint8_t cmd[40];
	size_t n = 0;

	if (config->reset.port) {
		k_sleep(K_MSEC(1));
		gpio_pin_set_dt(&config->reset, 1);
		k_sleep(K_MSEC(1));
		gpio_pin_set_dt(&config->reset, 0);
		k_sleep(K_MSEC(1));
	}

	data->stage = 1;
	cmd[n++] = SSD1312_DISPLAY_OFF;
	cmd[n++] = SSD1312_SET_CLOCK;
	cmd[n++] = 0x80;
	cmd[n++] = SSD1312_SET_MULTIPLEX;
	cmd[n++] = 63; /* 64 COM lines */
	cmd[n++] = SSD1312_SET_DISPLAY_OFFSET;
	cmd[n++] = 0x00;
	cmd[n++] = SSD1312_SET_START_LINE;
	cmd[n++] = SSD1312_SET_SEG_NORMAL;
	cmd[n++] = IS_ENABLED(CONFIG_SSD1312_FLIP_Y) ? SSD1312_SET_COM_FLIPPED
						     : SSD1312_SET_COM_NORMAL;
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

	data->stage = 2;

	/* Clear all of the controller RAM, page by page and half by half. Kept in RAM, not flash,
	 * because the nRF I2C hardware reads its data by DMA from RAM.
	 */
	static uint8_t zeros[SSD1312_CHUNK];

	for (uint8_t page = 0; page < SSD1312_PAGES; page++) {
		for (uint8_t col = 0; col < 2 * SSD1312_HALF; col += SSD1312_CHUNK) {
			if (ssd1312_send_run(dev, page, col, zeros, sizeof(zeros))) {
				return -EIO;
			}
		}
	}

#if CONFIG_SSD1312_TEST_PATTERN
	ssd1312_draw_test_pattern(data);
	if (ssd1312_write_tiles(dev, 0, 0, SSD1312_WIDTH, SSD1312_HEIGHT, data->fb)) {
		return -EIO;
	}
#endif

	k_sleep(K_MSEC(20));
	data->stage = 3;

	return ssd1312_resume(dev);
}

static int ssd1312_init(const struct device *dev)
{
	const struct ssd1312_config *config = dev->config;
	struct ssd1312_data *data = dev->data;

	data->dev = dev;
	k_work_init_delayable(&data->report_work, ssd1312_report);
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
			LOG_ERR("SSD1312: OLED power rail cycled");
		} else {
			LOG_ERR("SSD1312: could not cycle the OLED power rail");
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

	if (ssd1312_init_device(dev)) {
		LOG_ERR("Failed to initialize device (stage %u)", data->stage);
		return -EIO;
	}

	LOG_INF("SSD1312 %ux%u ready (ext VCC %d, internal IREF %d, flip x %d y %d, swap %d)",
		config->width, config->height, IS_ENABLED(CONFIG_SSD1312_EXTERNAL_VCC),
		IS_ENABLED(CONFIG_SSD1312_INTERNAL_IREF), IS_ENABLED(CONFIG_SSD1312_FLIP_X),
		IS_ENABLED(CONFIG_SSD1312_FLIP_Y), IS_ENABLED(CONFIG_SSD1312_SWAP_HALVES));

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
