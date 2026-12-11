/*
 * SSD1312 OLED display driver (I2C) for 64x128 portrait panels, e.g. the GME64128-02 module.
 *
 * Derived from Zephyr's drivers/display/ssd1306.c (Copyright (c) 2018 PHYTEC Messtechnik GmbH),
 * licensed under Apache-2.0. Written for ZMK v0.3.0 (Zephyr 3.5).
 *
 * Why a separate driver: the SSD1312 differs from the SSD1306 that Zephyr's driver assumes:
 *  - Addressing mode (20h): the chip accepts only 01b (COM-Page H), 10b (Page) and the SEG-Page H
 *    mode 09h. Zephyr sends 00h, which the datasheet calls invalid.
 *  - SEG-Page H mode is made for portrait panels: one byte is 8 pixels along the 128 (SEG) side, and
 *    the column pointer runs along the 64 (COM) side. That is exactly LVGL's vertical-tile format for
 *    a 64 wide, 128 high display, so the picture is written straight through, column window
 *    (21h) 0..63 and page window (22h) 0..15, no transposing.
 *  - The charge pump is enabled with 8Dh then 12h / 52h / 72h / 92h. Zephyr sends 14h, which is not
 *    a valid SSD1312 code.
 *  - The reset state selects an EXTERNAL current reference (IREF). Modules without an IREF
 *    resistor need the internal one selected with ADh 50h.
 *
 * CONFIG_SSD1312_COM_PAGE_H switches to the chip's other horizontal mode (20h 01h, row-major bytes),
 * in case SEG-Page H (20h 09h) is not honoured by this chip revision.
 *
 * CONFIG_SSD1312_FLIP_X mirrors left-right (COM scan direction), CONFIG_SSD1312_FLIP_Y mirrors
 * top-bottom (SEG remap).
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
#define SSD1312_MEM_ADDR_SEG_PAGE_H        0x09 /* A[3]=1, A[1:0]=01b */
#define SSD1312_MEM_ADDR_COM_PAGE_H        0x01 /* A[3]=0, A[1:0]=01b */
#define SSD1312_SET_COLUMN_ADDR            0x21 /* SEG-Page H mode: columns 0..63 (COM direction) */
#define SSD1312_SET_PAGE_ADDR              0x22 /* SEG-Page H mode: pages 0..15 (8 SEG each) */
#define SSD1312_SET_START_LINE             0x40
#define SSD1312_SET_SEG_NORMAL             0xA0
#define SSD1312_SET_SEG_REMAP              0xA1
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
#define SSD1312_PAGES  (SSD1312_HEIGHT / 8)

/* Largest data burst sent in one I2C transaction. */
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
	struct k_work_delayable cmdtest_work;
	bool cmdtest_on;
#if CONFIG_SSD1312_COM_PAGE_H
	/* COM-Page H mode: row-major, one byte = 8 pixels across the 64 side, 128 rows x 8 bytes. */
	uint8_t fb[SSD1312_HEIGHT][SSD1312_WIDTH / 8];
#elif CONFIG_SSD1312_TEST_PATTERN
	/* SEG-Page H mode test pattern: vertical tiles, 16 pages x 64 columns. */
	uint8_t fb[SSD1312_PAGES * SSD1312_WIDTH];
#else
	uint8_t unused;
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

#if CONFIG_SSD1312_CMD_TEST
/* Flash the whole panel: A5h lights every pixel whatever the RAM holds, A4h goes back to the RAM.
 * If the screen flashes white once a second, the chip is taking commands.
 */
static void ssd1312_cmdtest(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct ssd1312_data *data = CONTAINER_OF(dwork, struct ssd1312_data, cmdtest_work);
	uint8_t cmd[] = {data->cmdtest_on ? SSD1312_ENTIRE_DISPLAY_FOLLOWS_RAM : 0xA5};

	data->cmdtest_on = !data->cmdtest_on;
	ssd1312_write_bus(data->dev, cmd, sizeof(cmd), true);
	k_work_reschedule(&data->cmdtest_work, K_SECONDS(1));
}
#endif

static inline void data_stage(const struct device *dev, uint8_t stage)
{
	struct ssd1312_data *data = dev->data;

	data->stage = stage;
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

/* Write a window of vertical-tile data (one byte = 8 pixels down the 128 side) in SEG-Page H mode.
 * x and width are in pixels (0..63), y and height in pixels, both multiples of 8 on y.
 */
static int ssd1312_write_window(const struct device *dev, uint16_t x, uint16_t y, uint16_t w,
				uint16_t h, const uint8_t *data, size_t len)
{
	uint8_t cmd[] = {
		SSD1312_SET_MEM_ADDR_MODE, SSD1312_MEM_ADDR_SEG_PAGE_H,
		SSD1312_SET_COLUMN_ADDR,   (uint8_t)x,
		(uint8_t)(x + w - 1),      SSD1312_SET_PAGE_ADDR,
		(uint8_t)(y / 8),          (uint8_t)((y + h) / 8 - 1),
	};

	if (ssd1312_write_bus(dev, cmd, sizeof(cmd), true)) {
		return -EIO;
	}

	for (size_t off = 0; off < len; off += SSD1312_CHUNK) {
		size_t n = MIN((size_t)SSD1312_CHUNK, len - off);

		if (ssd1312_write_bus(dev, data + off, n, false)) {
			return -EIO;
		}
	}

	return 0;
}

#if CONFIG_SSD1312_COM_PAGE_H
/* COM-Page H mode: send rows [row0, row1] and pages [page0, page1] from the row-major shadow buffer.
 * The chip advances the page first, then the row, so the bytes go out row by row.
 */
static int ssd1312_push_rows(const struct device *dev, uint16_t row0, uint16_t row1, uint8_t page0,
			     uint8_t page1)
{
	struct ssd1312_data *data = dev->data;
	uint8_t cmd[] = {
		SSD1312_SET_MEM_ADDR_MODE, SSD1312_MEM_ADDR_COM_PAGE_H,
		SSD1312_SET_COLUMN_ADDR,   (uint8_t)row0,
		(uint8_t)row1,             SSD1312_SET_PAGE_ADDR,
		page0,                     page1,
	};
	uint8_t chunk[SSD1312_CHUNK];
	size_t n = 0;

	if (ssd1312_write_bus(dev, cmd, sizeof(cmd), true)) {
		return -EIO;
	}

	for (uint16_t r = row0; r <= row1; r++) {
		for (uint8_t pg = page0; pg <= page1; pg++) {
			chunk[n++] = data->fb[r][pg];
			if (n == sizeof(chunk)) {
				if (ssd1312_write_bus(dev, chunk, n, false)) {
					return -EIO;
				}
				n = 0;
			}
		}
	}

	if (n && ssd1312_write_bus(dev, chunk, n, false)) {
		return -EIO;
	}

	return 0;
}
#endif /* CONFIG_SSD1312_COM_PAGE_H */

#if CONFIG_SSD1312_TEST_PATTERN
/* Bar chart, to see which memory page ends up on which screen rows.
 *
 * SEG-Page H mode: 16 pages of 64 bytes. Page p gets a bar of 4 * (p + 1) bytes, every byte 0xFF
 * (8 pixels lit), and a single lit pixel (0x01) in every other byte so the page boundaries show as
 * thin lines. On screen: 16 bars, one per 8-pixel band, each 4 pixels longer than the one before.
 *
 * COM-Page H mode: 128 rows of 8 bytes. Row r lights bytes 0..(r / 16), so the screen shows a
 * staircase with a step every 16 rows.
 *
 * What to look for: which bands show a bar, which end the bars start from, which direction they get
 * longer in, and which bands stay as power-up noise (pages that never arrive).
 */
static void ssd1312_draw_test_pattern(struct ssd1312_data *data)
{
#if CONFIG_SSD1312_COM_PAGE_H
	for (uint16_t r = 0; r < SSD1312_HEIGHT; r++) {
		for (uint8_t q = 0; q < SSD1312_WIDTH / 8; q++) {
			data->fb[r][q] = (q <= r / 16) ? 0xFF : 0x00;
		}
	}
#else
	for (uint8_t page = 0; page < SSD1312_PAGES; page++) {
		for (uint8_t c = 0; c < SSD1312_WIDTH; c++) {
			data->fb[page * SSD1312_WIDTH + c] = (c < 4 * (page + 1)) ? 0xFF : 0x01;
		}
	}
#endif
}
#endif /* CONFIG_SSD1312_TEST_PATTERN */

#if CONFIG_SSD1312_RAM_TEST
/* Write the same picture into RAM using one addressing mode, to see which mode this chip accepts.
 * In controller terms (page = 8 COM lines, column = SEG line): everything dark, except COM-page 3
 * (COM 24..31) lit along its whole length, and SEG lines 0..15 lit across every COM. On the
 * portrait screen that is a lit 8-pixel stripe down the long side and a lit band across one end.
 *   mode 0: page addressing (20h 02h), B0h+page, column 0, 128 bytes per page
 *   mode 1: COM-Page H (20h 01h), rows (SEG) 0..127, pages 0..7, page advances first
 *   mode 2: SEG-Page H (20h 09h), columns (COM) 0..63, pages (SEG/8) 0..15, column advances first
 */
static inline uint8_t ramtest_com_byte(uint8_t page, uint8_t seg)
{
	return (page == 3 || seg < 16) ? 0xFF : 0x00;
}

static int ssd1312_ram_test(const struct device *dev)
{
	uint8_t buf[SSD1312_CHUNK];
	size_t n = 0;

#if CONFIG_SSD1312_RAM_TEST_MODE == 0
	uint8_t mode[] = {SSD1312_SET_MEM_ADDR_MODE, 0x02};

	if (ssd1312_write_bus(dev, mode, sizeof(mode), true)) {
		return -EIO;
	}
	for (uint8_t page = 0; page < 8; page++) {
		uint8_t pos[] = {0xB0 | page, 0x00, 0x10};

		if (ssd1312_write_bus(dev, pos, sizeof(pos), true)) {
			return -EIO;
		}
		for (uint8_t half = 0; half < 2; half++) {
			for (uint8_t i = 0; i < 64; i++) {
				buf[i] = ramtest_com_byte(page, half * 64 + i);
			}
			if (ssd1312_write_bus(dev, buf, 64, false)) {
				return -EIO;
			}
		}
	}
#elif CONFIG_SSD1312_RAM_TEST_MODE == 1
	uint8_t win[] = {SSD1312_SET_MEM_ADDR_MODE, 0x01, SSD1312_SET_COLUMN_ADDR, 0, 127,
			 SSD1312_SET_PAGE_ADDR, 0, 7};

	if (ssd1312_write_bus(dev, win, sizeof(win), true)) {
		return -EIO;
	}
	for (uint8_t seg = 0; seg < 128; seg++) {
		for (uint8_t page = 0; page < 8; page++) {
			buf[n++] = ramtest_com_byte(page, seg);
			if (n == sizeof(buf)) {
				if (ssd1312_write_bus(dev, buf, n, false)) {
					return -EIO;
				}
				n = 0;
			}
		}
	}
#else
	uint8_t win[] = {SSD1312_SET_MEM_ADDR_MODE, 0x09, SSD1312_SET_COLUMN_ADDR, 0, 63,
			 SSD1312_SET_PAGE_ADDR, 0, 15};

	if (ssd1312_write_bus(dev, win, sizeof(win), true)) {
		return -EIO;
	}
	for (uint8_t segpage = 0; segpage < 16; segpage++) {
		for (uint8_t com = 0; com < 64; com++) {
			buf[com] = ((com >= 24 && com < 32) || segpage < 2) ? 0xFF : 0x00;
		}
		if (ssd1312_write_bus(dev, buf, 64, false)) {
			return -EIO;
		}
	}
#endif
	ARG_UNUSED(n);
	return 0;
}
#endif /* CONFIG_SSD1312_RAM_TEST */

static int ssd1312_write(const struct device *dev, const uint16_t x, const uint16_t y,
			 const struct display_buffer_descriptor *desc, const void *buf)
{
	const struct ssd1312_config *config = dev->config;
	size_t buf_len;

	if (IS_ENABLED(CONFIG_SSD1312_TEST_PATTERN) || IS_ENABLED(CONFIG_SSD1312_RAM_TEST)) {
		return 0; /* keep the test picture on screen */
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

	buf_len = desc->width * desc->height / 8U;
	if (desc->buf_size < buf_len) {
		LOG_ERR("Buffer too small");
		return -EINVAL;
	}

#if CONFIG_SSD1312_COM_PAGE_H
	/* LVGL gives vertical tiles (one byte = 8 pixels down). This mode wants one byte = 8 pixels
	 * across. Transpose into the shadow buffer, then send the rows and pages that changed.
	 */
	struct ssd1312_data *data = dev->data;
	const uint8_t *src = buf;

	for (uint16_t tile = 0; tile < desc->height / 8U; tile++) {
		for (uint16_t cx = 0; cx < desc->width; cx++) {
			uint8_t b = src[tile * desc->width + cx];
			uint16_t px = x + cx;
			uint8_t mask = BIT(px & 7);

			for (uint8_t k = 0; k < 8; k++) {
				uint16_t py = y + tile * 8U + k;

				if (b & BIT(k)) {
					data->fb[py][px >> 3] |= mask;
				} else {
					data->fb[py][px >> 3] &= (uint8_t)~mask;
				}
			}
		}
	}

	return ssd1312_push_rows(dev, y, y + desc->height - 1, x >> 3,
				 (x + desc->width - 1) >> 3);
#else
	return ssd1312_write_window(dev, x, y, desc->width, desc->height, buf, buf_len);
#endif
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
	uint8_t cmd[40];
	size_t n = 0;

	if (config->reset.port) {
		k_sleep(K_MSEC(1));
		gpio_pin_set_dt(&config->reset, 1);
		k_sleep(K_MSEC(1));
		gpio_pin_set_dt(&config->reset, 0);
		k_sleep(K_MSEC(1));
	}

	data_stage(dev, 1);
	cmd[n++] = SSD1312_DISPLAY_OFF;
	cmd[n++] = SSD1312_SET_CLOCK;
	cmd[n++] = 0x80;
	cmd[n++] = SSD1312_SET_MULTIPLEX;
	cmd[n++] = 63; /* 64 commons */
	cmd[n++] = SSD1312_SET_DISPLAY_OFFSET;
	cmd[n++] = 0x00;
	cmd[n++] = SSD1312_SET_START_LINE;
	cmd[n++] = IS_ENABLED(CONFIG_SSD1312_FLIP_Y) ? SSD1312_SET_SEG_REMAP : SSD1312_SET_SEG_NORMAL;
	cmd[n++] = IS_ENABLED(CONFIG_SSD1312_FLIP_X) ? SSD1312_SET_COM_FLIPPED
						     : SSD1312_SET_COM_NORMAL;
	cmd[n++] = SSD1312_SET_MEM_ADDR_MODE;
	cmd[n++] = IS_ENABLED(CONFIG_SSD1312_COM_PAGE_H) ? SSD1312_MEM_ADDR_COM_PAGE_H
							 : SSD1312_MEM_ADDR_SEG_PAGE_H;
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
	cmd[n++] = (config->color_inversion && !IS_ENABLED(CONFIG_SSD1312_TEST_PATTERN) &&
		    !IS_ENABLED(CONFIG_SSD1312_RAM_TEST))
			   ? SSD1312_SET_REVERSE_DISPLAY
			   : SSD1312_SET_NORMAL_DISPLAY;

	if (ssd1312_write_bus(dev, cmd, n, true)) {
		return -EIO;
	}

	data_stage(dev, 2);

#if CONFIG_SSD1312_RAM_TEST
	if (ssd1312_ram_test(dev)) {
		return -EIO;
	}
#elif CONFIG_SSD1312_COM_PAGE_H
	struct ssd1312_data *data = dev->data;

	memset(data->fb, 0, sizeof(data->fb));
#if CONFIG_SSD1312_TEST_PATTERN
	ssd1312_draw_test_pattern(data);
#endif
	if (ssd1312_push_rows(dev, 0, SSD1312_HEIGHT - 1, 0, SSD1312_WIDTH / 8 - 1)) {
		return -EIO;
	}
#elif CONFIG_SSD1312_TEST_PATTERN
	struct ssd1312_data *data = dev->data;

	ssd1312_draw_test_pattern(data);
	if (ssd1312_write_window(dev, 0, 0, SSD1312_WIDTH, SSD1312_HEIGHT, data->fb,
				 sizeof(data->fb))) {
		return -EIO;
	}
#else
	/* Clear the controller RAM so it does not show random data at power-on. */
	static const uint8_t zeros[SSD1312_WIDTH];

	if (ssd1312_write_window(dev, 0, 0, SSD1312_WIDTH, SSD1312_HEIGHT, zeros, 0)) {
		return -EIO;
	}
	for (uint8_t page = 0; page < SSD1312_PAGES; page++) {
		if (ssd1312_write_bus(dev, zeros, sizeof(zeros), false)) {
			return -EIO;
		}
	}
#endif

	k_sleep(K_MSEC(20));
	data_stage(dev, 3);

#if CONFIG_SSD1312_CMD_TEST
	{
		struct ssd1312_data *d = dev->data;

		k_work_init_delayable(&d->cmdtest_work, ssd1312_cmdtest);
		k_work_schedule(&d->cmdtest_work, K_SECONDS(2));
	}
#endif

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

#if CONFIG_SSD1312_I2C_SCAN
	{
		/* Probe every address with a harmless NOP command and log which ones answer. */
		char found[96] = "";
		size_t pos = 0;

		for (uint16_t addr = 0x08; addr <= 0x77; addr++) {
			uint8_t nop[] = {SSD1312_CONTROL_ALL_BYTES_CMD, 0xE3};

			if (i2c_write(config->bus.bus, nop, sizeof(nop), addr) == 0 &&
			    pos < sizeof(found) - 6) {
				pos += snprintk(found + pos, sizeof(found) - pos, "0x%02x ", addr);
			}
		}
		LOG_ERR("SSD1312: I2C addresses that answer: %s", pos ? found : "none");
	}
#endif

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

	LOG_INF("SSD1312 %ux%u ready (ext VCC %d, internal IREF %d, flip x %d y %d)", config->width,
		config->height, IS_ENABLED(CONFIG_SSD1312_EXTERNAL_VCC),
		IS_ENABLED(CONFIG_SSD1312_INTERNAL_IREF), IS_ENABLED(CONFIG_SSD1312_FLIP_X),
		IS_ENABLED(CONFIG_SSD1312_FLIP_Y));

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
