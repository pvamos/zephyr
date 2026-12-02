/*
 * Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/i2c_emul.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/video/video.h>
#include <zephyr/ztest.h>

#define SENSOR DT_NODELABEL(ov5640)
static uint8_t regs[UINT16_MAX + 1U] = {[0x300a] = 0x56, [0x300b] = 0x40};
static uint16_t reject_write;
static unsigned int rejected, writes_after_error;

#define TEST_XCLK DT_NODE_HAS_PROP(SENSOR, clocks)

static int transfer(const struct emul *target, struct i2c_msg *msgs, int count, int addr)
{
	if (msgs[0].len < 2) {
		return -EINVAL;
	}
	uint16_t reg = sys_get_be16(msgs[0].buf);

	if (count == 2 && msgs[0].len == 2 && msgs[1].len == 1 && (msgs[1].flags & I2C_MSG_READ)) {
		msgs[1].buf[0] = regs[reg];
		return 0;
	}
	if (count != 1 || msgs[0].len != 3 || (msgs[0].flags & I2C_MSG_READ)) {
		return -EINVAL;
	}
	if (reject_write != 0U && reg == reject_write) {
		rejected++;
		return -EIO;
	}
	if (reject_write != 0U && rejected != 0U) {
		writes_after_error++;
	}
	regs[reg] = msgs[0].buf[2];
	return 0;
}

static const struct i2c_emul_api api = {.transfer = transfer};

static int emul_init(const struct emul *target, const struct device *parent)
{
	return 0;
}

EMUL_DT_DEFINE(SENSOR, emul_init, NULL, NULL, &api, NULL);

ZTEST(ov5640_timing, test_partial_update_requires_format_replay)
{
	const struct device *dev = DEVICE_DT_GET(SENSOR);
	struct video_format fmt = {.type = VIDEO_BUF_TYPE_OUTPUT,
				   .width = 2592,
				   .height = 1944,
				   .pixelformat = VIDEO_PIX_FMT_JPEG};
	struct video_format out = {.type = VIDEO_BUF_TYPE_OUTPUT};
	struct video_frmival rate = {.numerator = 0, .denominator = 15};
	const uint16_t registers[] = {0x3035, 0x3036, 0x4837, 0x3034, 0x3037, 0x3108};

	if (!TEST_XCLK) {
		fmt.pixelformat = VIDEO_PIX_FMT_RGB565;
		fmt.width = 160;
		fmt.height = 120;
	}
	zassert_true(device_is_ready(dev));
	zassert_ok(video_set_format(dev, &fmt));
	zassert_equal(video_set_frmival(dev, &rate), -EINVAL);
	zassert_ok(video_get_format(dev, &out));
	for (size_t i = 0; i < ARRAY_SIZE(registers); i++) {
		rate.numerator = 1;
		reject_write = registers[i];
		rejected = writes_after_error = 0;
		zassert_equal(video_set_frmival(dev, &rate), -EIO);
		zassert_true(rejected > 0);
		zassert_equal(video_get_format(dev, &out), -EIO, "dirty format at %04x",
			      reject_write);
		zassert_equal(video_get_frmival(dev, &rate), -EIO);
		zassert_equal(video_stream_start(dev, VIDEO_BUF_TYPE_OUTPUT), -EIO);
		zassert_equal(video_set_frmival(dev, &rate), -EIO);
		zassert_equal(writes_after_error, 0);
		reject_write = 0;
		zassert_ok(video_set_format(dev, &fmt));
		zassert_ok(video_get_format(dev, &out));
		zassert_ok(video_get_frmival(dev, &rate));
		zassert_ok(video_stream_start(dev, VIDEO_BUF_TYPE_OUTPUT));
		zassert_ok(video_stream_stop(dev, VIDEO_BUF_TYPE_OUTPUT));
	}
}

ZTEST(ov5640_timing, test_raw_partial_pll_change)
{
	const struct device *dev = DEVICE_DT_GET(SENSOR);
	struct video_format fmt = {.type = VIDEO_BUF_TYPE_OUTPUT,
				   .width = 160,
				   .height = 120,
				   .pixelformat = VIDEO_PIX_FMT_RGB565};
	struct video_frmival rate = {.numerator = 1, .denominator = 15};
	struct video_frmival actual = {0};

	reject_write = 0;
	zassert_ok(video_set_format(dev, &fmt));
	zassert_equal(regs[0x3035], 0x21);
	reject_write = 0x3036;
	rejected = writes_after_error = 0;
	zassert_equal(video_set_frmival(dev, &rate), -EIO);
	zassert_equal(regs[0x3035], 0x41);
	zassert_equal(video_get_frmival(dev, &actual), -EIO);
	reject_write = 0;
	zassert_ok(video_set_format(dev, &fmt));
	zassert_equal(regs[0x3035], 0x21);
	zassert_ok(video_get_frmival(dev, &actual));
	zassert_equal(actual.denominator, 30);
}

ZTEST(ov5640_timing, test_fixed_jpeg_interval)
{
	const struct device *dev = DEVICE_DT_GET(SENSOR);
	struct video_format fmt = {.type = VIDEO_BUF_TYPE_OUTPUT,
				   .width = 2592,
				   .height = 1944,
				   .pixelformat = VIDEO_PIX_FMT_JPEG};
	struct video_frmival_enum fie = {.format = &fmt};
	struct video_frmival actual = {.numerator = 1, .denominator = 15};
	struct video_control rate = {.id = VIDEO_CID_PIXEL_RATE};

	zassert_ok(video_set_format(dev, &fmt));
	zassert_ok(video_stream_start(dev, VIDEO_BUF_TYPE_OUTPUT));
	zassert_ok(video_stream_stop(dev, VIDEO_BUF_TYPE_OUTPUT));
#if DT_NODE_HAS_PROP(SENSOR, clocks)
	uint32_t hz = DT_PROP(DT_CLOCKS_CTLR(SENSOR), clock_frequency);

	zassert_ok(video_enum_frmival(dev, &fie));
	zassert_equal(fie.type, VIDEO_FRMIVAL_TYPE_DISCRETE);
	zassert_equal((uint64_t)fie.discrete.numerator * hz,
		      (uint64_t)2844 * 1968 * fie.discrete.denominator);
	zassert_ok(video_set_frmival(dev, &actual));
	zassert_equal(actual.numerator, fie.discrete.numerator);
	zassert_equal(actual.denominator, fie.discrete.denominator);
	actual = (struct video_frmival){0};
	zassert_ok(video_get_frmival(dev, &actual));
	zassert_equal(actual.numerator, fie.discrete.numerator);
	zassert_equal(actual.denominator, fie.discrete.denominator);
	zassert_ok(video_get_ctrl(dev, &rate));
	zassert_equal(rate.val64, hz);
#else
	zassert_equal(video_enum_frmival(dev, &fie), -ENOTSUP);
	zassert_equal(video_set_frmival(dev, &actual), -ENOTSUP);
	zassert_equal(video_get_frmival(dev, &actual), -ENOTSUP);
	zassert_equal(video_get_ctrl(dev, &rate), -ENOTSUP);
#endif
	fie.index = 1;
	zassert_equal(video_enum_frmival(dev, &fie), -EINVAL);
	fmt = (struct video_format){.type = VIDEO_BUF_TYPE_OUTPUT,
				    .pixelformat = VIDEO_PIX_FMT_RGB565,
				    .width = 160,
				    .height = 120};
	zassert_ok(video_set_format(dev, &fmt));
	zassert_ok(video_get_frmival(dev, &actual));
	zassert_equal(actual.numerator, 1);
	zassert_equal(actual.denominator, 30);
	zassert_ok(video_get_ctrl(dev, &rate));
	zassert_equal(rate.val64, 48000000);
}

ZTEST(ov5640_timing, test_jpeg_raw_mode_transitions)
{
	const struct device *dev = DEVICE_DT_GET(SENSOR);
	struct video_format raw = {.type = VIDEO_BUF_TYPE_OUTPUT,
				   .width = 160,
				   .height = 120,
				   .pixelformat = VIDEO_PIX_FMT_RGB565};
	struct video_format jpeg = {.type = VIDEO_BUF_TYPE_OUTPUT,
				    .width = 2592,
				    .height = 1944,
				    .pixelformat = VIDEO_PIX_FMT_JPEG};
	struct video_format out = {.type = VIDEO_BUF_TYPE_OUTPUT};

	zassert_ok(video_set_format(dev, &raw));
	for (int i = 0; i < 2; i++) {
		zassert_ok(video_set_format(dev, &jpeg));
		zassert_ok(video_get_format(dev, &out));
		zassert_equal(out.pixelformat, VIDEO_PIX_FMT_JPEG);
		zassert_equal(out.width, 2592);
		zassert_equal(out.height, 1944);
		zassert_equal(regs[0x3821] & BIT(5), BIT(5));
		zassert_equal(regs[0x4300], 0x30);
		zassert_equal(regs[0x4713], 0x02);
		zassert_equal(regs[0x3814], 0x11);
		zassert_equal(regs[0x3815], 0x11);

		zassert_ok(video_set_format(dev, &raw));
		zassert_ok(video_get_format(dev, &out));
		zassert_equal(out.pixelformat, VIDEO_PIX_FMT_RGB565);
		zassert_equal(out.width, 160);
		zassert_equal(out.height, 120);
		zassert_equal(regs[0x3821] & BIT(5), 0);
		zassert_equal(regs[0x4300], 0x6f);
		zassert_equal(regs[0x4713], 0x04);
		zassert_equal(regs[0x3814], 0x31);
		zassert_equal(regs[0x3815], 0x31);
	}
}

ZTEST(ov5640_timing, test_partial_mode_change_requires_format_replay)
{
	const struct device *dev = DEVICE_DT_GET(SENSOR);
	struct video_format raw = {.type = VIDEO_BUF_TYPE_OUTPUT,
				   .width = 160,
				   .height = 120,
				   .pixelformat = VIDEO_PIX_FMT_RGB565};
	struct video_format jpeg = {.type = VIDEO_BUF_TYPE_OUTPUT,
				    .width = 2592,
				    .height = 1944,
				    .pixelformat = VIDEO_PIX_FMT_JPEG};
	struct video_format out = {.type = VIDEO_BUF_TYPE_OUTPUT};
	struct video_frmival rate = {0};

	zassert_ok(video_set_format(dev, &raw));

	/* Fail late in JPEG mode programming, after the PLL has been updated. */
	reject_write = 0x4407;
	rejected = writes_after_error = 0;
	zassert_equal(video_set_format(dev, &jpeg), -EIO);
	zassert_true(rejected > 0);
	zassert_equal(writes_after_error, 0);
	zassert_equal(video_get_format(dev, &out), -EIO);
	zassert_equal(video_get_frmival(dev, &rate), -EIO);
	zassert_equal(video_stream_start(dev, VIDEO_BUF_TYPE_OUTPUT), -EIO);
	reject_write = 0;
	zassert_ok(video_set_format(dev, &raw));
	zassert_equal(regs[0x3821] & BIT(5), 0);
	zassert_ok(video_get_format(dev, &out));
	zassert_equal(out.pixelformat, VIDEO_PIX_FMT_RGB565);

	zassert_ok(video_set_format(dev, &jpeg));

	/* Fail while restoring uncompressed output from JPEG mode. */
	reject_write = 0x4520;
	rejected = writes_after_error = 0;
	zassert_equal(video_set_format(dev, &raw), -EIO);
	zassert_true(rejected > 0);
	zassert_equal(writes_after_error, 0);
	zassert_equal(video_get_format(dev, &out), -EIO);
	zassert_equal(video_get_frmival(dev, &rate), -EIO);
	zassert_equal(video_stream_start(dev, VIDEO_BUF_TYPE_OUTPUT), -EIO);
	reject_write = 0;
	zassert_ok(video_set_format(dev, &raw));
	zassert_ok(video_get_format(dev, &out));
	zassert_equal(out.pixelformat, VIDEO_PIX_FMT_RGB565);
	zassert_equal(regs[0x3821] & BIT(5), 0);
	zassert_ok(video_get_frmival(dev, &rate));
	zassert_equal(rate.denominator, 30);
	zassert_ok(video_stream_start(dev, VIDEO_BUF_TYPE_OUTPUT));
	zassert_ok(video_stream_stop(dev, VIDEO_BUF_TYPE_OUTPUT));
}

ZTEST(ov5640_timing, test_jpeg_quality_and_format_rejection)
{
	const struct device *dev = DEVICE_DT_GET(SENSOR);
	struct video_format raw = {.type = VIDEO_BUF_TYPE_OUTPUT,
				   .width = 160,
				   .height = 120,
				   .pixelformat = VIDEO_PIX_FMT_RGB565};
	struct video_format jpeg = {.type = VIDEO_BUF_TYPE_OUTPUT,
				    .width = 2592,
				    .height = 1944,
				    .pixelformat = VIDEO_PIX_FMT_JPEG};
	struct video_format invalid = jpeg;
	struct video_format out = {.type = VIDEO_BUF_TYPE_OUTPUT};
	struct video_control quality = {.id = VIDEO_CID_JPEG_COMPRESSION_QUALITY};

	zassert_ok(video_set_format(dev, &raw));
	quality.val = 100;
	zassert_ok(video_set_ctrl(dev, &quality));
	zassert_ok(video_set_format(dev, &jpeg));
	zassert_equal(regs[0x4407] & 0x3f, 0);

	quality.val = 1;
	zassert_ok(video_set_ctrl(dev, &quality));
	zassert_equal(regs[0x4407] & 0x3f, 63);
	zassert_ok(video_get_ctrl(dev, &quality));
	zassert_equal(quality.val, 1);

	quality.val = 101;
	zassert_equal(video_set_ctrl(dev, &quality), -ERANGE);
	zassert_equal(regs[0x4407] & 0x3f, 63);

	invalid.width = 640;
	invalid.height = 480;
	zassert_equal(video_set_format(dev, &invalid), -ENOTSUP);
	zassert_ok(video_get_format(dev, &out));
	zassert_equal(out.pixelformat, VIDEO_PIX_FMT_JPEG);
	zassert_equal(out.width, 2592);
	zassert_equal(out.height, 1944);

	zassert_ok(video_set_format(dev, &raw));
	zassert_ok(video_set_format(dev, &jpeg));
	zassert_equal(regs[0x4407] & 0x3f, 63);

	quality.val = 81;
	zassert_ok(video_set_ctrl(dev, &quality));
	zassert_ok(video_set_format(dev, &raw));
}

ZTEST(ov5640_timing, test_manual_exposure_clamped_on_mode_change)
{
	const struct device *dev = DEVICE_DT_GET(SENSOR);
	struct video_format jpeg = {.type = VIDEO_BUF_TYPE_OUTPUT,
				    .width = 2592,
				    .height = 1944,
				    .pixelformat = VIDEO_PIX_FMT_JPEG};
	struct video_format raw = {.type = VIDEO_BUF_TYPE_OUTPUT,
				   .width = 160,
				   .height = 120,
				   .pixelformat = VIDEO_PIX_FMT_RGB565};
	struct video_control automatic = {.id = VIDEO_CID_EXPOSURE_AUTO,
					  .val = VIDEO_EXPOSURE_AUTO};
	struct video_control exposure = {.id = VIDEO_CID_EXPOSURE, .val = 1500};

	zassert_ok(video_set_format(dev, &jpeg));
	zassert_ok(video_set_ctrl(dev, &automatic));

	/* Supply a valid auto-exposure sample for the auto-to-manual transition. */
	regs[0x3500] = 0;
	regs[0x3501] = 0x0a;
	regs[0x3502] = 0;
	automatic.val = VIDEO_EXPOSURE_MANUAL;
	zassert_ok(video_set_ctrl(dev, &automatic));
	zassert_equal(regs[0x3503] & BIT(0), BIT(0));

	zassert_ok(video_set_ctrl(dev, &exposure));
	zassert_equal(sys_get_be16(&regs[0x3501]), 1500U << 4);

	/* QQVGA VTS is 998 lines; leave the required four-line margin. */
	zassert_ok(video_set_format(dev, &raw));
	zassert_ok(video_get_ctrl(dev, &exposure));
	zassert_equal(exposure.val, 994);
	zassert_equal(sys_get_be16(&regs[0x3501]), 994U << 4);
	zassert_equal(regs[0x3503] & BIT(0), BIT(0));

	exposure.val = 995;
	zassert_equal(video_set_ctrl(dev, &exposure), -ERANGE);
	zassert_equal(sys_get_be16(&regs[0x3501]), 994U << 4);

	automatic.val = VIDEO_EXPOSURE_AUTO;
	zassert_ok(video_set_ctrl(dev, &automatic));
	zassert_equal(regs[0x3503] & BIT(0), 0);
}

ZTEST_SUITE(ov5640_timing, NULL, NULL, NULL, NULL, NULL);
