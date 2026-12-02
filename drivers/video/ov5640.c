/*
 * Copyright 2024 NXP
 * Copyright (c) 2025, Charles Dias
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The non-binned JPEG orientation register mapping references the
 * OpenMV-derived OV5640 driver in Espressif esp32-camera. The original
 * source carries the following MIT notice:
 *
 * Copyright (c) 2013/2014 Ibrahim Abdelkader <i.abdalkader@gmail.com>
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#define DT_DRV_COMPAT ovti_ov5640

#include <math.h>
#include <stdlib.h>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/video.h>
#include <zephyr/dt-bindings/video/video-interfaces.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/video/video.h>

#include "video_common.h"

LOG_MODULE_REGISTER(video_ov5640, CONFIG_VIDEO_LOG_LEVEL);

#define OV5640_REG8(addr)  ((addr) | VIDEO_REG_ADDR16_DATA8)
#define OV5640_REG16(addr) ((addr) | VIDEO_REG_ADDR16_DATA16_BE)

#define CHIP_ID_REG 0x300a
#define CHIP_ID_VAL 0x5640

#define SYS_CTRL0_REG     0x3008
#define SYS_CTRL0_SW_PWDN 0x42
#define SYS_CTRL0_SW_PWUP 0x02
#define SYS_CTRL0_SW_RST  0x82

#define SYS_RESET00_REG      0x3000
#define SYS_RESET02_REG      0x3002
#define SYS_CLK_ENABLE00_REG 0x3004
#define SYS_CLK_ENABLE02_REG 0x3006
#define IO_MIPI_CTRL00_REG   0x300e
#define SYSTEM_CONTROL1_REG  0x302e
#define SCCB_SYS_CTRL1_REG   0x3103
#define TIMING_TC_REG20_REG  0x3820
#define TIMING_TC_REG21_REG  0x3821
#define HZ5060_CTRL00_REG    0x3c00
#define HZ5060_CTRL01_REG    0x3c01
#define ISP_CTRL01_REG       0x5001
#define PRE_ISP_TEST_SET1    0x503d

#define SC_PLL_CTRL0_REG 0x3034
#define SC_PLL_CTRL1_REG 0x3035
#define SC_PLL_CTRL2_REG 0x3036
#define SC_PLL_CTRL3_REG 0x3037
#define SYS_ROOT_DIV_REG 0x3108
#define PCLK_PERIOD_REG  0x4837

#define TIMING_PCLK_DIV_REG  0x3824
#define FORMAT_CTRL00_REG    0x4300
#define JPEG_CTRL07_REG      0x4407
#define JPEG_ORIENTATION_REG 0x4514
#define REG4520              0x4520
#define VFIFO_CTRL0C_REG     0x460c
#define JPG_MODE_SELECT_REG  0x4713
#define DVP_CTRL1C_REG       0x471c
#define ISP_FORMAT_MUX_REG   0x501f

#define TIMING_HS      0x3800
#define TIMING_VS      0x3802
#define TIMING_HW      0x3804
#define TIMING_VH      0x3806
#define TIMING_DVPHO   0x3808
#define TIMING_DVPVO   0x380a
#define TIMING_HTS     0x380c
#define TIMING_VTS     0x380e
#define TIMING_HOFFSET 0x3810
#define TIMING_VOFFSET 0x3812
#define TIMING_X_INC   0x3814
#define TIMING_Y_INC   0x3815

#define AEC_PK_EXPOSURE  0x3500
#define AWB_R_GAIN       0x3400
#define AWB_G_GAIN       0x3402
#define AWB_B_GAIN       0x3404
#define AWB_MANUAL       0x3406
#define AEC_PK_REAL_GAIN 0x350a
#define AEC_PK_MANUAL    0x3503
#define AEC_CTRL00_REG   0x3a00
#define AEC_CTRL0F_REG   0x3a0f
#define AEC_CTRL10_REG   0x3a10
#define AEC_CTRL11_REG   0x3a11
#define AEC_CTRL1B_REG   0x3a1b
#define AEC_CTRL1E_REG   0x3a1e
#define AEC_CTRL1F_REG   0x3a1f

#define BLC_CTRL01_REG 0x4001
#define BLC_CTRL04_REG 0x4004
#define BLC_CTRL05_REG 0x4005

#define POLARITY_CTRL_REG 0x4740
#define POLARITY_PCLK_HIGH	BIT(5)
#define POLARITY_HSYNC_HIGH	BIT(1)
#define POLARITY_VSYNC_LOW	BIT(0)

#define AWB_CTRL00_REG 0x5180
#define AWB_CTRL01_REG 0x5181
#define AWB_CTRL02_REG 0x5182
#define AWB_CTRL03_REG 0x5183
#define AWB_CTRL04_REG 0x5184
#define AWB_CTRL05_REG 0x5185
#define AWB_CTRL17_REG 0x5191
#define AWB_CTRL18_REG 0x5192
#define AWB_CTRL19_REG 0x5193
#define AWB_CTRL20_REG 0x5194
#define AWB_CTRL21_REG 0x5195
#define AWB_CTRL22_REG 0x5196
#define AWB_CTRL23_REG 0x5197
#define AWB_CTRL30_REG 0x519e

#define SDE_CTRL0_REG  0x5580
#define SDE_CTRL1_REG  0x5581
#define SDE_CTRL2_REG  0x5582
#define SDE_CTRL3_REG  0x5583
#define SDE_CTRL4_REG  0x5584
#define SDE_CTRL5_REG  0x5585
#define SDE_CTRL6_REG  0x5586
#define SDE_CTRL7_REG  0x5587
#define SDE_CTRL8_REG  0x5588
#define SDE_CTRL9_REG  0x5589
#define SDE_CTRL10_REG 0x558a
#define SDE_CTRL11_REG 0x558b

#define DATA_ORDER_REG 0x4745

#define DEFAULT_MIPI_CHANNEL 0

#define PI 3.141592654

#define ABS(a, b) (a > b ? a - b : b - a)

#define PCLK_ROOT_DIV 1
#define SCLK2X_DIV    1
#define SCLK_DIV      2
#define PLL_ROOT_DIV  2
#define PLL_PRE_DIV   3
#define MIPI_BIT_MODE 0x08

/* Must be kept in ascending order */
enum ov5640_frame_rate {
	OV5640_15_FPS = 15,
	OV5640_30_FPS = 30,
	OV5640_60_FPS = 60,
};

struct ov5640_config {
	struct i2c_dt_spec i2c;
	uint32_t xclk_hz;
#if DT_ANY_INST_HAS_PROP_STATUS_OKAY(reset_gpios)
	struct gpio_dt_spec reset_gpio;
#endif
#if DT_ANY_INST_HAS_PROP_STATUS_OKAY(powerdown_gpios)
	struct gpio_dt_spec powerdown_gpio;
#endif
	int bus_type;
	int bus_width;
	int data_shift;
	bool pclk_sample;
	bool hsync_active;
	bool vsync_active;
};

struct ov5640_frmrate_config {
	uint8_t frmrate;
	uint8_t pllCtrl1;
	uint8_t pllCtrl2;
	uint32_t pixelrate;
};

struct ov5640_mode_config {
	uint16_t width;
	uint16_t height;
	uint16_t array_size_res_params;
	const struct video_reg16 *res_params;
	const struct ov5640_frmrate_config *frmrate_config;
	uint16_t max_frmrate;
	uint16_t def_frmrate;
};

enum ov5640_ctrl_idx {
	/* Gain auto-cluster: these two controls must stay adjacent, in this order */
	OV5640_CTRL_AUTO_GAIN,
	OV5640_CTRL_GAIN,
	/* Exposure and white balance auto-clusters must also stay adjacent. */
	OV5640_CTRL_AUTO_EXPOSURE,
	OV5640_CTRL_EXPOSURE,
	OV5640_CTRL_AUTO_WB,
	OV5640_CTRL_RED_BALANCE,
	OV5640_CTRL_BLUE_BALANCE,
	OV5640_CTRL_BRIGHTNESS,
	OV5640_CTRL_CONTRAST,
	OV5640_CTRL_HUE,
	OV5640_CTRL_SATURATION,
	OV5640_CTRL_HFLIP,
	OV5640_CTRL_VFLIP,
	OV5640_CTRL_LIGHT_FREQ,
	OV5640_CTRL_TEST_PATTERN,
	OV5640_CTRL_PIXEL_RATE,
	/* DVP-only control, keep last for CSI-2 registration. */
	OV5640_CTRL_JPEG_QUALITY,
	OV5640_CTRL_COUNT,
};

struct ov5640_data {
	struct video_ctrl ctrls[OV5640_CTRL_COUNT];
	struct video_format fmt;
	bool format_dirty;
	struct video_frmival cur_frmival;
	const struct ov5640_mode_config *cur_mode;
};

static const struct video_reg16 init_params_common[] = {
	/* Power down */
	{SYS_CTRL0_REG, SYS_CTRL0_SW_PWDN},

	/* System setting. */
	{SCCB_SYS_CTRL1_REG, 0x13},
	{SCCB_SYS_CTRL1_REG, 0x03},
	{SYS_RESET00_REG, 0x00},
	{SYS_CLK_ENABLE00_REG, 0xff},
	{SYS_RESET02_REG, 0x1c},
	{SYS_CLK_ENABLE02_REG, 0xc3},
	{SYSTEM_CONTROL1_REG, 0x08},
	{0x3618, 0x00},
	{0x3612, 0x29},
	{0x3708, 0x64},
	{0x3709, 0x52},
	{0x370c, 0x03},
	{TIMING_TC_REG20_REG, 0x41},
	{TIMING_TC_REG21_REG, 0x07},
	{0x3630, 0x36},
	{0x3631, 0x0e},
	{0x3632, 0xe2},
	{0x3633, 0x12},
	{0x3621, 0xe0},
	{0x3704, 0xa0},
	{0x3703, 0x5a},
	{0x3715, 0x78},
	{0x3717, 0x01},
	{0x370b, 0x60},
	{0x3705, 0x1a},
	{0x3905, 0x02},
	{0x3906, 0x10},
	{0x3901, 0x0a},
	{0x3731, 0x12},
	{0x3600, 0x08},
	{0x3601, 0x33},
	{0x302d, 0x60},
	{0x3620, 0x52},
	{0x371b, 0x20},
	{DVP_CTRL1C_REG, 0x50},
	{0x3a13, 0x43},
	{0x3a18, 0x00},
	{0x3a19, 0x7c},
	{0x3635, 0x13},
	{0x3636, 0x03},
	{0x3634, 0x40},
	{0x3622, 0x01},
	{HZ5060_CTRL01_REG, 0x00},
	{AEC_CTRL00_REG, 0x58},
	{BLC_CTRL01_REG, 0x02},
	{BLC_CTRL04_REG, 0x02},
	{BLC_CTRL05_REG, 0x1a},
	{ISP_CTRL01_REG, 0xa3},

	/* AEC */
	{AEC_CTRL0F_REG, 0x30},
	{AEC_CTRL10_REG, 0x28},
	{AEC_CTRL1B_REG, 0x30},
	{AEC_CTRL1E_REG, 0x26},
	{AEC_CTRL11_REG, 0x60},
	{AEC_CTRL1F_REG, 0x14},

	/* AWB */
	{AWB_CTRL00_REG, 0xff},
	{AWB_CTRL01_REG, 0xf2},
	{AWB_CTRL02_REG, 0x00},
	{AWB_CTRL03_REG, 0x14},
	{AWB_CTRL04_REG, 0x25},
	{AWB_CTRL05_REG, 0x24},
	{0x5186, 0x09},
	{0x5187, 0x09},
	{0x5188, 0x09},
	{0x5189, 0x88},
	{0x518a, 0x54},
	{0x518b, 0xee},
	{0x518c, 0xb2},
	{0x518d, 0x50},
	{0x518e, 0x34},
	{0x518f, 0x6b},
	{0x5190, 0x46},
	{AWB_CTRL17_REG, 0xf8},
	{AWB_CTRL18_REG, 0x04},
	{AWB_CTRL19_REG, 0x70},
	{AWB_CTRL20_REG, 0xf0},
	{AWB_CTRL21_REG, 0xf0},
	{AWB_CTRL22_REG, 0x03},
	{AWB_CTRL23_REG, 0x01},
	{0x5198, 0x04},
	{0x5199, 0x6c},
	{0x519a, 0x04},
	{0x519b, 0x00},
	{0x519c, 0x09},
	{0x519d, 0x2b},
	{AWB_CTRL30_REG, 0x38},

	/* Color Matrix */
	{0x5381, 0x1e},
	{0x5382, 0x5b},
	{0x5383, 0x08},
	{0x5384, 0x0a},
	{0x5385, 0x7e},
	{0x5386, 0x88},
	{0x5387, 0x7c},
	{0x5388, 0x6c},
	{0x5389, 0x10},
	{0x538a, 0x01},
	{0x538b, 0x98},

	/* Sharp */
	{0x5300, 0x08},
	{0x5301, 0x30},
	{0x5302, 0x10},
	{0x5303, 0x00},
	{0x5304, 0x08},
	{0x5305, 0x30},
	{0x5306, 0x08},
	{0x5307, 0x16},
	{0x5309, 0x08},
	{0x530a, 0x30},
	{0x530b, 0x04},
	{0x530c, 0x06},

	/* Gamma */
	{0x5480, 0x01},
	{0x5481, 0x08},
	{0x5482, 0x14},
	{0x5483, 0x28},
	{0x5484, 0x51},
	{0x5485, 0x65},
	{0x5486, 0x71},
	{0x5487, 0x7d},
	{0x5488, 0x87},
	{0x5489, 0x91},
	{0x548a, 0x9a},
	{0x548b, 0xaa},
	{0x548c, 0xb8},
	{0x548d, 0xcd},
	{0x548e, 0xdd},
	{0x548f, 0xea},
	{0x5490, 0x1d},

	/* UV adjust. */
	{SDE_CTRL0_REG, 0x02},
	{SDE_CTRL3_REG, 0x40},
	{SDE_CTRL4_REG, 0x10},
	{SDE_CTRL9_REG, 0x10},
	{SDE_CTRL10_REG, 0x00},
	{SDE_CTRL11_REG, 0xf8},

	/* Lens correction. */
	{0x5800, 0x23},
	{0x5801, 0x14},
	{0x5802, 0x0f},
	{0x5803, 0x0f},
	{0x5804, 0x12},
	{0x5805, 0x26},
	{0x5806, 0x0c},
	{0x5807, 0x08},
	{0x5808, 0x05},
	{0x5809, 0x05},
	{0x580a, 0x08},
	{0x580b, 0x0d},
	{0x580c, 0x08},
	{0x580d, 0x03},
	{0x580e, 0x00},
	{0x580f, 0x00},
	{0x5810, 0x03},
	{0x5811, 0x09},
	{0x5812, 0x07},
	{0x5813, 0x03},
	{0x5814, 0x00},
	{0x5815, 0x01},
	{0x5816, 0x03},
	{0x5817, 0x08},
	{0x5818, 0x0d},
	{0x5819, 0x08},
	{0x581a, 0x05},
	{0x581b, 0x06},
	{0x581c, 0x08},
	{0x581d, 0x0e},
	{0x581e, 0x29},
	{0x581f, 0x17},
	{0x5820, 0x11},
	{0x5821, 0x11},
	{0x5822, 0x15},
	{0x5823, 0x28},
	{0x5824, 0x46},
	{0x5825, 0x26},
	{0x5826, 0x08},
	{0x5827, 0x26},
	{0x5828, 0x64},
	{0x5829, 0x26},
	{0x582a, 0x24},
	{0x582b, 0x22},
	{0x582c, 0x24},
	{0x582d, 0x24},
	{0x582e, 0x06},
	{0x582f, 0x22},
	{0x5830, 0x40},
	{0x5831, 0x42},
	{0x5832, 0x24},
	{0x5833, 0x26},
	{0x5834, 0x24},
	{0x5835, 0x22},
	{0x5836, 0x22},
	{0x5837, 0x26},
	{0x5838, 0x44},
	{0x5839, 0x24},
	{0x583a, 0x26},
	{0x583b, 0x28},
	{0x583c, 0x42},
	{0x583d, 0xce},
	{0x5000, 0xa7},
};

static const struct video_reg16 init_params_dvp[] = {
	{0x4050, 0x6e},
	{0x4051, 0x8f},
	{0x3017, 0xff},
	{0x3018, 0xff},
	{0x302c, 0x02},
	{0x3630, 0x2e},
	{0x3a18, 0x00},
	{0x3a19, 0xf8},
	{0x3635, 0x1c},
	{0x3c04, 0x28},
	{0x3c05, 0x98},
	{0x3c06, 0x00},
	{0x3c07, 0x08},
	{0x3c08, 0x00},
	{0x3c09, 0x1c},
	{0x3c0a, 0x9c},
	{0x3c0b, 0x40},
	{0x3038, 0x00},
	{0x3039, 0x00},
	{HZ5060_CTRL01_REG, 0xb4},
	{HZ5060_CTRL00_REG, 0x04},
	{0x3a08, 0x00},
	{0x3a09, 0x93},
	{0x3a0e, 0x06},
	{0x3a0a, 0x00},
	{0x3a0b, 0x7b},
	{0x3a0d, 0x08},
	{AEC_CTRL00_REG, 0x38},
	{0x3a02, 0x05},
	{0x3a03, 0xc4},
	{0x3a14, 0x05},
	{0x3a15, 0xc4},
	{IO_MIPI_CTRL00_REG, 0x58},
	{SYSTEM_CONTROL1_REG, 0x00},
	{JPG_MODE_SELECT_REG, 0x04},
	{JPEG_CTRL07_REG, 0x04},
	{0x460b, 0x35},
	{0x3406, 0x01},
	{0x3400, 0x06},
	{0x3401, 0x80},
	{0x3402, 0x04},
	{0x3403, 0x00},
	{0x3404, 0x06},
	{0x3405, 0x00},
	{0x5688, 0x22},
	{0x5689, 0x22},
	{0x568a, 0x42},
	{0x568b, 0x24},
	{0x568c, 0x42},
	{0x568d, 0x24},
	{0x568e, 0x22},
	{0x568f, 0x22},
	{0x5025, 0x00},
	{0x3406, 0x00},
	{AEC_PK_MANUAL, 0x00},
	{0x3a02, 0x07},
	{0x3a03, 0xae},
	{0x3a08, 0x01},
	{0x3a09, 0x27},
	{0x3a0a, 0x00},
	{0x3a0b, 0xf6},
	{0x3a0e, 0x06},
	{0x3a0d, 0x08},
	{0x3a14, 0x07},
	{0x3a15, 0xae},
};

/*
 * Helper macro allow to fill-in a struct video_reg16, avoiding usage of struct video_reg
 * which would be most costly in code size in such case
 */
#define OV5640_REG16_DATA16_BE(addr, value)	\
	{(addr), ((value) & 0xff00) >> 8}, {(addr) + 1, (value) & 0x00ff}

static const struct video_reg16 qqvga_res_params[] = {
	OV5640_REG16_DATA16_BE(TIMING_HS, 16),
	OV5640_REG16_DATA16_BE(TIMING_VS, 14),
	OV5640_REG16_DATA16_BE(TIMING_HW, 2607),
	OV5640_REG16_DATA16_BE(TIMING_VH, 1957),
	OV5640_REG16_DATA16_BE(TIMING_DVPHO, 160),
	OV5640_REG16_DATA16_BE(TIMING_DVPVO, 120),
	OV5640_REG16_DATA16_BE(TIMING_HTS, 1600),
	OV5640_REG16_DATA16_BE(TIMING_VTS, 998),
	OV5640_REG16_DATA16_BE(TIMING_HOFFSET, 2),
	OV5640_REG16_DATA16_BE(TIMING_VOFFSET, 4),
	{TIMING_X_INC, 49}, {TIMING_Y_INC, 49},
};

static const struct video_reg16 qvga_res_params[] = {
	OV5640_REG16_DATA16_BE(TIMING_HS, 16),
	OV5640_REG16_DATA16_BE(TIMING_VS, 14),
	OV5640_REG16_DATA16_BE(TIMING_HW, 2607),
	OV5640_REG16_DATA16_BE(TIMING_VH, 1957),
	OV5640_REG16_DATA16_BE(TIMING_DVPHO, 320),
	OV5640_REG16_DATA16_BE(TIMING_DVPVO, 240),
	OV5640_REG16_DATA16_BE(TIMING_HTS, 1600),
	OV5640_REG16_DATA16_BE(TIMING_VTS, 1000),
	OV5640_REG16_DATA16_BE(TIMING_HOFFSET, 2),
	OV5640_REG16_DATA16_BE(TIMING_VOFFSET, 4),
	{TIMING_X_INC, 49}, {TIMING_Y_INC, 49},
};

static const struct video_reg16 wqvga_res_params[] = {
	OV5640_REG16_DATA16_BE(TIMING_HS, 8),
	OV5640_REG16_DATA16_BE(TIMING_VS, 2),
	OV5640_REG16_DATA16_BE(TIMING_HW, 2615),
	OV5640_REG16_DATA16_BE(TIMING_VH, 1953),
	OV5640_REG16_DATA16_BE(TIMING_DVPHO, 480),
	OV5640_REG16_DATA16_BE(TIMING_DVPVO, 272),
	OV5640_REG16_DATA16_BE(TIMING_HTS, 1556),
	OV5640_REG16_DATA16_BE(TIMING_VTS, 1000),
	OV5640_REG16_DATA16_BE(TIMING_HOFFSET, 4),
	OV5640_REG16_DATA16_BE(TIMING_VOFFSET, 121),
	{TIMING_X_INC, 49}, {TIMING_Y_INC, 49},
};

static const struct video_reg16 vga_res_params[] = {
	OV5640_REG16_DATA16_BE(TIMING_HS, 0),
	OV5640_REG16_DATA16_BE(TIMING_VS, 4),
	OV5640_REG16_DATA16_BE(TIMING_HW, 2623),
	OV5640_REG16_DATA16_BE(TIMING_VH, 1947),
	OV5640_REG16_DATA16_BE(TIMING_DVPHO, 640),
	OV5640_REG16_DATA16_BE(TIMING_DVPVO, 480),
	OV5640_REG16_DATA16_BE(TIMING_HTS, 1896),
	OV5640_REG16_DATA16_BE(TIMING_VTS, 984),
	OV5640_REG16_DATA16_BE(TIMING_HOFFSET, 16),
	OV5640_REG16_DATA16_BE(TIMING_VOFFSET, 6),
	{TIMING_X_INC, 49}, {TIMING_Y_INC, 49},
};

/* Full-array DVP timing, NXP AN13573 section 5.5.1. */
#define JPEG_5MP_HTS 2844U
#define JPEG_5MP_VTS 1968U

static const struct video_reg16 jpeg_5mp_res_params[] = {
	OV5640_REG16_DATA16_BE(TIMING_HS, 0),
	OV5640_REG16_DATA16_BE(TIMING_VS, 0),
	OV5640_REG16_DATA16_BE(TIMING_HW, 2623),
	OV5640_REG16_DATA16_BE(TIMING_VH, 1951),
	OV5640_REG16_DATA16_BE(TIMING_DVPHO, 2592),
	OV5640_REG16_DATA16_BE(TIMING_DVPVO, 1944),
	OV5640_REG16_DATA16_BE(TIMING_HTS, JPEG_5MP_HTS),
	OV5640_REG16_DATA16_BE(TIMING_VTS, JPEG_5MP_VTS),
	OV5640_REG16_DATA16_BE(TIMING_HOFFSET, 16),
	OV5640_REG16_DATA16_BE(TIMING_VOFFSET, 4),
	{TIMING_X_INC, 0x11},
	{TIMING_Y_INC, 0x11},
	{TIMING_TC_REG20_REG, 0x40},
	{TIMING_TC_REG21_REG, 0x06},
	{JPEG_ORIENTATION_REG, 0xbb},
	{REG4520, 0x10},
	{ISP_CTRL01_REG, 0x83},
};

/*
 * In this 8-bit mode SCLK = XVCLK * 96 / (3 * 4 * 2 * 2 * 2) = XVCLK.
 * The divisors are the PLL predivider, system divider, PLL root divider,
 * 8-bit clock divider and SCLK root divider (OV5640 clock tree).
 */
static const struct ov5640_frmrate_config dvp_jpeg_clock = {
	.pllCtrl1 = 0x41,
	.pllCtrl2 = 0x60,
};

static const struct video_reg16 hd_res_params[] = {
	OV5640_REG16_DATA16_BE(TIMING_HS, 0),
	OV5640_REG16_DATA16_BE(TIMING_VS, 250),
	OV5640_REG16_DATA16_BE(TIMING_HW, 2623),
	OV5640_REG16_DATA16_BE(TIMING_VH, 1705),
	OV5640_REG16_DATA16_BE(TIMING_DVPHO, 1280),
	OV5640_REG16_DATA16_BE(TIMING_DVPVO, 720),
	OV5640_REG16_DATA16_BE(TIMING_HTS, 1892),
	OV5640_REG16_DATA16_BE(TIMING_VTS, 740),
	OV5640_REG16_DATA16_BE(TIMING_HOFFSET, 16),
	OV5640_REG16_DATA16_BE(TIMING_VOFFSET, 4),
	{TIMING_X_INC, 49}, {TIMING_Y_INC, 49},
};

static const struct ov5640_frmrate_config csi2_hd_frmrate_params[] = {
	{15, 0x21, 0x2A, 24000000}, {30, 0x21, 0x54, 48000000}, {60, 0x11, 0x54, 96000000}};

static const struct ov5640_frmrate_config csi2_vga_frmrate_params[] = {
	{15, 0x22, 0x38, 24000000}, {30, 0x14, 0x38, 24000000}, {60, 0x14, 0x70, 48000000}};

static const struct ov5640_frmrate_config csi2_qvga_frmrate_params[] = {
	{15, 0x22, 0x30, 24000000}, {30, 0x14, 0x30, 24000000}, {60, 0x14, 0x60, 48000000}};

static const struct ov5640_frmrate_config csi2_qqvga_frmrate_params[] = {
	{15, 0x22, 0x30, 24000000}, {30, 0x14, 0x30, 24000000}, {60, 0x14, 0x60, 48000000}};

static const struct ov5640_mode_config csi2_modes[] = {
	{
		.width = 160,
		.height = 120,
		.array_size_res_params = ARRAY_SIZE(qqvga_res_params),
		.res_params = qqvga_res_params,
		.frmrate_config = csi2_qqvga_frmrate_params,
		.max_frmrate = OV5640_60_FPS,
		.def_frmrate = OV5640_30_FPS,
	},
	{
		.width = 320,
		.height = 240,
		.array_size_res_params = ARRAY_SIZE(qvga_res_params),
		.res_params = qvga_res_params,
		.frmrate_config = csi2_qvga_frmrate_params,
		.max_frmrate = OV5640_60_FPS,
		.def_frmrate = OV5640_30_FPS,
	},
	{
		.width = 640,
		.height = 480,
		.array_size_res_params = ARRAY_SIZE(vga_res_params),
		.res_params = vga_res_params,
		.frmrate_config = csi2_vga_frmrate_params,
		.max_frmrate = OV5640_60_FPS,
		.def_frmrate = OV5640_30_FPS,
	},
	{
		.width = 1280,
		.height = 720,
		.array_size_res_params = ARRAY_SIZE(hd_res_params),
		.res_params = hd_res_params,
		.frmrate_config = csi2_hd_frmrate_params,
		.max_frmrate = OV5640_60_FPS,
		.def_frmrate = OV5640_30_FPS,
	}};

/* Keep indices aligned with the per-mode PLL configuration tables. */
static const int ov5640_frame_rates[] = {OV5640_15_FPS, OV5640_30_FPS, OV5640_60_FPS};

static const struct ov5640_frmrate_config dvp_frmrate_params[] = {
	/* TODO - pixelrate value to be measured and fixed in DVP mode */
	{15, 0x41, 0x60, 24000000}, {30, 0x21, 0x60, 48000000}, {60, 0x11, 0x60, 96000000}};

static const struct ov5640_mode_config dvp_modes[] = {
	{
		.width = 160,
		.height = 120,
		.array_size_res_params = ARRAY_SIZE(qqvga_res_params),
		.res_params = qqvga_res_params,
		.frmrate_config = dvp_frmrate_params,
		.max_frmrate = OV5640_60_FPS,
		.def_frmrate = OV5640_30_FPS,
	},
	{
		.width = 320,
		.height = 240,
		.array_size_res_params = ARRAY_SIZE(qvga_res_params),
		.res_params = qvga_res_params,
		.frmrate_config = dvp_frmrate_params,
		.max_frmrate = OV5640_60_FPS,
		.def_frmrate = OV5640_30_FPS,
	},
	{
		.width = 480,
		.height = 272,
		.array_size_res_params = ARRAY_SIZE(wqvga_res_params),
		.res_params = wqvga_res_params,
		.frmrate_config = dvp_frmrate_params,
		.max_frmrate = OV5640_30_FPS,
		.def_frmrate = OV5640_30_FPS,
	},
	{
		.width = 2592,
		.height = 1944,
		.array_size_res_params = ARRAY_SIZE(jpeg_5mp_res_params),
		.res_params = jpeg_5mp_res_params,
		.frmrate_config = &dvp_jpeg_clock,
	}};

#define OV5640_VIDEO_FORMAT_CAP(width, height, format)                                             \
	{.pixelformat = (format),                                                                  \
	 .width_min = (width),                                                                     \
	 .width_max = (width),                                                                     \
	 .height_min = (height),                                                                   \
	 .height_max = (height),                                                                   \
	 .width_step = 0,                                                                          \
	 .height_step = 0}

static const struct video_format_cap csi2_fmts[] = {
	OV5640_VIDEO_FORMAT_CAP(1280, 720, VIDEO_PIX_FMT_RGB565),
	OV5640_VIDEO_FORMAT_CAP(1280, 720, VIDEO_PIX_FMT_YUYV),
	OV5640_VIDEO_FORMAT_CAP(640, 480, VIDEO_PIX_FMT_RGB565),
	OV5640_VIDEO_FORMAT_CAP(640, 480, VIDEO_PIX_FMT_YUYV),
	OV5640_VIDEO_FORMAT_CAP(320, 240, VIDEO_PIX_FMT_RGB565),
	OV5640_VIDEO_FORMAT_CAP(160, 120, VIDEO_PIX_FMT_RGB565),
	{0}};

static const struct video_format_cap dvp_fmts[] = {
	OV5640_VIDEO_FORMAT_CAP(160, 120, VIDEO_PIX_FMT_RGB565),
	OV5640_VIDEO_FORMAT_CAP(320, 240, VIDEO_PIX_FMT_RGB565),
	OV5640_VIDEO_FORMAT_CAP(480, 272, VIDEO_PIX_FMT_RGB565),
	OV5640_VIDEO_FORMAT_CAP(2592, 1944, VIDEO_PIX_FMT_JPEG),
	{0}};

static inline bool ov5640_is_dvp(const struct device *dev)
{
	const struct ov5640_config *cfg = dev->config;

	return cfg->bus_type == VIDEO_BUS_TYPE_PARALLEL;
}

static int ov5640_set_fmt_dvp(const struct ov5640_config *cfg)
{
	int ret = 0;

	ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(TIMING_TC_REG21_REG), 0x20, 0x00);

	if (ret) {
		LOG_ERR("Unable to configure REG: %d on DVP", TIMING_TC_REG21_REG);
		return ret;
	}

	ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(SYS_RESET02_REG), 0x1C, 0x1C);

	if (ret) {
		LOG_ERR("Unable to configure REG: %d on DVP", SYS_RESET02_REG);
		return ret;
	}

	ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(SYS_CLK_ENABLE02_REG), 0x28, 0x00);

	if (ret) {
		LOG_ERR("Unable to configure REG: %d on DVP", SYS_CLK_ENABLE02_REG);
		return ret;
	}

	return 0;
}

static struct video_frmival ov5640_jpeg_interval(const struct ov5640_config *cfg)
{
	uint32_t ticks = JPEG_5MP_HTS * JPEG_5MP_VTS;
	uint32_t divisor = sys_gcd(ticks, cfg->xclk_hz);

	return (struct video_frmival){
		.numerator = ticks / divisor,
		.denominator = cfg->xclk_hz / divisor,
	};
}

static int ov5640_program_frmival(const struct device *dev, struct video_frmival *frmival)
{
	const struct ov5640_config *cfg = dev->config;
	struct ov5640_data *drv_data = dev->data;
	const struct ov5640_frmrate_config *clock = drv_data->cur_mode->frmrate_config;
	struct video_frmival actual;
	uint32_t pixelrate;
	int ret;

	if (clock == &dvp_jpeg_clock) {
		actual = ov5640_jpeg_interval(cfg);
		pixelrate = cfg->xclk_hz;
	} else {
		uint32_t desired =
			DIV_ROUND_CLOSEST((uint64_t)frmival->denominator, frmival->numerator);
		size_t best = 0;

		for (size_t i = 1; i < ARRAY_SIZE(ov5640_frame_rates); i++) {
			if (ov5640_frame_rates[i] <= drv_data->cur_mode->max_frmrate &&
			    ABS(desired, ov5640_frame_rates[i]) <
				    ABS(desired, ov5640_frame_rates[best])) {
				best = i;
			}
		}

		clock = &clock[best];
		actual = (struct video_frmival){.numerator = 1, .denominator = clock->frmrate};
		pixelrate = clock->pixelrate;
	}

	struct video_reg16 frmrate_params[] = {{SC_PLL_CTRL1_REG, clock->pllCtrl1},
					       {SC_PLL_CTRL2_REG, clock->pllCtrl2},
					       {PCLK_PERIOD_REG, 0x0a}};

	ret = video_write_cci_multiregs16(&cfg->i2c, frmrate_params, ARRAY_SIZE(frmrate_params));
	if (ret) {
		goto fail;
	}
	ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(SC_PLL_CTRL0_REG), 0x0f, MIPI_BIT_MODE);
	if (ret) {
		goto fail;
	}
	ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(SC_PLL_CTRL3_REG), 0x1f,
				   (LOG2CEIL(PLL_ROOT_DIV) << 4) | (PLL_PRE_DIV & 0x07));
	if (ret) {
		goto fail;
	}
	ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(SYS_ROOT_DIV_REG), 0x3f,
				   ((LOG2CEIL(PCLK_ROOT_DIV) & 0x03) << 4) |
					   ((LOG2CEIL(SCLK2X_DIV) & 0x03) << 2) |
					   (LOG2CEIL(SCLK_DIV) & 0x03));
	if (ret) {
		goto fail;
	}

	drv_data->cur_frmival = actual;
	drv_data->ctrls[OV5640_CTRL_PIXEL_RATE].val64 = pixelrate;
	*frmival = actual;

	return 0;

fail:
	drv_data->format_dirty = true;
	LOG_ERR("Unable to set frame interval (%d)", ret);
	return ret;
}

static int ov5640_set_frmival(const struct device *dev, struct video_frmival *frmival)
{
	const struct ov5640_data *data = dev->data;

	if (data->format_dirty) {
		return -EIO;
	}

	if (frmival->numerator == 0U || frmival->denominator == 0U) {
		return -EINVAL;
	}
	if (data->cur_frmival.denominator == 0U) {
		return -ENOTSUP;
	}

	return ov5640_program_frmival(dev, frmival);
}

/*
 * The public quality factor increases with quality; the sensor's
 * six-bit quantization scale increases with compression.
 */
static int ov5640_set_jpeg_quality(const struct device *dev, int quality)
{
	const struct ov5640_config *cfg = dev->config;
	uint8_t qs = DIV_ROUND_CLOSEST((100 - quality) * 63, 99);

	return video_write_cci_reg(&cfg->i2c, OV5640_REG8(JPEG_CTRL07_REG), qs);
}

/* Full-sensor non-binned DVP readout orientation. */
static int ov5640_set_jpeg_orientation(const struct device *dev)
{
	const struct ov5640_config *cfg = dev->config;
	uint32_t reg20, reg21;
	int ret;

	ret = video_read_cci_reg(&cfg->i2c, OV5640_REG8(TIMING_TC_REG20_REG), &reg20);
	if (ret) {
		return ret;
	}
	ret = video_read_cci_reg(&cfg->i2c, OV5640_REG8(TIMING_TC_REG21_REG), &reg21);
	if (ret) {
		return ret;
	}

	/*
	 * HFLIP is relative to the default mirrored readout.
	 * Non-binned mapping follows OV5640 set_image_options() in
	 * Espressif esp32-camera (commit f5257073e2a41c945eb618570a76063b8e4eed18,
	 * sensors/ov5640.c).
	 */
	return video_write_cci_reg(&cfg->i2c, OV5640_REG8(JPEG_ORIENTATION_REG),
				   (reg20 & BIT(1)) ? 0x00 : ((reg21 & BIT(1)) ? 0xbb : 0x88));
}

static int ov5640_set_fmt_jpeg(const struct device *dev)
{
	const struct ov5640_config *cfg = dev->config;
	struct ov5640_data *drv_data = dev->data;
	static const struct video_reg16 jpeg_params[] = {
		{ISP_FORMAT_MUX_REG, 0x00},
		{FORMAT_CTRL00_REG, 0x30},
		{SYS_RESET02_REG, 0x00},
		{SYS_CLK_ENABLE02_REG, 0xff},
		{DVP_CTRL1C_REG, 0x50},
		{JPG_MODE_SELECT_REG, 0x02},
		/* Conservative DVP JPEG pixel-clock divider. */
		{TIMING_PCLK_DIV_REG, 0x08},
		{VFIFO_CTRL0C_REG, 0x22},
	};
	int ret;

	ret = video_write_cci_multiregs16(&cfg->i2c, jpeg_params, ARRAY_SIZE(jpeg_params));
	if (ret) {
		return ret;
	}
	ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(TIMING_TC_REG21_REG), BIT(5), BIT(5));
	if (ret) {
		return ret;
	}
	ret = ov5640_set_jpeg_quality(dev, drv_data->ctrls[OV5640_CTRL_JPEG_QUALITY].val);
	if (ret) {
		return ret;
	}
	ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(TIMING_TC_REG21_REG), BIT(2) | BIT(1),
				   drv_data->ctrls[OV5640_CTRL_HFLIP].val ? 0 : BIT(2) | BIT(1));
	if (ret) {
		return ret;
	}
	ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(TIMING_TC_REG20_REG), BIT(2) | BIT(1),
				   drv_data->ctrls[OV5640_CTRL_VFLIP].val ? BIT(2) | BIT(1) : 0);
	if (ret) {
		return ret;
	}

	return ov5640_set_jpeg_orientation(dev);
}

static int ov5640_restore_dvp_rgb(const struct device *dev)
{
	const struct ov5640_config *cfg = dev->config;
	struct ov5640_data *data = dev->data;
	const struct video_reg16 rgb_params[] = {
		{SYS_RESET02_REG, 0x1c},
		{SYS_CLK_ENABLE02_REG, 0xc3},
		{DVP_CTRL1C_REG, 0x50},
		{JPG_MODE_SELECT_REG, 0x04},
		{TIMING_TC_REG20_REG, data->ctrls[OV5640_CTRL_VFLIP].val ? 0x47 : 0x41},
		{TIMING_TC_REG21_REG, data->ctrls[OV5640_CTRL_HFLIP].val ? 0x01 : 0x07},
		{JPEG_ORIENTATION_REG, 0x00},
		{REG4520, 0x00},
	};
	int ret;

	ret = video_write_cci_multiregs16(&cfg->i2c, rgb_params, ARRAY_SIZE(rgb_params));
	if (ret) {
		return ret;
	}

	return video_modify_cci_reg(&cfg->i2c, OV5640_REG8(ISP_CTRL01_REG), BIT(5), BIT(5));
}

static int ov5640_set_ctrl_exposure(const struct device *dev);

static int ov5640_update_exposure_range(const struct device *dev)
{
	const struct ov5640_config *cfg = dev->config;
	struct ov5640_data *data = dev->data;
	struct video_ctrl *exposure = &data->ctrls[OV5640_CTRL_EXPOSURE];
	uint32_t vts;
	int32_t max;
	int32_t old;
	int ret;

	ret = video_read_cci_reg(&cfg->i2c, OV5640_REG16(TIMING_VTS), &vts);
	if (ret) {
		return ret;
	}
	if (vts <= 4) {
		return -ERANGE;
	}

	max = vts - 4;
	if (data->ctrls[OV5640_CTRL_AUTO_EXPOSURE].val == VIDEO_EXPOSURE_MANUAL &&
	    exposure->val > max) {
		old = exposure->val;
		exposure->val = max;
		ret = ov5640_set_ctrl_exposure(dev);
		if (ret) {
			exposure->val = old;
			return ret;
		}
	}

	exposure->range.max = max;
	return 0;
}

static int ov5640_set_fmt(const struct device *dev, struct video_format *fmt)
{
	struct ov5640_data *drv_data = dev->data;
	const struct ov5640_config *cfg = dev->config;
	int ret;
	size_t i, cap_index;
	bool restore_raw =
		drv_data->fmt.pixelformat == VIDEO_PIX_FMT_JPEG || drv_data->format_dirty;
	struct video_frmival def_frmival;
	const struct video_format_cap *fmts;
	const struct ov5640_mode_config *modes;
	size_t array_size_modes;

	if (ov5640_is_dvp(dev)) {
		fmts = dvp_fmts;
		modes = dvp_modes;
		array_size_modes = ARRAY_SIZE(dvp_modes);
	} else {
		fmts = csi2_fmts;
		modes = csi2_modes;
		array_size_modes = ARRAY_SIZE(csi2_modes);
	}

	ret = video_format_caps_index(fmts, fmt, &cap_index);
	if (ret) {
		LOG_ERR("Unsupported pixel format or resolution");
		return -ENOTSUP;
	}

	/* Pitch and size are receiver metadata, not sensor mode parameters. */
	if (!drv_data->format_dirty && drv_data->fmt.pixelformat == fmt->pixelformat &&
	    drv_data->fmt.width == fmt->width && drv_data->fmt.height == fmt->height) {
		drv_data->fmt = *fmt;
		return 0;
	}

	/* A partial register update invalidates the previously cached format. */
	drv_data->format_dirty = true;

	/* Set resolution */
	for (i = 0; i < array_size_modes; i++) {
		if (fmt->width != modes[i].width || fmt->height != modes[i].height) {
			continue;
		}

		ret = video_write_cci_multiregs16(&cfg->i2c, modes[i].res_params,
						  modes[i].array_size_res_params);
		if (ret) {
			LOG_ERR("Unable to set resolution parameters");
			return ret;
		}

		/* In all resolution except HD, set DVP PCLK divider in manual mode */
		if (fmt->width != 1280 || fmt->height != 720) {
			struct video_reg16 pclk_divider[] = {
				{TIMING_PCLK_DIV_REG, 0x02},
				{VFIFO_CTRL0C_REG, 0x22},
			};

			ret = video_write_cci_multiregs16(&cfg->i2c, pclk_divider,
							  ARRAY_SIZE(pclk_divider));
		} else {
			struct video_reg16 pclk_divider[] = {
				{TIMING_PCLK_DIV_REG, 0x04},
				{VFIFO_CTRL0C_REG, 0x20},
			};

			ret = video_write_cci_multiregs16(&cfg->i2c, pclk_divider,
							  ARRAY_SIZE(pclk_divider));
		}
		if (ret) {
			LOG_ERR("Unable to set resolution parameters");
			return ret;
		}

		drv_data->cur_mode = &modes[i];
		break;
	}

	if (i == array_size_modes) {
		return -ENOTSUP;
	}

	/* Set pixel format */
	struct video_reg16 fmt_params[] = {
		{FORMAT_CTRL00_REG, 0x6f},
		{ISP_FORMAT_MUX_REG, 0x01},
	};

	if (fmt->pixelformat == VIDEO_PIX_FMT_YUYV) {
		fmt_params[0].data = 0x3f;
		fmt_params[1].data = 0x00;
	}

	ret = video_write_cci_multiregs16(&cfg->i2c, fmt_params, ARRAY_SIZE(fmt_params));
	if (ret) {
		LOG_ERR("Unable to set pixel format");
		return ret;
	}

	if (ov5640_is_dvp(dev)) {
		ret = ov5640_set_fmt_dvp(cfg);
		if (ret) {
			LOG_ERR("Unable to set DVP specific format");
			return ret;
		}
	}

	/* Set frame rate */
	def_frmival.denominator = drv_data->cur_mode->def_frmrate;
	def_frmival.numerator = 1;

	ret = ov5640_program_frmival(dev, &def_frmival);
	if (ret) {
		return ret;
	}
	if (fmt->pixelformat == VIDEO_PIX_FMT_JPEG) {
		ret = ov5640_set_fmt_jpeg(dev);
	} else if (restore_raw && ov5640_is_dvp(dev)) {
		ret = ov5640_restore_dvp_rgb(dev);
	}
	if (ret) {
		return ret;
	}

	ret = ov5640_update_exposure_range(dev);
	if (ret) {
		return ret;
	}

	drv_data->fmt = *fmt;
	drv_data->format_dirty = false;
	return 0;
}

static int ov5640_get_fmt(const struct device *dev, struct video_format *fmt)
{
	struct ov5640_data *drv_data = dev->data;

	if (drv_data->format_dirty) {
		return -EIO;
	}

	*fmt = drv_data->fmt;

	return 0;
}

static int ov5640_get_caps(const struct device *dev, struct video_caps *caps)
{
	caps->format_caps = ov5640_is_dvp(dev) ? dvp_fmts : csi2_fmts;
	return 0;
}

static int ov5640_set_stream(const struct device *dev, bool enable, enum video_buf_type type)
{
	const struct ov5640_config *cfg = dev->config;
	struct ov5640_data *data = dev->data;

	if (enable && data->format_dirty) {
		return -EIO;
	}

	if (!ov5640_is_dvp(dev)) {
		/* Power up / down MIPI PHY HS Tx & LP Rx in 2 data lanes mode */
		int ret = video_write_cci_reg(&cfg->i2c, OV5640_REG8(IO_MIPI_CTRL00_REG),
					      enable ? 0x45 : 0x40);
		if (ret) {
			LOG_ERR("Unable to power up / down MIPI PHY");
			return ret;
		}
	}

	return video_write_cci_reg(&cfg->i2c, OV5640_REG8(SYS_CTRL0_REG),
				   enable ? SYS_CTRL0_SW_PWUP : SYS_CTRL0_SW_PWDN);
}

#define TEST_PATTERN_ENABLE  BIT(7)
#define TEST_PATTERN_ROLLING BIT(6)
#define TEST_PATTERN_BAR     (0 << 0)
#define TEST_PATTERN_SQUARE  (2 << 0)

static const uint8_t test_pattern_val[] = {
	0,
	TEST_PATTERN_ENABLE | TEST_PATTERN_BAR | (1 << 2),
	TEST_PATTERN_ENABLE | TEST_PATTERN_BAR | (1 << 2) | TEST_PATTERN_ROLLING,
	TEST_PATTERN_ENABLE | TEST_PATTERN_SQUARE,
	TEST_PATTERN_ENABLE | TEST_PATTERN_SQUARE | TEST_PATTERN_ROLLING,
};

static const char *const test_pattern_menu[] = {
	"Disabled",
	"Color bars",
	"Color bars with rolling bar",
	"Color squares",
	"Color squares with rolling bar",
	NULL
};

static int ov5640_set_ctrl_test_pattern(const struct device *dev, int value)
{
	const struct ov5640_config *cfg = dev->config;

	return video_write_cci_reg(&cfg->i2c, OV5640_REG8(PRE_ISP_TEST_SET1),
				   test_pattern_val[value]);
}

static int ov5640_set_ctrl_hue(const struct device *dev, int value)
{
	const struct ov5640_config *cfg = dev->config;
	int cos_coef, sin_coef, sign = 0;

	double rad_val = value * PI / 180.0;
	int ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(SDE_CTRL0_REG), BIT(0), BIT(0));

	if (ret) {
		return ret;
	}

	cos_coef = round(cos(rad_val) * 128);
	sin_coef = round(sin(rad_val) * 128);

	if (0 <= value && value < 90) {
		sign = 0x01;
	} else if (90 <= value && value < 180) {
		sign = 0x31;
	} else if (180 <= value && value < 270) {
		sign = 0x32;
	} else if (270 <= value && value < 360) {
		sign = 0x02;
	}

	struct video_reg16 hue_params[] = {{SDE_CTRL1_REG, abs(cos_coef) & 0xFF},
					   {SDE_CTRL2_REG, abs(sin_coef) & 0xFF}};

	ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(SDE_CTRL8_REG), 0x7F, sign);
	if (ret < 0) {
		return ret;
	}

	return video_write_cci_multiregs16(&cfg->i2c, hue_params, ARRAY_SIZE(hue_params));
}

static int ov5640_set_ctrl_saturation(const struct device *dev, int value)
{
	const struct ov5640_config *cfg = dev->config;

	struct video_reg16 saturation_params[] = {{SDE_CTRL3_REG, value}, {SDE_CTRL4_REG, value}};
	int ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(SDE_CTRL8_REG), BIT(6) | BIT(0),
				       BIT(6) | BIT(0));

	if (ret) {
		return ret;
	}

	return video_write_cci_multiregs16(&cfg->i2c, saturation_params,
					   ARRAY_SIZE(saturation_params));
}

static int ov5640_set_ctrl_brightness(const struct device *dev, int value)
{
	const struct ov5640_config *cfg = dev->config;

	int ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(SDE_CTRL0_REG), BIT(2), BIT(2));

	if (ret) {
		return ret;
	}

	ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(SDE_CTRL8_REG), BIT(3),
				   value >= 0 ? 0 : BIT(3));
	if (ret < 0) {
		return ret;
	}

	return video_write_cci_reg(&cfg->i2c, OV5640_REG8(SDE_CTRL7_REG), (abs(value) << 4) & 0xf0);
}

static int ov5640_set_ctrl_contrast(const struct device *dev, int value)
{
	const struct ov5640_config *cfg = dev->config;

	int ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(SDE_CTRL0_REG), BIT(2), BIT(2));

	if (ret) {
		return ret;
	}

	ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(SDE_CTRL6_REG), BIT(2),
				   value >= 0 ? 0 : BIT(2));
	if (ret < 0) {
		return ret;
	}

	return video_write_cci_reg(&cfg->i2c, OV5640_REG8(SDE_CTRL6_REG), value & 0xff);
}

static int ov5640_set_ctrl_gain(const struct device *dev)
{
	const struct ov5640_config *cfg = dev->config;
	struct ov5640_data *drv_data = dev->data;
	struct video_ctrl *ctrls = drv_data->ctrls;

	int ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(AEC_PK_MANUAL), BIT(1),
				       ctrls[OV5640_CTRL_AUTO_GAIN].val ? 0 : BIT(1));

	if (ret) {
		return ret;
	}

	if (!ctrls[OV5640_CTRL_AUTO_GAIN].val) {
		ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(AEC_PK_REAL_GAIN), 0x03,
					   (ctrls[OV5640_CTRL_GAIN].val >> 8) & 0x03);
		if (ret) {
			return ret;
		}

		ret = video_write_cci_reg(&cfg->i2c, OV5640_REG8(AEC_PK_REAL_GAIN) + 1,
					  ctrls[OV5640_CTRL_GAIN].val & 0xff);
	}

	return ret;
}

static int ov5640_set_ctrl_hflip(const struct device *dev, int value)
{
	const struct ov5640_config *cfg = dev->config;
	struct ov5640_data *data = dev->data;
	int ret;

	ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(TIMING_TC_REG21_REG), BIT(2) | BIT(1),
				   value ? 0 : BIT(2) | BIT(1));
	if (!ret && data->fmt.pixelformat == VIDEO_PIX_FMT_JPEG) {
		ret = ov5640_set_jpeg_orientation(dev);
	}
	return ret;
}

static int ov5640_set_ctrl_vflip(const struct device *dev, int value)
{
	const struct ov5640_config *cfg = dev->config;
	struct ov5640_data *data = dev->data;
	int ret;

	ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(TIMING_TC_REG20_REG), BIT(2) | BIT(1),
				   value ? BIT(2) | BIT(1) : 0);
	if (!ret && data->fmt.pixelformat == VIDEO_PIX_FMT_JPEG) {
		ret = ov5640_set_jpeg_orientation(dev);
	}
	return ret;
}

static int ov5640_set_ctrl_power_line_freq(const struct device *dev, int value)
{
	const struct ov5640_config *cfg = dev->config;
	int ret;

	switch (value) {
	case VIDEO_CID_POWER_LINE_FREQUENCY_AUTO:
		ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(HZ5060_CTRL01_REG), BIT(7), 0);
		return ret;
	case VIDEO_CID_POWER_LINE_FREQUENCY_50HZ:
		ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(HZ5060_CTRL00_REG), BIT(2),
					   BIT(2));
		break;
	case VIDEO_CID_POWER_LINE_FREQUENCY_60HZ:
		ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(HZ5060_CTRL00_REG), BIT(2), 0);
		break;
	default:
		return -EINVAL;
	}

	if (ret) {
		return ret;
	}

	return video_modify_cci_reg(&cfg->i2c, OV5640_REG8(HZ5060_CTRL01_REG), BIT(7), BIT(7));
}

/* VIDEO_CID_EXPOSURE is in sensor lines, not 100-us units. */
static int ov5640_set_ctrl_exposure(const struct device *dev)
{
	const struct ov5640_config *cfg = dev->config;
	struct ov5640_data *data = dev->data;
	struct video_ctrl *ctrls = data->ctrls;
	uint32_t vts, exposure;
	int ret;

	if (ctrls[OV5640_CTRL_AUTO_EXPOSURE].val == VIDEO_EXPOSURE_AUTO) {
		return video_modify_cci_reg(&cfg->i2c, OV5640_REG8(AEC_PK_MANUAL), BIT(0), 0);
	}

	ret = video_read_cci_reg(&cfg->i2c, OV5640_REG16(TIMING_VTS), &vts);
	if (ret) {
		return ret;
	}
	if (vts <= 4 || ctrls[OV5640_CTRL_EXPOSURE].val > (int32_t)vts - 4) {
		return -ERANGE;
	}

	exposure = (uint32_t)ctrls[OV5640_CTRL_EXPOSURE].val << 4;
	ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(AEC_PK_MANUAL), BIT(0), BIT(0));
	if (ret) {
		return ret;
	}
	ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(AEC_PK_EXPOSURE), 0x0f, exposure >> 16);
	if (ret) {
		return ret;
	}
	return video_write_cci_reg(&cfg->i2c, OV5640_REG16(AEC_PK_EXPOSURE + 1), exposure & 0xffff);
}

static int ov5640_set_wb_gain(const struct ov5640_config *cfg, uint16_t reg, uint32_t gain)
{
	int ret;

	ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(reg), 0x0f, gain >> 8);
	if (ret) {
		return ret;
	}
	return video_write_cci_reg(&cfg->i2c, OV5640_REG8(reg + 1), gain & 0xff);
}

static int ov5640_set_ctrl_wb(const struct device *dev)
{
	const struct ov5640_config *cfg = dev->config;
	struct ov5640_data *data = dev->data;
	struct video_ctrl *ctrls = data->ctrls;
	int ret;

	ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(ISP_CTRL01_REG), BIT(0), BIT(0));
	if (ret) {
		return ret;
	}
	ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(AWB_CTRL22_REG), BIT(5), 0);
	if (ret) {
		return ret;
	}
	ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(AWB_MANUAL), BIT(0),
				   ctrls[OV5640_CTRL_AUTO_WB].val ? 0 : BIT(0));
	if (ret || ctrls[OV5640_CTRL_AUTO_WB].val) {
		return ret;
	}

	/* Q10 ratios, with green fixed at unity in manual mode. */
	ret = ov5640_set_wb_gain(cfg, AWB_R_GAIN, ctrls[OV5640_CTRL_RED_BALANCE].val);
	if (ret) {
		return ret;
	}
	ret = ov5640_set_wb_gain(cfg, AWB_G_GAIN, 1024);
	if (ret) {
		return ret;
	}
	return ov5640_set_wb_gain(cfg, AWB_B_GAIN, ctrls[OV5640_CTRL_BLUE_BALANCE].val);
}

static int ov5640_set_ctrl(const struct device *dev, uint32_t id)
{
	struct ov5640_data *drv_data = dev->data;
	struct video_ctrl *ctrls = drv_data->ctrls;

	switch (id) {
	case VIDEO_CID_TEST_PATTERN:
		return ov5640_set_ctrl_test_pattern(dev, ctrls[OV5640_CTRL_TEST_PATTERN].val);
	case VIDEO_CID_HUE:
		return ov5640_set_ctrl_hue(dev, ctrls[OV5640_CTRL_HUE].val);
	case VIDEO_CID_SATURATION:
		return ov5640_set_ctrl_saturation(dev, ctrls[OV5640_CTRL_SATURATION].val);
	case VIDEO_CID_BRIGHTNESS:
		return ov5640_set_ctrl_brightness(dev, ctrls[OV5640_CTRL_BRIGHTNESS].val);
	case VIDEO_CID_CONTRAST:
		return ov5640_set_ctrl_contrast(dev, ctrls[OV5640_CTRL_CONTRAST].val);
	case VIDEO_CID_AUTOGAIN:
		return ov5640_set_ctrl_gain(dev);
	case VIDEO_CID_EXPOSURE_AUTO:
		return ov5640_set_ctrl_exposure(dev);
	case VIDEO_CID_AUTO_WHITE_BALANCE:
		return ov5640_set_ctrl_wb(dev);
	case VIDEO_CID_HFLIP:
		return ov5640_set_ctrl_hflip(dev, ctrls[OV5640_CTRL_HFLIP].val);
	case VIDEO_CID_VFLIP:
		return ov5640_set_ctrl_vflip(dev, ctrls[OV5640_CTRL_VFLIP].val);
	case VIDEO_CID_POWER_LINE_FREQUENCY:
		return ov5640_set_ctrl_power_line_freq(dev, ctrls[OV5640_CTRL_LIGHT_FREQ].val);
	case VIDEO_CID_JPEG_COMPRESSION_QUALITY:
		if (drv_data->fmt.pixelformat == VIDEO_PIX_FMT_JPEG) {
			return ov5640_set_jpeg_quality(dev, ctrls[OV5640_CTRL_JPEG_QUALITY].val);
		}
		return 0;
	default:
		return -ENOTSUP;
	}
}

static int ov5640_get_gain(const struct device *dev)
{
	int ret;
	uint32_t gain;
	const struct ov5640_config *cfg = dev->config;

	ret = video_read_cci_reg(&cfg->i2c, OV5640_REG16(AEC_PK_REAL_GAIN), &gain);
	if (ret) {
		return ret;
	}

	return (int)(gain & 0x3ff);
}

static int ov5640_get_exposure(const struct device *dev)
{
	const struct ov5640_config *cfg = dev->config;
	const struct ov5640_data *data = dev->data;
	uint32_t exposure, vts, max;
	int ret;

	ret = video_read_cci_reg(&cfg->i2c, AEC_PK_EXPOSURE | VIDEO_REG_ADDR16_DATA24_BE,
				 &exposure);
	if (ret) {
		return ret;
	}
	ret = video_read_cci_reg(&cfg->i2c, OV5640_REG16(TIMING_VTS), &vts);
	if (ret) {
		return ret;
	}
	if (vts <= 4) {
		return -ERANGE;
	}
	/* Keep the auto-to-manual snapshot within the writable range. */
	max = MIN(vts - 4, (uint32_t)data->ctrls[OV5640_CTRL_EXPOSURE].range.max);

	return CLAMP((exposure & 0xfffff) >> 4, 1U, max);
}

static int ov5640_get_wb(const struct device *dev)
{
	const struct ov5640_config *cfg = dev->config;
	struct ov5640_data *data = dev->data;
	uint32_t red, green, blue;
	int ret;

	ret = video_read_cci_reg(&cfg->i2c, OV5640_REG16(AWB_R_GAIN), &red);
	if (ret) {
		return ret;
	}
	ret = video_read_cci_reg(&cfg->i2c, OV5640_REG16(AWB_G_GAIN), &green);
	if (ret) {
		return ret;
	}
	ret = video_read_cci_reg(&cfg->i2c, OV5640_REG16(AWB_B_GAIN), &blue);
	if (ret) {
		return ret;
	}
	green &= 0xfff;
	if (!green) {
		return -EIO;
	}
	data->ctrls[OV5640_CTRL_RED_BALANCE].val =
		CLAMP(DIV_ROUND_CLOSEST((red & 0xfff) * 1024U, green), 1U, 4095U);
	data->ctrls[OV5640_CTRL_BLUE_BALANCE].val =
		CLAMP(DIV_ROUND_CLOSEST((blue & 0xfff) * 1024U, green), 1U, 4095U);
	return 0;
}

static int ov5640_get_volatile_ctrl(const struct device *dev, uint32_t id)
{
	int val;
	struct ov5640_data *drv_data = dev->data;
	struct video_ctrl *ctrls = drv_data->ctrls;

	switch (id) {
	case VIDEO_CID_PIXEL_RATE:
		if (drv_data->format_dirty) {
			return -EIO;
		}
		return ctrls[OV5640_CTRL_PIXEL_RATE].val64 != 0 ? 0 : -ENOTSUP;
	case VIDEO_CID_AUTOGAIN:
		val = ov5640_get_gain(dev);
		if (val < 0) {
			return val;
		}
		ctrls[OV5640_CTRL_GAIN].val = val;
		break;
	case VIDEO_CID_EXPOSURE_AUTO:
		val = ov5640_get_exposure(dev);
		if (val < 0) {
			return val;
		}
		ctrls[OV5640_CTRL_EXPOSURE].val = val;
		break;
	case VIDEO_CID_AUTO_WHITE_BALANCE:
		return ov5640_get_wb(dev);
	}

	return 0;
}

static int ov5640_get_frmival(const struct device *dev, struct video_frmival *frmival)
{
	struct ov5640_data *drv_data = dev->data;

	if (drv_data->format_dirty) {
		return -EIO;
	}

	if (drv_data->cur_frmival.denominator == 0U) {
		return -ENOTSUP;
	}

	*frmival = drv_data->cur_frmival;

	return 0;
}

static int ov5640_enum_frmival(const struct device *dev, struct video_frmival_enum *fie)
{
	const struct video_format_cap *fmts;
	const struct ov5640_mode_config *modes;
	size_t array_size_modes;
	size_t i, cap_index;

	if (ov5640_is_dvp(dev)) {
		fmts = dvp_fmts;
		modes = dvp_modes;
		array_size_modes = ARRAY_SIZE(dvp_modes);
	} else {
		fmts = csi2_fmts;
		modes = csi2_modes;
		array_size_modes = ARRAY_SIZE(csi2_modes);
	}

	if (video_format_caps_index(fmts, fie->format, &cap_index)) {
		return -EINVAL;
	}

	if (fie->format->pixelformat == VIDEO_PIX_FMT_JPEG) {
		struct video_frmival interval = ov5640_jpeg_interval(dev->config);

		if (fie->index != 0U) {
			return -EINVAL;
		}
		if (interval.denominator == 0U) {
			return -ENOTSUP;
		}
		fie->type = VIDEO_FRMIVAL_TYPE_DISCRETE;
		fie->discrete = interval;
		return 0;
	}

	for (i = 0; i < array_size_modes; i++) {
		if (fie->format->width == modes[i].width &&
		    fie->format->height == modes[i].height) {
			break;
		}
	}

	if (i == array_size_modes || fie->index >= ARRAY_SIZE(ov5640_frame_rates) ||
	    ov5640_frame_rates[fie->index] > modes[i].max_frmrate) {
		return -EINVAL;
	}

	fie->type = VIDEO_FRMIVAL_TYPE_DISCRETE;
	fie->discrete.numerator = 1;
	fie->discrete.denominator = ov5640_frame_rates[fie->index];

	return 0;
}

static DEVICE_API(video, ov5640_driver_api) = {
	.set_format = ov5640_set_fmt,
	.get_format = ov5640_get_fmt,
	.get_caps = ov5640_get_caps,
	.set_stream = ov5640_set_stream,
	.set_ctrl = ov5640_set_ctrl,
	.get_volatile_ctrl = ov5640_get_volatile_ctrl,
	.set_frmival = ov5640_set_frmival,
	.get_frmival = ov5640_get_frmival,
	.enum_frmival = ov5640_enum_frmival,
};

static int ov5640_init_controls(const struct device *dev)
{
	struct ov5640_data *drv_data = dev->data;
	struct video_ctrl *ctrls = drv_data->ctrls;
	int ret;

	/* The frame rate tables are not constant expressions, so this range is set at runtime */
	ctrls[OV5640_CTRL_PIXEL_RATE].range = (struct video_ctrl_range){
		.min64 = csi2_qqvga_frmrate_params[0].pixelrate,
		.max64 = csi2_hd_frmrate_params[ARRAY_SIZE(csi2_hd_frmrate_params) - 1].pixelrate,
		.def64 = csi2_hd_frmrate_params[1].pixelrate,
	};

	const struct ov5640_config *cfg = dev->config;

	if (ov5640_is_dvp(dev) && cfg->xclk_hz != 0U) {
		struct video_ctrl_range *range = &ctrls[OV5640_CTRL_PIXEL_RATE].range;

		range->min64 = MIN(range->min64, cfg->xclk_hz);
		range->max64 = MAX(range->max64, cfg->xclk_hz);
	}
	ctrls[OV5640_CTRL_PIXEL_RATE].flags |= VIDEO_CTRL_FLAG_VOLATILE;

	/* JPEG is supported only on the DVP interface; the receiver must support it. */
	size_t count = ov5640_is_dvp(dev) ? OV5640_CTRL_COUNT : OV5640_CTRL_JPEG_QUALITY;

	ret = video_register_ctrls(ctrls, count, dev);
	if (ret < 0) {
		return ret;
	}

	ret = video_auto_cluster_ctrl(&ctrls[OV5640_CTRL_AUTO_GAIN], 2, 0, true);
	if (ret) {
		return ret;
	}
	ret = video_auto_cluster_ctrl(&ctrls[OV5640_CTRL_AUTO_EXPOSURE], 2, VIDEO_EXPOSURE_MANUAL,
				      true);
	if (ret) {
		return ret;
	}
	return video_auto_cluster_ctrl(&ctrls[OV5640_CTRL_AUTO_WB], 3, 0, true);
}

static int ov5640_init(const struct device *dev)
{
	const struct ov5640_config *cfg = dev->config;
	struct video_format fmt = {0};
	uint32_t chip_id;
	int ret;

	if (!device_is_ready(cfg->i2c.bus)) {
		LOG_ERR("Bus device is not ready");
		return -ENODEV;
	}

#if DT_ANY_INST_HAS_PROP_STATUS_OKAY(reset_gpios)
	if (cfg->reset_gpio.port != NULL && !gpio_is_ready_dt(&cfg->reset_gpio)) {
		LOG_ERR("%s: device %s is not ready", dev->name, cfg->reset_gpio.port->name);
		return -ENODEV;
	}
#endif

#if DT_ANY_INST_HAS_PROP_STATUS_OKAY(powerdown_gpios)
	if (cfg->powerdown_gpio.port != NULL && !gpio_is_ready_dt(&cfg->powerdown_gpio)) {
		LOG_ERR("%s: device %s is not ready", dev->name, cfg->powerdown_gpio.port->name);
		return -ENODEV;
	}
#endif

	/* Power up sequence */
#if DT_ANY_INST_HAS_PROP_STATUS_OKAY(powerdown_gpios)
	if (cfg->powerdown_gpio.port != NULL) {
		ret = gpio_pin_configure_dt(&cfg->powerdown_gpio, GPIO_OUTPUT_ACTIVE);
		if (ret) {
			return ret;
		}
	}
#endif

#if DT_ANY_INST_HAS_PROP_STATUS_OKAY(reset_gpios)
	if (cfg->reset_gpio.port != NULL) {
		ret = gpio_pin_configure_dt(&cfg->reset_gpio, GPIO_OUTPUT_ACTIVE);
		if (ret) {
			return ret;
		}
	}
#endif

	k_sleep(K_MSEC(5));

#if DT_ANY_INST_HAS_PROP_STATUS_OKAY(powerdown_gpios)
	if (cfg->powerdown_gpio.port != NULL) {
		gpio_pin_set_dt(&cfg->powerdown_gpio, 0);
	}
#endif

	k_sleep(K_MSEC(1));

#if DT_ANY_INST_HAS_PROP_STATUS_OKAY(reset_gpios)
	if (cfg->reset_gpio.port != NULL) {
		gpio_pin_set_dt(&cfg->reset_gpio, 0);
	}
#endif

	k_sleep(K_MSEC(20));

	/* Check sensor chip id */
	ret = video_read_cci_reg(&cfg->i2c, OV5640_REG16(CHIP_ID_REG), &chip_id);
	if (ret) {
		LOG_ERR("Unable to read sensor chip ID, ret = %d", ret);
		return -ENODEV;
	}

	if (chip_id != CHIP_ID_VAL) {
		LOG_ERR("Wrong chip ID: %04x (expected %04x)", chip_id, CHIP_ID_VAL);
		return -ENODEV;
	}

	/* Reset all registers */
	ret = video_write_cci_reg(&cfg->i2c, OV5640_REG8(SCCB_SYS_CTRL1_REG), 0x11);
	if (ret) {
		LOG_ERR("Unable to write to reset all registers");
		return -EIO;
	}

	/* Software reset */
	ret = video_write_cci_reg(&cfg->i2c, OV5640_REG8(SYS_CTRL0_REG), SYS_CTRL0_SW_RST);
	if (ret) {
		LOG_ERR("Unable to perform software reset");
		return -EIO;
	}

	k_sleep(K_MSEC(5));

	/* Initialize register values */
	ret = video_write_cci_multiregs16(&cfg->i2c, init_params_common,
					  ARRAY_SIZE(init_params_common));
	if (ret) {
		LOG_ERR("Unable to initialize the sensor");
		return -EIO;
	}

	if (ov5640_is_dvp(dev)) {
		ret = video_write_cci_multiregs16(&cfg->i2c, init_params_dvp,
						  ARRAY_SIZE(init_params_dvp));

		if (ret) {
			LOG_ERR("Unable to initialize the sensor with DVP parameters");
			return -EIO;
		}

		/*
		 * Select the DVP data order using bits [2:1] of DATA_ORDER_REG:
		 *   00 : 10-bit bus uses Data lines [9:0] or 8-bit bus uses Data lines [9:2]
		 *   x1 : 8-bit bus uses Data lines [7:0]
		 *   10 : Not supported by this driver
		 */
		uint8_t data_order = 0;

		if ((cfg->bus_width == 10 && cfg->data_shift == 0) ||
		    (cfg->bus_width == 8 && cfg->data_shift == 2)) {
			data_order = 0;
		} else if (cfg->bus_width == 8 && cfg->data_shift == 0) {
			data_order = BIT(1);
		} else {
			LOG_ERR("Invalid DVP config: width=%u shift=%u", cfg->bus_width,
				cfg->data_shift);
			return -ENOTSUP;
		}

		/* Set DVP data order */
		ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(DATA_ORDER_REG), BIT(2) | BIT(1),
					   data_order);
		if (ret) {
			LOG_ERR("Unable to set DVP data order");
			return -EIO;
		}

		/* Set DVP polarity */
		ret = video_write_cci_reg(&cfg->i2c, OV5640_REG8(POLARITY_CTRL_REG),
					  (cfg->pclk_sample ? POLARITY_PCLK_HIGH : 0) |
					  (cfg->hsync_active ? POLARITY_HSYNC_HIGH : 0) |
					  (cfg->vsync_active ? 0 : POLARITY_VSYNC_LOW));
		if (ret) {
			LOG_ERR("Unable to set DVP polarity");
			return -EIO;
		}
	} else {
		/* Set virtual channel */
		ret = video_modify_cci_reg(&cfg->i2c, OV5640_REG8(0x4814), 3U << 6,
					   (uint8_t)(DEFAULT_MIPI_CHANNEL) << 6);
		if (ret) {
			LOG_ERR("Unable to set virtual channel");
			return -EIO;
		}
	}

	/* Set default format */
	fmt.pixelformat = VIDEO_PIX_FMT_RGB565;
	if (ov5640_is_dvp(dev)) {
		/* Set default resolution to QQVGA (160x120) */
		fmt.width = 160;
		fmt.height = 120;
	} else {
		/* Set default resolution to 720p */
		fmt.width = 1280;
		fmt.height = 720;
	}
	ret = ov5640_set_fmt(dev, &fmt);
	if (ret) {
		LOG_ERR("Unable to configure default format");
		return -EIO;
	}

	/* Initialize controls */
	return ov5640_init_controls(dev);
}

#if DT_ANY_INST_HAS_PROP_STATUS_OKAY(reset_gpios)
#define OV5640_GET_RESET_GPIO(n)								   \
	.reset_gpio = GPIO_DT_SPEC_INST_GET_OR(n, reset_gpios, {0}),
#else
#define OV5640_GET_RESET_GPIO(n)
#endif

#if DT_ANY_INST_HAS_PROP_STATUS_OKAY(powerdown_gpios)
#define OV5640_GET_POWERDOWN_GPIO(n)								   \
	.powerdown_gpio = GPIO_DT_SPEC_INST_GET_OR(n, powerdown_gpios, {0}),
#else
#define OV5640_GET_POWERDOWN_GPIO(n)
#endif

#define OV5640_EP_PROP_OR(n, prop, default)                                                        \
	DT_PROP_OR(DT_CHILD(DT_INST_CHILD(n, port), endpoint), prop, default)

#define OV5640_XCLK_HZ(n)                                                                          \
	COND_CODE_1(DT_NODE_HAS_COMPAT(DT_INST_CLOCKS_CTLR(n), fixed_clock),                       \
		    (DT_PROP(DT_INST_CLOCKS_CTLR(n), clock_frequency)), (0))

#define OV5640_INIT(n)                                                                             \
	static struct ov5640_data ov5640_data_##n = {                                              \
		.ctrls =                                                                           \
			{                                                                          \
				[OV5640_CTRL_AUTO_GAIN] = {.id = VIDEO_CID_AUTOGAIN,               \
							   .range = {.def = 1}},                   \
				[OV5640_CTRL_GAIN] = {.id = VIDEO_CID_ANALOGUE_GAIN,               \
						      .range = {.max = 1023}},                     \
				[OV5640_CTRL_AUTO_EXPOSURE] =                                      \
					{.id = VIDEO_CID_EXPOSURE_AUTO,                            \
					 .range = {.max = VIDEO_EXPOSURE_MANUAL,                   \
						   .def = VIDEO_EXPOSURE_AUTO}},                   \
				[OV5640_CTRL_EXPOSURE] = {.id = VIDEO_CID_EXPOSURE,                \
							  .range = {.min = 1,                      \
								    .max = 65531,                  \
								    .def = 160}},                  \
				[OV5640_CTRL_AUTO_WB] = {.id = VIDEO_CID_AUTO_WHITE_BALANCE,       \
							 .range = {.def = 1}},                     \
				[OV5640_CTRL_RED_BALANCE] = {.id = VIDEO_CID_RED_BALANCE,          \
							     .range = {.min = 1,                   \
								       .max = 4095,                \
								       .def = 1024}},              \
				[OV5640_CTRL_BLUE_BALANCE] = {.id = VIDEO_CID_BLUE_BALANCE,        \
							      .range = {.min = 1,                  \
									.max = 4095,               \
									.def = 1024}},             \
				[OV5640_CTRL_BRIGHTNESS] = {.id = VIDEO_CID_BRIGHTNESS,            \
							    .range = {.min = -15, .max = 15}},     \
				[OV5640_CTRL_CONTRAST] = {.id = VIDEO_CID_CONTRAST,                \
							  .range = {.max = 255}},                  \
				[OV5640_CTRL_HUE] = {.id = VIDEO_CID_HUE, .range = {.max = 359}},  \
				[OV5640_CTRL_SATURATION] = {.id = VIDEO_CID_SATURATION,            \
							    .range = {.max = 255, .def = 64}},     \
				[OV5640_CTRL_HFLIP] = {.id = VIDEO_CID_HFLIP},                     \
				[OV5640_CTRL_VFLIP] = {.id = VIDEO_CID_VFLIP},                     \
				[OV5640_CTRL_LIGHT_FREQ] =                                         \
					{.id = VIDEO_CID_POWER_LINE_FREQUENCY,                     \
					 .range = {.def = VIDEO_CID_POWER_LINE_FREQUENCY_50HZ}},   \
				[OV5640_CTRL_TEST_PATTERN] = {.id = VIDEO_CID_TEST_PATTERN,        \
							      .menu = test_pattern_menu},          \
				[OV5640_CTRL_PIXEL_RATE] = {.id = VIDEO_CID_PIXEL_RATE},           \
				[OV5640_CTRL_JPEG_QUALITY] =                                       \
					{.id = VIDEO_CID_JPEG_COMPRESSION_QUALITY,                 \
					 .range = {.min = 1, .max = 100, .def = 81}},              \
			},                                                                         \
	};                                                                                         \
                                                                                                   \
	static const struct ov5640_config ov5640_cfg_##n = {                                       \
		.i2c = I2C_DT_SPEC_INST_GET(n),                                                    \
		.xclk_hz = OV5640_XCLK_HZ(n),                                                      \
		.bus_type = OV5640_EP_PROP_OR(n, bus_type, VIDEO_BUS_TYPE_CSI2_DPHY),              \
		.bus_width = OV5640_EP_PROP_OR(n, bus_width, 10),                                  \
		.data_shift = OV5640_EP_PROP_OR(n, data_shift, 0),                                 \
		.pclk_sample = OV5640_EP_PROP_OR(n, pclk_sample, 0),                               \
		.hsync_active = OV5640_EP_PROP_OR(n, hsync_active, 0),                             \
		.vsync_active = OV5640_EP_PROP_OR(n, vsync_active, 0),                             \
		OV5640_GET_RESET_GPIO(n) OV5640_GET_POWERDOWN_GPIO(n)};                            \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, &ov5640_init, NULL, &ov5640_data_##n, &ov5640_cfg_##n,            \
			      POST_KERNEL, CONFIG_VIDEO_INIT_PRIORITY, &ov5640_driver_api);        \
                                                                                                   \
	VIDEO_DEVICE_DEFINE(ov5640_##n, DEVICE_DT_INST_GET(n), NULL);

DT_INST_FOREACH_STATUS_OKAY(OV5640_INIT)
