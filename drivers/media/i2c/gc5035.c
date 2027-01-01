// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the GalaxyCore GC5035 image sensor
 *
 * The register tables come from the MediaTek vendor kernel,
 * Copyright (C) 2018 MediaTek Inc.
 * Copyright (C) 2021 XiaoMi, Inc.
 */

#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

/* Selects the page for all registers below 0xf0 */
#define GC5035_REG_PAGE			CCI_REG8(0xfe)

#define GC5035_REG_CHIP_ID_H		CCI_REG8(0xf0)
#define GC5035_REG_CHIP_ID_L		CCI_REG8(0xf1)
#define GC5035_CHIP_ID			0x5035

/* Page 0 */
#define GC5035_REG_EXPOSURE_H		CCI_REG8(0x03)
#define GC5035_REG_EXPOSURE_L		CCI_REG8(0x04)
#define GC5035_EXPOSURE_MIN		4
#define GC5035_EXPOSURE_STEP		4
#define GC5035_EXPOSURE_MARGIN		16

#define GC5035_REG_STREAM		CCI_REG8(0x3e)
#define GC5035_STREAM_OFF		0x01
#define GC5035_STREAM_ON		0x91

#define GC5035_REG_VTS_H		CCI_REG8(0x41)
#define GC5035_REG_VTS_L		CCI_REG8(0x42)
#define GC5035_VTS_MAX			0x3ffc
#define GC5035_VTS_STEP			4

#define GC5035_REG_DGAIN_H		CCI_REG8(0xb1)
#define GC5035_REG_DGAIN_L		CCI_REG8(0xb2)
#define GC5035_REG_AGAIN		CCI_REG8(0xb6)
#define GC5035_GAIN_UNITY		256
#define GC5035_GAIN_MIN			GC5035_GAIN_UNITY
#define GC5035_GAIN_MAX			(16 * GC5035_GAIN_UNITY)

/* Page 1 */
#define GC5035_REG_TEST_PATTERN		CCI_REG8(0x8c)
#define GC5035_TEST_PATTERN_OFF		0x10
#define GC5035_TEST_PATTERN_ON		0x11

#define GC5035_WIDTH			2592
#define GC5035_HEIGHT			1944

#define GC5035_XCLK_FREQ		(26 * HZ_PER_MHZ)
#define GC5035_MBUS_CODE		MEDIA_BUS_FMT_SRGGB10_1X10
#define GC5035_DATA_LANES		2
#define GC5035_BITS_PER_SAMPLE		10

/* The supply can be shared with a sensor that needs another voltage */
#define GC5035_DVDD_UV			1200000
#define GC5035_DVDD_TRIES		15

/* In the order the sensor wants them to come up */
enum {
	GC5035_DOVDD,
	GC5035_DVDD,
	GC5035_AVDD,
	GC5035_NUM_SUPPLIES,
};

static const char * const gc5035_supply_names[GC5035_NUM_SUPPLIES] = {
	[GC5035_DOVDD] = "dovdd",
	[GC5035_DVDD] = "dvdd",
	[GC5035_AVDD] = "avdd",
};

static const s64 gc5035_link_freqs[] = {
	448500000,
	224250000,
};

static const char * const gc5035_test_pattern_menu[] = {
	"Disabled",
	"Color Bars",
};

/* The analogue gain steps of the sensor, 256 being 1x */
static const struct {
	u16 gain;
	u8 reg;
} gc5035_again_table[] = {
	{ 256, 0 }, { 302, 1 }, { 358, 2 }, { 425, 3 }, { 502, 8 },
	{ 599, 9 }, { 717, 10 }, { 845, 11 }, { 998, 12 }, { 1203, 13 },
	{ 1434, 14 }, { 1710, 15 }, { 1997, 16 }, { 2355, 17 }, { 2816, 18 },
	{ 3318, 19 }, { 3994, 20 },
};

static const struct cci_reg_sequence gc5035_init_regs[] = {
	/* SYSTEM */
	{ CCI_REG8(0xfc), 0x01 },
	{ CCI_REG8(0xf4), 0x40 },
	{ CCI_REG8(0xf5), 0xe9 },
	{ CCI_REG8(0xf6), 0x14 },
	{ CCI_REG8(0xf8), 0x45 },
	{ CCI_REG8(0xf9), 0x82 },
	{ CCI_REG8(0xfa), 0x00 },
	{ CCI_REG8(0xfc), 0x81 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x36), 0x01 },
	{ CCI_REG8(0xd3), 0x87 },
	{ CCI_REG8(0x36), 0x00 },
	{ CCI_REG8(0x33), 0x00 },
	{ CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x01), 0xe7 },
	{ CCI_REG8(0xf7), 0x01 },
	{ CCI_REG8(0xfc), 0x8f },
	{ CCI_REG8(0xfc), 0x8f },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xee), 0x30 },
	{ CCI_REG8(0x87), 0x18 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x8c), 0x90 },
	{ CCI_REG8(0xfe), 0x00 },

	/* Analog & CISCTL */
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x05), 0x02 },
	{ CCI_REG8(0x06), 0xde },
	{ CCI_REG8(0x9d), 0x34 },
	{ CCI_REG8(0x09), 0x00 },
	{ CCI_REG8(0x0a), 0x04 },
	{ CCI_REG8(0x0b), 0x00 },
	{ CCI_REG8(0x0c), 0x03 },
	{ CCI_REG8(0x0d), 0x07 },
	{ CCI_REG8(0x0e), 0xa8 },
	{ CCI_REG8(0x0f), 0x0a },
	{ CCI_REG8(0x10), 0x30 },
	{ CCI_REG8(0x11), 0x02 },
	{ CCI_REG8(0x17), 0x80 },
	{ CCI_REG8(0x19), 0x05 },
	{ CCI_REG8(0xfe), 0x02 },
	{ CCI_REG8(0x30), 0x03 },
	{ CCI_REG8(0x31), 0x03 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xd9), 0xc0 },
	{ CCI_REG8(0x1b), 0x20 },
	{ CCI_REG8(0x21), 0x48 },
	{ CCI_REG8(0x28), 0x22 },
	{ CCI_REG8(0x29), 0x58 },
	{ CCI_REG8(0x44), 0x20 },
	{ CCI_REG8(0x4b), 0x10 },
	{ CCI_REG8(0x4e), 0x1a },
	{ CCI_REG8(0x50), 0x11 },
	{ CCI_REG8(0x52), 0x33 },
	{ CCI_REG8(0x53), 0x44 },
	{ CCI_REG8(0x55), 0x10 },
	{ CCI_REG8(0x5b), 0x11 },
	{ CCI_REG8(0xc5), 0x02 },
	{ CCI_REG8(0x8c), 0x1a },
	{ CCI_REG8(0xfe), 0x02 },
	{ CCI_REG8(0x33), 0x05 },
	{ CCI_REG8(0x32), 0x38 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x91), 0x80 },
	{ CCI_REG8(0x92), 0x28 },
	{ CCI_REG8(0x93), 0x20 },
	{ CCI_REG8(0x95), 0xa0 },
	{ CCI_REG8(0x96), 0xe0 },
	{ CCI_REG8(0xd5), 0xfc },
	{ CCI_REG8(0x97), 0x28 },
	{ CCI_REG8(0x16), 0x0c },
	{ CCI_REG8(0x1a), 0x1a },
	{ CCI_REG8(0x1f), 0x11 },
	{ CCI_REG8(0x20), 0x10 },
	{ CCI_REG8(0x46), 0x83 },
	{ CCI_REG8(0x4a), 0x04 },
	{ CCI_REG8(0x54), 0x02 },
	{ CCI_REG8(0x62), 0x00 },
	{ CCI_REG8(0x72), 0x8f },
	{ CCI_REG8(0x73), 0x89 },
	{ CCI_REG8(0x7a), 0x05 },
	{ CCI_REG8(0x7d), 0xcc },
	{ CCI_REG8(0x90), 0x00 },
	{ CCI_REG8(0xce), 0x18 },
	{ CCI_REG8(0xd0), 0xb2 },
	{ CCI_REG8(0xd2), 0x40 },
	{ CCI_REG8(0xe6), 0xe0 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x87), 0x51 },
	{ CCI_REG8(0xfe), 0x02 },
	{ CCI_REG8(0x12), 0x01 },
	{ CCI_REG8(0x13), 0x01 },
	{ CCI_REG8(0x14), 0x01 },
	{ CCI_REG8(0x15), 0x02 },
	{ CCI_REG8(0x22), 0x7c },
	{ CCI_REG8(0x91), 0x00 },
	{ CCI_REG8(0x92), 0x00 },
	{ CCI_REG8(0x93), 0x00 },
	{ CCI_REG8(0x94), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x88 },
	{ CCI_REG8(0xfe), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x88 },
	{ CCI_REG8(0xfe), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x8e },

	/* Gain */
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xb0), 0x6e },
	{ CCI_REG8(0xb1), 0x01 },
	{ CCI_REG8(0xb2), 0x00 },
	{ CCI_REG8(0xb3), 0x00 },
	{ CCI_REG8(0xb4), 0x00 },
	{ CCI_REG8(0xb6), 0x00 },

	/* ISP */
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x53), 0x00 },
	{ CCI_REG8(0x89), 0x03 },
	{ CCI_REG8(0x60), 0x40 },

	/* BLK */
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x42), 0x21 },
	{ CCI_REG8(0x49), 0x03 },
	{ CCI_REG8(0x4a), 0xff },
	{ CCI_REG8(0x4b), 0xc0 },
	{ CCI_REG8(0x55), 0x00 },

	/* Anti_blooming */
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x41), 0x28 },
	{ CCI_REG8(0x4c), 0x00 },
	{ CCI_REG8(0x4d), 0x00 },
	{ CCI_REG8(0x4e), 0x3c },
	{ CCI_REG8(0x44), 0x08 },
	{ CCI_REG8(0x48), 0x02 },

	/* Crop */
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x91), 0x00 },
	{ CCI_REG8(0x92), 0x08 },
	{ CCI_REG8(0x93), 0x00 },
	{ CCI_REG8(0x94), 0x07 },
	{ CCI_REG8(0x95), 0x07 },
	{ CCI_REG8(0x96), 0x98 },
	{ CCI_REG8(0x97), 0x0a },
	{ CCI_REG8(0x98), 0x20 },
	{ CCI_REG8(0x99), 0x00 },

	/* MIPI */
	{ CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x02), 0x57 },
	{ CCI_REG8(0x03), 0xb7 },
	{ CCI_REG8(0x15), 0x14 },
	{ CCI_REG8(0x18), 0x0f },
	{ CCI_REG8(0x21), 0x22 },
	{ CCI_REG8(0x22), 0x07 },
	{ CCI_REG8(0x23), 0x48 },
	{ CCI_REG8(0x24), 0x12 },
	{ CCI_REG8(0x25), 0x28 },
	{ CCI_REG8(0x26), 0x09 },
	{ CCI_REG8(0x29), 0x06 },
	{ CCI_REG8(0x2a), 0x58 },
	{ CCI_REG8(0x2b), 0x09 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x8c), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x3e), 0x01 },
};

static const struct cci_reg_sequence gc5035_2592x1944_regs[] = {
	/* System */
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x3e), 0x01 },
	{ CCI_REG8(0xfc), 0x01 },
	{ CCI_REG8(0xf4), 0x40 },
	{ CCI_REG8(0xf5), 0xe9 },
	{ CCI_REG8(0xf6), 0x14 },
	{ CCI_REG8(0xf8), 0x45 },
	{ CCI_REG8(0xf9), 0x82 },
	{ CCI_REG8(0xfa), 0x00 },
	{ CCI_REG8(0xfc), 0x81 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x36), 0x01 },
	{ CCI_REG8(0xd3), 0x87 },
	{ CCI_REG8(0x36), 0x00 },
	{ CCI_REG8(0x33), 0x00 },
	{ CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x01), 0xe7 },
	{ CCI_REG8(0xf7), 0x01 },
	{ CCI_REG8(0xfc), 0x8f },
	{ CCI_REG8(0xfc), 0x8f },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xee), 0x30 },
	{ CCI_REG8(0x87), 0x18 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x8c), 0x90 },
	{ CCI_REG8(0xfe), 0x00 },

	/* Analog & CISCTL */
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x05), 0x02 },
	{ CCI_REG8(0x06), 0xde },
	{ CCI_REG8(0x9d), 0x34 },
	{ CCI_REG8(0x09), 0x00 },
	{ CCI_REG8(0x0a), 0x04 },
	{ CCI_REG8(0x0b), 0x00 },
	{ CCI_REG8(0x0c), 0x03 },
	{ CCI_REG8(0x0d), 0x07 },
	{ CCI_REG8(0x0e), 0xa8 },
	{ CCI_REG8(0x0f), 0x0a },
	{ CCI_REG8(0x10), 0x30 },
	{ CCI_REG8(0x21), 0x48 },
	{ CCI_REG8(0x29), 0x58 },
	{ CCI_REG8(0x44), 0x20 },
	{ CCI_REG8(0x4e), 0x1a },
	{ CCI_REG8(0x8c), 0x1a },
	{ CCI_REG8(0x91), 0x80 },
	{ CCI_REG8(0x92), 0x28 },
	{ CCI_REG8(0x93), 0x20 },
	{ CCI_REG8(0x95), 0xa0 },
	{ CCI_REG8(0x96), 0xe0 },
	{ CCI_REG8(0xd5), 0xfc },
	{ CCI_REG8(0x97), 0x28 },
	{ CCI_REG8(0x1f), 0x11 },
	{ CCI_REG8(0xce), 0x18 },
	{ CCI_REG8(0xd0), 0xb2 },
	{ CCI_REG8(0xfe), 0x02 },
	{ CCI_REG8(0x14), 0x01 },
	{ CCI_REG8(0x15), 0x02 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x88 },
	{ CCI_REG8(0xfe), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x88 },
	{ CCI_REG8(0xfe), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x8e },

	/* BLK */
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x49), 0x03 },
	{ CCI_REG8(0x4a), 0xff },
	{ CCI_REG8(0x4b), 0xc0 },

	/* Anti_blooming */
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x4e), 0x3c },
	{ CCI_REG8(0x44), 0x08 },

	/* Crop */
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x91), 0x00 },
	{ CCI_REG8(0x92), 0x08 },
	{ CCI_REG8(0x93), 0x00 },
	{ CCI_REG8(0x94), 0x07 },
	{ CCI_REG8(0x95), 0x07 },
	{ CCI_REG8(0x96), 0x98 },
	{ CCI_REG8(0x97), 0x0a },
	{ CCI_REG8(0x98), 0x20 },
	{ CCI_REG8(0x99), 0x00 },

	/* MIPI */
	{ CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x02), 0x57 },
	{ CCI_REG8(0x22), 0x07 },
	{ CCI_REG8(0x26), 0x09 },
	{ CCI_REG8(0x29), 0x06 },
	{ CCI_REG8(0x2b), 0x09 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x8c), 0x10 },
};

static const struct cci_reg_sequence gc5035_1296x972_regs[] = {
	/* System */
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x3e), 0x01 },
	{ CCI_REG8(0xfc), 0x01 },
	{ CCI_REG8(0xf4), 0x40 },
	{ CCI_REG8(0xf5), 0xe4 },
	{ CCI_REG8(0xf6), 0x14 },
	{ CCI_REG8(0xf8), 0x45 },
	{ CCI_REG8(0xf9), 0x12 },
	{ CCI_REG8(0xfa), 0x01 },
	{ CCI_REG8(0xfc), 0x81 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x36), 0x01 },
	{ CCI_REG8(0xd3), 0x87 },
	{ CCI_REG8(0x36), 0x00 },
	{ CCI_REG8(0x33), 0x20 },
	{ CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x01), 0x87 },
	{ CCI_REG8(0xf7), 0x11 },
	{ CCI_REG8(0xfc), 0x8f },
	{ CCI_REG8(0xfc), 0x8f },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xee), 0x30 },
	{ CCI_REG8(0x87), 0x18 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x8c), 0x90 },
	{ CCI_REG8(0xfe), 0x00 },

	/* Analog & CISCTL */
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x05), 0x02 },
	{ CCI_REG8(0x06), 0xde },
	{ CCI_REG8(0x9d), 0x34 },
	{ CCI_REG8(0x09), 0x00 },
	{ CCI_REG8(0x0a), 0x04 },
	{ CCI_REG8(0x0b), 0x00 },
	{ CCI_REG8(0x0c), 0x03 },
	{ CCI_REG8(0x0d), 0x07 },
	{ CCI_REG8(0x0e), 0xa8 },
	{ CCI_REG8(0x0f), 0x0a },
	{ CCI_REG8(0x10), 0x30 },
	{ CCI_REG8(0x21), 0x60 },
	{ CCI_REG8(0x29), 0x30 },
	{ CCI_REG8(0x44), 0x18 },
	{ CCI_REG8(0x4e), 0x20 },
	{ CCI_REG8(0x8c), 0x20 },
	{ CCI_REG8(0x91), 0x15 },
	{ CCI_REG8(0x92), 0x3a },
	{ CCI_REG8(0x93), 0x20 },
	{ CCI_REG8(0x95), 0x45 },
	{ CCI_REG8(0x96), 0x35 },
	{ CCI_REG8(0xd5), 0xf0 },
	{ CCI_REG8(0x97), 0x20 },
	{ CCI_REG8(0x1f), 0x19 },
	{ CCI_REG8(0xce), 0x18 },
	{ CCI_REG8(0xd0), 0xb3 },
	{ CCI_REG8(0xfe), 0x02 },
	{ CCI_REG8(0x14), 0x02 },
	{ CCI_REG8(0x15), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x88 },
	{ CCI_REG8(0xfe), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x88 },
	{ CCI_REG8(0xfe), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x8e },

	/* BLK */
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x49), 0x00 },
	{ CCI_REG8(0x4a), 0x01 },
	{ CCI_REG8(0x4b), 0xf8 },

	/* Anti_blooming */
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x4e), 0x06 },
	{ CCI_REG8(0x44), 0x02 },

	/* Crop */
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x91), 0x00 },
	{ CCI_REG8(0x92), 0x04 },
	{ CCI_REG8(0x93), 0x00 },
	{ CCI_REG8(0x94), 0x03 },
	{ CCI_REG8(0x95), 0x03 },
	{ CCI_REG8(0x96), 0xcc },
	{ CCI_REG8(0x97), 0x05 },
	{ CCI_REG8(0x98), 0x10 },
	{ CCI_REG8(0x99), 0x00 },

	/* MIPI */
	{ CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x02), 0x58 },
	{ CCI_REG8(0x22), 0x03 },
	{ CCI_REG8(0x26), 0x06 },
	{ CCI_REG8(0x29), 0x03 },
	{ CCI_REG8(0x2b), 0x06 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x8c), 0x10 },
};

struct gc5035_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts;
	unsigned int link_freq_index;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

/* Both modes read the whole pixel array, the second one with 2x2 binning */
static const struct gc5035_mode gc5035_modes[] = {
	{
		.width = 2592,
		.height = 1944,
		.hts = 2936,
		.vts = 2036,
		.link_freq_index = 0,
		.regs = gc5035_2592x1944_regs,
		.num_regs = ARRAY_SIZE(gc5035_2592x1944_regs),
	},
	{
		.width = 1296,
		.height = 972,
		.hts = 1468,
		.vts = 2036,
		.link_freq_index = 1,
		.regs = gc5035_1296x972_regs,
		.num_regs = ARRAY_SIZE(gc5035_1296x972_regs),
	},
};

struct gc5035 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;

	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(gc5035_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
};

static inline struct gc5035 *to_gc5035(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc5035, sd);
}

static const struct gc5035_mode *gc5035_find_mode(u32 width, u32 height)
{
	return v4l2_find_nearest_size(gc5035_modes, ARRAY_SIZE(gc5035_modes),
				      width, height, width, height);
}

static u64 gc5035_pixel_rate(const struct gc5035_mode *mode)
{
	return div_u64(gc5035_link_freqs[mode->link_freq_index] * 2 *
		       GC5035_DATA_LANES, GC5035_BITS_PER_SAMPLE);
}

/* -----------------------------------------------------------------------------
 * Power
 */

static int gc5035_power_on(struct device *dev)
{
	struct gc5035 *gc5035 = to_gc5035(dev_get_drvdata(dev));
	struct regulator *dvdd = gc5035->supplies[GC5035_DVDD].consumer;
	int i, ret;

	/*
	 * A sensor that shares the supply but needs another voltage keeps it
	 * until it suspends, some time after its stream stops.
	 */
	for (i = 0; i < GC5035_DVDD_TRIES; i++) {
		ret = regulator_set_voltage(dvdd, GC5035_DVDD_UV,
					    GC5035_DVDD_UV);
		if (!ret)
			break;
		msleep(100);
	}
	if (ret) {
		dev_err(dev, "failed to set the voltage of dvdd: %d\n", ret);
		return ret;
	}

	/*
	 * regulator_bulk_enable() gives no ordering guarantee, so enable the
	 * supplies one by one.
	 */
	for (i = 0; i < ARRAY_SIZE(gc5035->supplies); i++) {
		ret = regulator_enable(gc5035->supplies[i].consumer);
		if (ret) {
			dev_err(dev, "failed to enable %s: %d\n",
				gc5035->supplies[i].supply, ret);
			goto err_supplies;
		}
		fsleep(1000);
	}

	gpiod_set_value_cansleep(gc5035->reset_gpio, 0);
	fsleep(1000);

	ret = clk_prepare_enable(gc5035->xclk);
	if (ret) {
		dev_err(dev, "failed to enable the clock: %d\n", ret);
		goto err_reset;
	}
	fsleep(1000);

	return 0;

err_reset:
	gpiod_set_value_cansleep(gc5035->reset_gpio, 1);
err_supplies:
	while (i--)
		regulator_disable(gc5035->supplies[i].consumer);
	regulator_set_voltage(dvdd, 0, INT_MAX);

	return ret;
}

static int gc5035_power_off(struct device *dev)
{
	struct gc5035 *gc5035 = to_gc5035(dev_get_drvdata(dev));
	int i;

	clk_disable_unprepare(gc5035->xclk);
	gpiod_set_value_cansleep(gc5035->reset_gpio, 1);
	for (i = ARRAY_SIZE(gc5035->supplies) - 1; i >= 0; i--)
		regulator_disable(gc5035->supplies[i].consumer);
	/* Other sensors can now use another voltage */
	regulator_set_voltage(gc5035->supplies[GC5035_DVDD].consumer, 0, INT_MAX);

	return 0;
}

static int gc5035_identify(struct gc5035 *gc5035)
{
	u64 id_h, id_l;
	int ret = 0;

	cci_read(gc5035->regmap, GC5035_REG_CHIP_ID_H, &id_h, &ret);
	cci_read(gc5035->regmap, GC5035_REG_CHIP_ID_L, &id_l, &ret);
	if (ret)
		return dev_err_probe(gc5035->dev, ret,
				     "failed to read the chip ID\n");

	if ((id_h << 8 | id_l) != GC5035_CHIP_ID)
		return dev_err_probe(gc5035->dev, -ENODEV,
				     "unexpected chip ID 0x%02llx%02llx\n",
				     id_h, id_l);

	return 0;
}

/* -----------------------------------------------------------------------------
 * Controls
 */

static int gc5035_set_gain(struct gc5035 *gc5035, u32 gain)
{
	unsigned int i = ARRAY_SIZE(gc5035_again_table) - 1;
	u32 dgain;
	int ret = 0;

	while (i && gain < gc5035_again_table[i].gain)
		i--;

	/* The digital gain makes up for the coarse analogue steps */
	dgain = gain * GC5035_GAIN_UNITY / gc5035_again_table[i].gain;

	cci_write(gc5035->regmap, GC5035_REG_PAGE, 0, &ret);
	cci_write(gc5035->regmap, GC5035_REG_AGAIN, gc5035_again_table[i].reg,
		  &ret);
	cci_write(gc5035->regmap, GC5035_REG_DGAIN_H, (dgain >> 8) & 0x0f, &ret);
	cci_write(gc5035->regmap, GC5035_REG_DGAIN_L, dgain & 0xfc, &ret);

	return ret;
}

/* The frame length limits the exposure */
static int gc5035_update_exposure_range(struct gc5035 *gc5035, u32 vts)
{
	u32 exposure_max = vts - GC5035_EXPOSURE_MARGIN;

	return __v4l2_ctrl_modify_range(gc5035->exposure, GC5035_EXPOSURE_MIN,
					exposure_max, GC5035_EXPOSURE_STEP,
					exposure_max);
}

static int gc5035_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc5035 *gc5035 =
		container_of(ctrl->handler, struct gc5035, ctrls);
	const struct v4l2_mbus_framefmt *format;
	struct v4l2_subdev_state *state;
	u32 vts = 0;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		state = v4l2_subdev_get_locked_active_state(&gc5035->sd);
		format = v4l2_subdev_state_get_format(state, 0);
		vts = format->height + ctrl->val;
		ret = gc5035_update_exposure_range(gc5035, vts);
		if (ret)
			return ret;
	}

	/* Everything is written again when the stream starts */
	if (!pm_runtime_get_if_active(gc5035->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		cci_write(gc5035->regmap, GC5035_REG_PAGE, 0, &ret);
		cci_write(gc5035->regmap, GC5035_REG_VTS_H, vts >> 8, &ret);
		cci_write(gc5035->regmap, GC5035_REG_VTS_L, vts & 0xff, &ret);
		break;
	case V4L2_CID_EXPOSURE:
		cci_write(gc5035->regmap, GC5035_REG_PAGE, 0, &ret);
		cci_write(gc5035->regmap, GC5035_REG_EXPOSURE_H,
			  ctrl->val >> 8, &ret);
		cci_write(gc5035->regmap, GC5035_REG_EXPOSURE_L,
			  ctrl->val & 0xff, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = gc5035_set_gain(gc5035, ctrl->val);
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_write(gc5035->regmap, GC5035_REG_PAGE, 1, &ret);
		cci_write(gc5035->regmap, GC5035_REG_TEST_PATTERN,
			  ctrl->val ? GC5035_TEST_PATTERN_ON :
				      GC5035_TEST_PATTERN_OFF, &ret);
		cci_write(gc5035->regmap, GC5035_REG_PAGE, 0, &ret);
		break;
	default:
		/* Link frequency, pixel rate and hblank follow the mode */
		break;
	}

	pm_runtime_put_autosuspend(gc5035->dev);

	return ret;
}

static const struct v4l2_ctrl_ops gc5035_ctrl_ops = {
	.s_ctrl = gc5035_set_ctrl,
};

static int gc5035_init_controls(struct gc5035 *gc5035)
{
	const struct gc5035_mode *mode = &gc5035_modes[0];
	struct v4l2_ctrl_handler *hdl = &gc5035->ctrls;
	struct v4l2_fwnode_device_properties props;
	u32 exposure_max = mode->vts - GC5035_EXPOSURE_MARGIN;
	u32 hblank = mode->hts - mode->width;
	u64 pixel_rate = gc5035_pixel_rate(mode);
	int ret;

	ret = v4l2_fwnode_device_parse(gc5035->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 9);

	gc5035->link_freq =
		v4l2_ctrl_new_int_menu(hdl, &gc5035_ctrl_ops,
				       V4L2_CID_LINK_FREQ,
				       ARRAY_SIZE(gc5035_link_freqs) - 1,
				       mode->link_freq_index,
				       gc5035_link_freqs);
	if (gc5035->link_freq)
		gc5035->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	gc5035->pixel_rate =
		v4l2_ctrl_new_std(hdl, &gc5035_ctrl_ops, V4L2_CID_PIXEL_RATE,
				  pixel_rate, pixel_rate, 1, pixel_rate);

	gc5035->hblank =
		v4l2_ctrl_new_std(hdl, &gc5035_ctrl_ops, V4L2_CID_HBLANK,
				  hblank, hblank, 1, hblank);
	if (gc5035->hblank)
		gc5035->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	gc5035->vblank =
		v4l2_ctrl_new_std(hdl, &gc5035_ctrl_ops, V4L2_CID_VBLANK,
				  mode->vts - mode->height,
				  GC5035_VTS_MAX - mode->height,
				  GC5035_VTS_STEP, mode->vts - mode->height);

	gc5035->exposure =
		v4l2_ctrl_new_std(hdl, &gc5035_ctrl_ops, V4L2_CID_EXPOSURE,
				  GC5035_EXPOSURE_MIN, exposure_max,
				  GC5035_EXPOSURE_STEP, exposure_max);

	v4l2_ctrl_new_std(hdl, &gc5035_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  GC5035_GAIN_MIN, GC5035_GAIN_MAX, 1,
			  GC5035_GAIN_MIN);

	v4l2_ctrl_new_std_menu_items(hdl, &gc5035_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(gc5035_test_pattern_menu) - 1,
				     0, 0, gc5035_test_pattern_menu);

	v4l2_ctrl_new_fwnode_properties(hdl, &gc5035_ctrl_ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	gc5035->sd.ctrl_handler = hdl;

	return 0;
}

static int gc5035_update_controls(struct gc5035 *gc5035,
				  const struct gc5035_mode *mode)
{
	u32 hblank = mode->hts - mode->width;
	u32 vblank = mode->vts - mode->height;
	u64 pixel_rate = gc5035_pixel_rate(mode);
	int ret;

	ret = __v4l2_ctrl_s_ctrl(gc5035->link_freq, mode->link_freq_index);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_modify_range(gc5035->pixel_rate, pixel_rate,
				       pixel_rate, 1, pixel_rate);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_modify_range(gc5035->hblank, hblank, hblank, 1,
				       hblank);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_modify_range(gc5035->vblank, vblank,
				       GC5035_VTS_MAX - mode->height,
				       GC5035_VTS_STEP, vblank);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_s_ctrl(gc5035->vblank, vblank);
	if (ret)
		return ret;

	/* The height may have changed while the vertical blanking did not */
	return gc5035_update_exposure_range(gc5035, mode->vts);
}

/* -----------------------------------------------------------------------------
 * Subdev operations
 */

static int gc5035_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct gc5035 *gc5035 = to_gc5035(sd);
	const struct v4l2_mbus_framefmt *format;
	const struct gc5035_mode *mode;
	int ret;

	format = v4l2_subdev_state_get_format(state, 0);
	mode = gc5035_find_mode(format->width, format->height);

	ret = pm_runtime_resume_and_get(gc5035->dev);
	if (ret)
		return ret;

	cci_multi_reg_write(gc5035->regmap, gc5035_init_regs,
			    ARRAY_SIZE(gc5035_init_regs), &ret);
	cci_multi_reg_write(gc5035->regmap, mode->regs, mode->num_regs, &ret);
	if (ret) {
		dev_err(gc5035->dev, "failed to set the mode: %d\n", ret);
		goto err_rpm_put;
	}

	ret = __v4l2_ctrl_handler_setup(&gc5035->ctrls);
	if (ret) {
		dev_err(gc5035->dev, "failed to set the controls: %d\n", ret);
		goto err_rpm_put;
	}

	cci_write(gc5035->regmap, GC5035_REG_PAGE, 0, &ret);
	cci_write(gc5035->regmap, GC5035_REG_STREAM, GC5035_STREAM_ON, &ret);
	if (ret) {
		dev_err(gc5035->dev, "failed to start the stream: %d\n", ret);
		goto err_rpm_put;
	}

	return 0;

err_rpm_put:
	pm_runtime_put_autosuspend(gc5035->dev);

	return ret;
}

static int gc5035_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct gc5035 *gc5035 = to_gc5035(sd);
	int ret = 0;

	cci_write(gc5035->regmap, GC5035_REG_PAGE, 0, &ret);
	cci_write(gc5035->regmap, GC5035_REG_STREAM, GC5035_STREAM_OFF, &ret);
	if (ret)
		dev_err(gc5035->dev, "failed to stop the stream: %d\n", ret);

	pm_runtime_put_autosuspend(gc5035->dev);

	return ret;
}

static int gc5035_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = GC5035_MBUS_CODE;

	return 0;
}

static int gc5035_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->code != GC5035_MBUS_CODE ||
	    fse->index >= ARRAY_SIZE(gc5035_modes))
		return -EINVAL;

	fse->min_width = gc5035_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = gc5035_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int gc5035_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	const struct gc5035_mode *mode;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	mode = gc5035_find_mode(fmt->format.width, fmt->format.height);

	fmt->format.width = mode->width;
	fmt->format.height = mode->height;
	fmt->format.code = GC5035_MBUS_CODE;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;
	fmt->format.ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->format.quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->format.xfer_func = V4L2_XFER_FUNC_NONE;

	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY)
		return 0;

	return gc5035_update_controls(to_gc5035(sd), mode);
}

static int gc5035_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = GC5035_WIDTH;
		sel->r.height = GC5035_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int gc5035_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.format = {
			.width = gc5035_modes[0].width,
			.height = gc5035_modes[0].height,
		},
	};

	return gc5035_set_fmt(sd, state, &fmt);
}

static const struct v4l2_subdev_video_ops gc5035_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops gc5035_pad_ops = {
	.enum_mbus_code = gc5035_enum_mbus_code,
	.enum_frame_size = gc5035_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc5035_set_fmt,
	.get_selection = gc5035_get_selection,
	.enable_streams = gc5035_enable_streams,
	.disable_streams = gc5035_disable_streams,
};

static const struct v4l2_subdev_ops gc5035_subdev_ops = {
	.video = &gc5035_video_ops,
	.pad = &gc5035_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc5035_internal_ops = {
	.init_state = gc5035_init_state,
};

/* -----------------------------------------------------------------------------
 * Probe and remove
 */

static int gc5035_check_endpoint(struct device *dev)
{
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct fwnode_handle *endpoint;
	unsigned long link_freq_bitmap;
	int ret;

	endpoint = fwnode_graph_get_endpoint_by_id(dev_fwnode(dev), 0, 0, 0);
	if (!endpoint)
		return dev_err_probe(dev, -EINVAL, "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(endpoint, &bus_cfg);
	fwnode_handle_put(endpoint);
	if (ret)
		return dev_err_probe(dev, ret, "failed to parse the endpoint\n");

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != GC5035_DATA_LANES) {
		ret = dev_err_probe(dev, -EINVAL,
				    "only %u data lanes are supported\n",
				    GC5035_DATA_LANES);
		goto out;
	}

	ret = v4l2_link_freq_to_bitmap(dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       gc5035_link_freqs,
				       ARRAY_SIZE(gc5035_link_freqs),
				       &link_freq_bitmap);
	if (ret)
		goto out;

	/* Each mode needs its own link frequency */
	if (link_freq_bitmap != GENMASK(ARRAY_SIZE(gc5035_link_freqs) - 1, 0))
		ret = dev_err_probe(dev, -EINVAL,
				    "all link frequencies must be allowed\n");

out:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int gc5035_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gc5035 *gc5035;
	unsigned long rate;
	unsigned int i;
	int ret;

	gc5035 = devm_kzalloc(dev, sizeof(*gc5035), GFP_KERNEL);
	if (!gc5035)
		return -ENOMEM;

	gc5035->dev = dev;

	ret = gc5035_check_endpoint(dev);
	if (ret)
		return ret;

	gc5035->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(gc5035->regmap))
		return dev_err_probe(dev, PTR_ERR(gc5035->regmap),
				     "failed to init CCI\n");

	gc5035->xclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(gc5035->xclk))
		return dev_err_probe(dev, PTR_ERR(gc5035->xclk),
				     "failed to get the clock\n");

	rate = clk_get_rate(gc5035->xclk);
	if (rate != GC5035_XCLK_FREQ)
		return dev_err_probe(dev, -EINVAL,
				     "unsupported clock rate %lu\n", rate);

	for (i = 0; i < ARRAY_SIZE(gc5035_supply_names); i++)
		gc5035->supplies[i].supply = gc5035_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(gc5035->supplies),
				      gc5035->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get the supplies\n");

	gc5035->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(gc5035->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(gc5035->reset_gpio),
				     "failed to get the reset GPIO\n");

	v4l2_i2c_subdev_init(&gc5035->sd, client, &gc5035_subdev_ops);
	gc5035->sd.internal_ops = &gc5035_internal_ops;
	gc5035->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	gc5035->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	ret = gc5035_power_on(dev);
	if (ret)
		return ret;

	ret = gc5035_identify(gc5035);
	if (ret)
		goto err_power_off;

	ret = gc5035_init_controls(gc5035);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init the controls\n");
		goto err_power_off;
	}

	gc5035->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&gc5035->sd.entity, 1, &gc5035->pad);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init the media entity\n");
		goto err_ctrls;
	}

	gc5035->sd.state_lock = gc5035->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&gc5035->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init the subdev\n");
		goto err_entity;
	}

	/* The sensor is powered: let runtime PM turn it off */
	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&gc5035->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register the subdev\n");
		goto err_rpm;
	}

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	pm_runtime_put_noidle(dev);
	v4l2_subdev_cleanup(&gc5035->sd);
err_entity:
	media_entity_cleanup(&gc5035->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&gc5035->ctrls);
err_power_off:
	gc5035_power_off(dev);

	return ret;
}

static void gc5035_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc5035 *gc5035 = to_gc5035(sd);
	struct device *dev = &client->dev;

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&gc5035->ctrls);

	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev)) {
		gc5035_power_off(dev);
		pm_runtime_set_suspended(dev);
	}
}

static DEFINE_RUNTIME_DEV_PM_OPS(gc5035_pm_ops, gc5035_power_off,
				 gc5035_power_on, NULL);

static const struct of_device_id gc5035_of_match[] = {
	{ .compatible = "galaxycore,gc5035" },
	{ }
};
MODULE_DEVICE_TABLE(of, gc5035_of_match);

static struct i2c_driver gc5035_i2c_driver = {
	.driver = {
		.name = "gc5035",
		.of_match_table = gc5035_of_match,
		.pm = pm_ptr(&gc5035_pm_ops),
	},
	.probe = gc5035_probe,
	.remove = gc5035_remove,
};
module_i2c_driver(gc5035_i2c_driver);

MODULE_DESCRIPTION("GalaxyCore GC5035 image sensor driver");
MODULE_LICENSE("GPL");
