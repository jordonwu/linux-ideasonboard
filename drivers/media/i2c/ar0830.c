// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2025 Ideas on Board Oy
 * Author: Laurent Pinchart <laurent.pinchart@ideasonboard.com>
 */

/*
 * Possible improvements:
 *
 * - Use grouped parameter hold to update controls atomically
 * - Expose debug information through debugfs (FRAME_COUNT, FRAME_STATUS, ...)
 * - Make MIPI D-PHY timings configurable
 * - Expose additional controls (in particular the temperature sensor and the
 *   on-chip black level correction)
 * - Make binning configurable
 */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/log2.h>
#include <linux/math.h>
#include <linux/module.h>
#include <linux/phy/phy-mipi-dphy.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/types.h>
#include <linux/v4l2-mediabus.h>

#include <media/mipi-csi2.h>
#include <media/v4l2-async.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#include "ccs-pll.h"
#include "ccs/ccs-regs.h"

#define AR0830_CID_EXPOSURE_MULTI	(V4L2_CID_USER_BASE | 0x1001)

/* CCS_R_SENSOR_MODEL_ID value */
#define AR0830_MODEL_ID						0x0553

#define AR0830_REVISION_NUMBER					CCI_REG16(0x0020)
#define AR0830_REVISION_NUMBER_AS				0x0006
#define AR0830_REVISION_NUMBER_ES				0x0116
#define AR0830_REVISION_NUMBER_ES_1200MHZ			0x0216
#define AR0830_REVISION_NUMBER_ES_MP_900MHZ			0x0316
#define AR0830_CUSTOMER_REV					CCI_REG16(0x0022)
#define AR0830_CUSTOMER_REV_MINOR_REV(n)			(((n) & GENMASK(13, 10)) >> 10)
#define AR0830_CUSTOMER_REV_CRA(n)				(((n) & GENMASK(9, 7)) >> 7)
#define AR0830_CUSTOMER_REV_CFA(n)				(((n) & GENMASK(6, 4)) >> 4)
#define AR0830_CUSTOMER_REV_CFA_RGB				0
#define AR0830_CUSTOMER_REV_CFA_MONO				1
#define AR0830_CUSTOMER_REV_CFA_RGB_IR				2
#define AR0830_CUSTOMER_REV_CREV(n)				((n) & GENMASK(3, 0))

/* Fields for CCS_R_CSI_DATA_FORMAT */
#define AR0830_CSI_DATA_FORMAT_IN(n)				((n) << 8)
#define AR0830_CSI_DATA_FORMAT_OUT(n)				((n) << 0)

/* Bounds for CCS_R_FRAME_LENGTH_LINES and CCS_R_LINE_LENGTH_PCK */
#define AR0830_MAX_FRAME_LENGTH_LINES				65535
#define AR0830_MAX_LINE_LENGTH_PCK				65520

/* Extension to CCS_R_TEST_PATTERN_MODE */
#define AR0830_TEST_PATTERN_MODE_MARCHING_1S			BIT(8)

/* Manufacturer-specific registers */
#define AR0830_READ_MODE					CCI_REG16(0x3040)
#define AR0830_READ_MODE_ZERO_LSBS				BIT(10)
#define AR0830_READ_MODE_EIS_MODE				BIT(9)
#define AR0830_READ_MODE_DELAY_T2_SHUTTER(n)			((n) << 4)
#define AR0830_READ_MODE_TWO_EXPOSURE				BIT(2)
#define AR0830_READ_MODE_HDR_TYPE_LINE_INTERLEAVED		(0 << 0)
#define AR0830_READ_MODE_HDR_TYPE_DUAL_GAIN			(1 << 0)
#define AR0830_T1_TO_T2_DIST_CTRL				CCI_REG16(0x3042)
#define AR0830_T1_TO_T2_FIXED_DIST				BIT(15)
#define AR0830_T1_TO_T2_DIST(n)					((n) << 0)

#define AR0830_GAIN_TABLE_CTRL					CCI_REG16(0x3060)
#define AR0830_GAIN_TABLE_ZONE_REGISTER_UPDATE(n)		((n) << 8)
#define AR0830_GAIN_TABLE_SEL_ZT2				BIT(2)
#define AR0830_GAIN_TABLE_SEL_GT2				BIT(1)
#define AR0830_GAIN_TABLE_EN					BIT(0)
#define AR0830_GAIN_CODE					CCI_REG16(0x3062)
#define AR0830_SHORT_GLOBAL_GAIN_CODE(n)			((n) << 8)
#define AR0830_GLOBAL_GAIN_CODE(n)				((n) << 0)

#define AR0830_ADDR_CTRL					CCI_REG16(0x328e)
#define AR0830_NO_BAD_FRAME_BY_FLL_CHANGE			BIT(3)
#define AR0830_GAIN_UPDATE_NEXT_FRAME				BIT(2)
#define AR0830_USE_PHYSICAL_ADDRESS				BIT(0)

#define AR0830_OTPM_CTRL					CCI_REG16(0x3340)
#define AR0830_OTPM_CTRL_USER_POWERDOWN				BIT(11)
#define AR0830_OTPM_CTRL_STANDBY_EN				BIT(10)
#define AR0830_OTPM_CTRL_SINGLE_RECORD_ONLY			BIT(9)
#define AR0830_OTPM_CTRL_AUTO_RD_START_NEXT			BIT(8)
#define AR0830_OTPM_CTRL_AUTO_INVALIDATE			BIT(7)
#define AR0830_OTPM_CTRL_AUTO_RD_SUCCESS			BIT(6)
#define AR0830_OTPM_CTRL_AUTO_RD_END				BIT(5)
#define AR0830_OTPM_CTRL_AUTO_RD_START				BIT(4)
#define AR0830_OTPM_CTRL_DIS_AUTO_RD				BIT(3)
#define AR0830_OTPM_CTRL_AUTO_WR_SUCCESS			BIT(2)
#define AR0830_OTPM_CTRL_AUTO_WR_END				BIT(1)
#define AR0830_OTPM_CTRL_AUTO_WR_START				BIT(0)
#define AR0830_OTPM_RECORD					CCI_REG16(0x3342)
#define AR0830_OTPM_RECORD_TYPE(n)				((n) << 8)
#define AR0830_OTPM_RECORD_TYPE_LSC_AUTOLOAD			0x11
#define AR0830_OTPM_RECORD_TYPE_PRODUCT_ID			0x30
#define AR0830_OTPM_RECORD_TYPE_AF_CALIBRATION_1		0x31
#define AR0830_OTPM_RECORD_TYPE_AF_CALIBRATION_2		0x32
#define AR0830_OTPM_RECORD_TYPE_LSC_ILLUMINANT_1		0x34
#define AR0830_OTPM_RECORD_TYPE_LSC_ILLUMINANT_2		0x35
#define AR0830_OTPM_RECORD_TYPE_LSC_ILLUMINANT_3		0x36
#define AR0830_OTPM_RECORD_TYPE_AWB_ILLUMINANT_1		0x37
#define AR0830_OTPM_RECORD_TYPE_AWB_ILLUMINANT_2		0x38
#define AR0830_OTPM_RECORD_TYPE_AWB_ILLUMINANT_3		0x39
#define AR0830_OTPM_RECORD_TYPE_USER(n)				0x50
#define AR0830_OTPM_RECORD_LENGTH(n)				((n) << 0)
#define AR0830_OTPM_READ					CCI_REG16(0x334a)

#define AR0830_DIGITAL_GAIN_CTRL				CCI_REG16(0x36c0)
#define AR0830_DGAIN_DITHER_EN					BIT(0)

#define AR0830_PIX_DEF_CORR					CCI_REG16(0x3980)
#define AR0830_PDC_1D_DDC_EN					BIT(1)
#define AR0830_PDC_1D_NEW_FUSE_EN				BIT(0)
#define AR0830_PDC_DYN_EDGE_THRESH				CCI_REG16(0x3982)
#define AR0830_PDC_DYN_LO_DEFECT_THRESH				CCI_REG16(0x3984)
#define AR0830_PDC_DYN_HI_DEFECT_THRESH				CCI_REG16(0x3986)

#define AR0830_FRAME_PREAMBLE					CCI_REG16(0x3ec0)
#define AR0830_LINE_PREAMBLE					CCI_REG16(0x3ec2)
#define AR0830_EMBEDDED_DATA_CTRL				CCI_REG16(0x3ec6)
#define AR0830_EMBEDDED_DATA_SEL_ED				(0 << 1)
#define AR0830_EMBEDDED_DATA_SEL_ED_STATS			(7 << 1)
#define AR0830_EMBEDDED_DATA_EN					BIT(0)
#define AR0830_MIPI_TIMING_0					CCI_REG16(0x3f02)
#define AR0830_MIPI_T_HS_PREPARE(n)				((n) << 12)
#define AR0830_MIPI_T_HS_ZERO(n)				((n) << 6)
#define AR0830_MIPI_T_HS_TRAIL(n)				((n) << 1)
#define AR0830_MIPI_TIMING_1					CCI_REG16(0x3f04)
#define AR0830_MIPI_T_CLK_PREPARE(n)				((n) << 12)
#define AR0830_MIPI_T_CLK_ZERO(n)				((n) << 5)
#define AR0830_MIPI_T_CLK_TRAIL(n)				((n) << 0)
#define AR0830_MIPI_TIMING_2					CCI_REG16(0x3f06)
#define AR0830_MIPI_T_CLK_PRE(n)				((n) << 6)
#define AR0830_MIPI_T_CLK_POST(n)				((n) << 0)
#define AR0830_MIPI_TIMING_3					CCI_REG16(0x3f08)
#define AR0830_MIPI_T_LPX(n)					((n) << 7)
#define AR0830_MIPI_T_WAKE_UP(n)				((n) << 0)
#define AR0830_MIPI_TIMING_4					CCI_REG16(0x3f0a)
#define AR0830_MIPI_CONT_TX_CLK					BIT(15)
#define AR0830_MIPI_HEAVY_LP_LOAD_IN				BIT(14)
#define AR0830_MIPI_HRES_IN					BIT(13)
#define AR0830_MIPI_T_HS_EXIT(n)				((n) << 7)
#define AR0830_MIPI_T_INIT(n)					((n) << 0)
#define AR0830_MIPI_TIMING_5					CCI_REG16(0x3f0c)
#define AR0830_MIPI_T_BGAP(n)					((n) << 0)
#define AR0830_MIPI_JPEG_PN9_DATA_TYPE				CCI_REG16(0x3f18)
#define AR0830_MIPI_BIG_ENDIAN					BIT(15)
#define AR0830_MIPI_VCI_MODE					BIT(14)
#define AR0830_MIPI_DATA_TYPE_P9(n)				((n) << 8)
#define AR0830_MIPI_VIRTUAL_CHANNEL_PRG(n)			((n) << 6)
#define AR0830_MIPI_DATA_TYPE_JPEG8(n)				((n) << 0)
#define AR0830_MIPI_DATA_TYPE_INTERLEAVE			CCI_REG16(0x3f1a)
#define AR0830_MIPI_DATA_TYPE_DUMMY(n)				((n) << 8)
#define AR0830_MIPI_DATA_TYPE_XMIT(n)				(n)

#define AR0830_MIPI_INIT_CALIBRATION_TSKEWCAL			CCI_REG16(0x3f1c)
#define AR0830_MIPI_PHY_TRIM_LSB				CCI_REG16(0x3f1e)
#define AR0830_MIPI_PHY_TRIM_MSB				CCI_REG16(0x3f20)

#define AR0830_OTPM_REGULATOR_CTRL				CCI_REG16(0x3f7c)
#define AR0830_OTPM_REGULATOR_CTRL_OFF				BIT(0)

#define AR0830_MIPI_EXTRA_CONFIG				CCI_REG16(0x3f7e)
#define AR0830_MIPI_PADDING_DATA(n)				((n) << 6)
#define AR0830_MIPI_PADDING_MANUAL				BIT(4)
#define AR0830_MIPI_PADDING_DISABLE				BIT(3)
#define AR0830_MIPI_VCI_OPTION(n)				((n) << 0)

#define AR0830_DYNAMIC_SEQUENCER_DATA				CCI_REG16(0x4000)

#define AR0830_OTPM_DATA					CCI_REG16(0x5000)
#define AR0830_OTPM_DATA_LEN					512U

#define AR0830_TEST_DATA_RED_T2					CCI_REG16(0x5602)
#define AR0830_TEST_DATA_GREENR_T2				CCI_REG16(0x5604)
#define AR0830_TEST_DATA_BLUE_T2				CCI_REG16(0x5606)
#define AR0830_TEST_DATA_GREENB_T2				CCI_REG16(0x5608)

/*
 * The pixel array contains 3856x2176 optically transparent pixels, including 8
 * border pixels on each side.
 */
#define AR0830_PIXEL_ARRAY_WIDTH		3856U
#define AR0830_PIXEL_ARRAY_HEIGHT		2176U
#define AR0830_PIXEL_ARRAY_ACTIVE_LEFT		0U
#define AR0830_PIXEL_ARRAY_ACTIVE_TOP		0U
#define AR0830_PIXEL_ARRAY_ACTIVE_WIDTH		3856U
#define AR0830_PIXEL_ARRAY_ACTIVE_HEIGHT	2176U

#define AR0830_OUTPUT_MIN_WIDTH			4U
#define AR0830_OUTPUT_MIN_HEIGHT		2U
#define AR0830_OUTPUT_DEF_WIDTH			3840U
#define AR0830_OUTPUT_DEF_HEIGHT		2160U

/* Embedded metadata stream height */
#define AR0830_EMBEDDED_DATA_HEIGHT		2U

/*
 * The minimum horizontal blanking is not defined beside ensuring it covers the
 * framing. 200 should be a large enough safe value. It could be lowered with
 * more precise calculations.
 *
 * The minimum vertical blanking is 6 lines when automatic black level
 * compensation is disabled, 14 when it is enabled, and 12 in binning mode. Use
 * the maximum of those values for now. This value doubles in Li-HDR mode.
 */
#define AR0830_MIN_HBLANK			200U
#define AR0830_DEF_HBLANK			672U
#define AR0830_MIN_VBLANK			14U
#define AR0830_DEF_VBLANK			56U

#define AR0830_DEF_EXPOSURE			26U

#define AR0830_FRAME_LENGTH_OVERHEAD		320

#define AR0830_HDR_VC				1

#define AR0830_MAX_EXPOSURES			2

enum ar0830_pad_ids {
	AR0830_PAD_SOURCE = 0,
	AR0830_PAD_IMAGE,
	AR0830_PAD_EDATA,
	AR0830_NUM_PADS,
};

enum ar0830_stream_ids {
	AR0830_STREAM_IMAGE,
	AR0830_STREAM_HDR,
	AR0830_STREAM_EDATA,
};

enum ar0830_cfa {
	AR0830_CFA_RGB,
	AR0830_CFA_MONO,
	AR0830_CFA_RGB_IR,
};

enum ar0830_hdr_mode {
	AR0830_HDR_MODE_DISABLED,
	AR0830_HDR_MODE_DOL_1VC,
	AR0830_HDR_MODE_DOL_2VC,
};

struct ar0830_model {
	enum ar0830_cfa cfa;
};

struct ar0830_format_info {
	u32 mbus;
	u32 edata;
	u16 bpp;
	u16 dt;
};

static const struct ar0830_model ar0830_model_rgb = {
	.cfa = AR0830_CFA_RGB,
};

static const struct ar0830_model ar0830_model_mono = {
	.cfa = AR0830_CFA_MONO,
};

static const struct ar0830_model ar0830_model_rgb_ir = {
	.cfa = AR0830_CFA_RGB_IR,
};

/*
 * Keep the entries sorted by descending bit depth. The top entry is used as
 * the default media bus code, as well as the native code for the image pad.
 */
static const struct ar0830_format_info ar0830_formats[] = {
	{
/* RAW12 is only available in eDR mode, not supported yet.
		.mbus = MEDIA_BUS_FMT_SGRBG12_1X12,
		.edata = MEDIA_BUS_FMT_META_12,
		.bpp = 12,
		.dt = MIPI_CSI2_DT_RAW12,
	}, { */
		.mbus = MEDIA_BUS_FMT_SGRBG10_1X10,
		.edata = MEDIA_BUS_FMT_META_10,
		.bpp = 10,
		.dt = MIPI_CSI2_DT_RAW10,
	}, {
		.mbus = MEDIA_BUS_FMT_SGRBG8_1X8,
		.edata = MEDIA_BUS_FMT_META_8,
		.bpp = 8,
		.dt = MIPI_CSI2_DT_RAW8,
	},
};

static const char * const ar0830_supply_name[] = {
	"vddio",
	"vdd",
	"vaa",
};

struct ar0830 {
	struct device *dev;

	struct regmap *regmap;
	struct clk *clk;
	struct gpio_desc *reset;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ar0830_supply_name)];

	struct ccs_pll pll;

	struct v4l2_fwnode_endpoint bus_cfg;
	u64 valid_link_freqs[ARRAY_SIZE(ar0830_formats)];
	u32 valid_formats;

	struct v4l2_subdev sd;
	struct media_pad pads[AR0830_NUM_PADS];

	const struct ar0830_model *model;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct {
		struct v4l2_ctrl *exposure;
		struct v4l2_ctrl *exposure_multi;
	};
	struct {
		struct v4l2_ctrl *again;
		struct v4l2_ctrl *dgain;
	};
	struct v4l2_ctrl *test_data[4];
	struct {
		struct v4l2_ctrl *hflip;
		struct v4l2_ctrl *vflip;
	};
	struct v4l2_ctrl *hdr_mode;

	u64 enabled_streams;
};

static inline struct ar0830 *to_ar0830(struct v4l2_subdev *sd)
{
	return container_of(sd, struct ar0830, sd);
}

static const struct ar0830_format_info *
ar0830_format_info(struct ar0830 *sensor, u32 code, bool use_def)
{
	const struct ar0830_format_info *def = NULL;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ar0830_formats); ++i) {
		const struct ar0830_format_info *info = &ar0830_formats[i];

		if (!(sensor->valid_formats & BIT(i)))
			continue;

		if (info->mbus == code)
			return info;

		if (!def)
			def = info;
	}

	return use_def ? def : NULL;
}

/* -----------------------------------------------------------------------------
 * Hardware configuration
 */

#define ar0830_read_poll_timeout(sensor, addr, val, cond, sleep_us, timeout_us) \
({ \
	int __ret, __err; \
	__ret = read_poll_timeout(cci_read, __err, __err || (cond), sleep_us, \
				  timeout_us, false, (sensor)->regmap, addr, \
				  &(val), NULL); \
	__ret ? : __err; \
})

static const u16 ar0830_sequencer_10bit_900mhz[] = {
	0x011b, 0x212a, 0x45ff, 0xffff, 0x0810, 0x0225, 0x108f, 0x3003,
	0x92f0, 0x0097, 0x30d8, 0xf007, 0x919a, 0xf001, 0x99f0, 0x0285,
	0xf000, 0x30c0, 0xf004, 0x8b89, 0xf007, 0x9cf0, 0x0082, 0x3018,
	0x8bb1, 0xf001, 0xb6f0, 0x0021, 0x58f0, 0x0f99, 0xf000, 0x98f0,
	0x03a2, 0xf003, 0xa296, 0xb4f0, 0x029d, 0xf004, 0xa1f0, 0x20a1,
	0xf004, 0x9df0, 0x008b, 0xf000, 0x1009, 0x83f0, 0x0088, 0xf002,
	0x3600, 0xf003, 0x9088, 0xf004, 0x3600, 0x83f0, 0x138b, 0xf014,
	0xa3f0, 0x03a3, 0xf004, 0x9df0, 0x04a1, 0xf020, 0xa1f0, 0x5821,
	0xedb4, 0x40c2, 0xf000, 0x1ff6, 0xf001, 0x3003, 0x84f0, 0x008b,
	0xf007, 0x86f0, 0x0086, 0xf005, 0x8080, 0x8202, 0x0887, 0x30c0,
	0xf000, 0x3600, 0xf010, 0x3600, 0xf000, 0x30c0, 0x8702, 0x0882,
	0x8080, 0xf000, 0x8202, 0x0887, 0x30c0, 0xf000, 0x3600, 0xf00f,
	0x3600, 0xf000, 0x30c0, 0x8702, 0x0882, 0xf000, 0x80f0, 0x309f,
	0xf027, 0x1300, 0xf01c, 0xb7e0, 0xf000, 0x0401, 0xf003, 0x82f0,
	0x0302, 0x0885, 0xf015, 0x8587, 0xf033, 0x87f1, 0x8388, 0xf005,
	0x88f0, 0x0189, 0xf000, 0x0048, 0xf002, 0x86f0, 0x0482, 0xf017,
	0x8af0, 0x1780, 0xf004, 0xe0e0, 0xf000, 0x0401, 0xf015, 0x020c,
	0xf016, 0x87f0, 0x0287, 0xf061, 0xe839, 0x20f0, 0x0534, 0x90f0,
	0x0032, 0x48f0, 0x0039, 0x20f0, 0x0e39, 0x20f0, 0x0032, 0x48f0,
	0x0034, 0x90f0, 0x05c1, 0x1bf0, 0x0439, 0x20f0, 0x03b0, 0xf000,
	0x0208, 0xf0aa, 0xb0f0, 0x1ce9, 0x8a00, 0x05f0, 0x93e0, 0xe0e0,
	0xf063, 0x0830, 0x0205, 0x108f, 0x3003, 0x92f0, 0x0097, 0x30d8,
	0xf007, 0x919a, 0xf001, 0x99f0, 0x0285, 0xf000, 0x30c0, 0xf004,
	0x8b89, 0xf007, 0x9cf0, 0x0082, 0x3018, 0x8bb1, 0xf001, 0xb6f0,
	0x009c, 0xf00f, 0x99f0, 0x0098, 0xf000, 0x2148, 0xf001, 0xa2f0,
	0x03a2, 0x96b4, 0xf002, 0x9df0, 0x04a1, 0xf020, 0xa1f0, 0x049d,
	0xf000, 0x8bf0, 0x0010, 0x0983, 0xf000, 0x88f0, 0x0236, 0x00f0,
	0x0390, 0x88f0, 0x0436, 0x0083, 0xf013, 0x8bf0, 0x14a3, 0xf003,
	0xa3f0, 0x049d, 0xf004, 0xa1f0, 0x20a1, 0xf057, 0x21ed, 0xb440,
	0xc284, 0x1ff6, 0x0840, 0xf000, 0x3003, 0x86f0, 0x0080, 0x8082,
	0x0208, 0x8736, 0xc0f0, 0x0236, 0xc087, 0x0208, 0x8280, 0x8082,
	0x0208, 0x8736, 0xc0f0, 0x0236, 0xc087, 0x0208, 0x8280, 0x8082,
	0x0208, 0x8736, 0xc0f0, 0x0236, 0xc087, 0x0208, 0x8280, 0x8082,
	0x0208, 0x8736, 0xc0f0, 0x0236, 0xc087, 0x9ff0, 0x0002, 0x0df0,
	0x1313, 0x00f0, 0x1cb7, 0xe0e0, 0xf013, 0x80f0, 0x3102, 0x3410,
	0xcf30, 0x03f0, 0x00b2, 0x30c0, 0x3018, 0x97b5, 0xf004, 0x91f0,
	0x009a, 0xf001, 0x99f0, 0x0330, 0x18f0, 0x0085, 0xf000, 0x30c0,
	0x9e40, 0x4220, 0x1889, 0x4104, 0x82a0, 0xf002, 0x8b9c, 0xf010,
	0x99f0, 0x0098, 0xf003, 0xa296, 0xf001, 0xb4a2, 0xf004, 0x9df0,
	0x04a1, 0xf028, 0x8ba1, 0x1009, 0x83f0, 0x0136, 0x00f0, 0x009d,
	0x88f0, 0x0888, 0xf000, 0x3600, 0x8390, 0xf096, 0x8bf0, 0x0ca3,
	0xf003, 0xa3f0, 0x049d, 0xf004, 0xa1f0, 0x20a1, 0xf057, 0x9db4,
	0xf015, 0x8b91, 0x848e, 0xf01e, 0xb8f1, 0x9fb2, 0xf060, 0xa6b9,
	0x848e, 0xf004, 0x0202, 0xf015, 0xb2f0, 0x0691, 0x83b8, 0xf000,
	0x3600, 0xf00d, 0x3600, 0x83f0, 0x029c, 0xf008, 0x9cf0, 0x128b,
	0xf006, 0x3018, 0xa3f0, 0x04a3, 0xf003, 0x9df0, 0x7e30, 0x189d,
	0xf002, 0x8bf0, 0x0082, 0xf004, 0x30c0, 0xf014, 0x30c0, 0xf004,
	0x82f0, 0x0d90, 0xf002, 0x8bf0, 0x018c, 0x8ff0, 0x3e30, 0x18a2,
	0xf003, 0xa2f0, 0x049d, 0xf036, 0x9df0, 0x0a30, 0x1889, 0xb5f0,
	0x018b, 0xf002, 0x97f0, 0x0017, 0xa621, 0xcd40, 0xc230, 0x0710,
	0x4984, 0xf00c, 0x80f0, 0x1486, 0xf000, 0x86f0, 0x0c80, 0x8283,
	0x8730, 0xc036, 0x00f0, 0x1030, 0xc036, 0x0087, 0x8382, 0x8080,
	0xf000, 0x8283, 0x8730, 0xc036, 0x00f0, 0x0f30, 0xc0f0, 0x0036,
	0x0087, 0x8382, 0xf000, 0x80f1, 0xc5b8, 0xf00d, 0xb7f0, 0x019f,
	0xf02b, 0x1300, 0xb981, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0,
	0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0,
	0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0,
	0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0,
	0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0,
	0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0,
	0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0,
	0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0,
	0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0,
	0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0,
	0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0,
	0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0,
	0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0,
	0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0,
	0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0,
	0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0,
	0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0,
	0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0,
	0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0,
	0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0,
	0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0, 0xe0e0,
	0xe0e0, 0xe0e0, 0xe0e0,
};

static const struct cci_reg_sequence ar0830_sequencer_hdr[] = {
	{ CCI_REG16(0x41e6), 0x0c36 },
	{ CCI_REG16(0x41f6), 0x0c36 },
	{ CCI_REG16(0x4206), 0x0c36 },
	{ CCI_REG16(0x4216), 0x0c36 },
	{ CCI_REG16(0x421a), 0xf001 },
	{ CCI_REG16(0x421c), 0x020d },
	{ CCI_REG16(0x421e), 0xf000 },
	{ CCI_REG16(0x4220), 0x1300 },
	{ CCI_REG16(0x4222), 0xf000 },
	{ CCI_REG16(0x4224), 0x9ff0 },
	{ CCI_REG16(0x4226), 0x05b7 },
	{ CCI_REG16(0x4228), 0xe0e0 },
};

static const struct cci_reg_sequence ar0830_analog_setup[] = {
	{ CCI_REG16(0x44c6), 0x54e2 },
	{ CCI_REG16(0x44c4), 0x0fd3 },
	{ CCI_REG16(0x44ba), 0x3349 },
};

static const struct cci_reg_sequence ar0830_analog_setup_hdr[] = {
	{ CCI_REG16(0x44bc), 0xaaaa },
	{ CCI_REG16(0x44be), 0x86f0 },
	{ CCI_REG16(0x44c0), 0x0087 },
	{ CCI_REG16(0x44c6), 0x54e3 },
	{ CCI_REG16(0x44c8), 0x2a41 },
	{ CCI_REG16(0x44cc), 0x8888 },
	{ CCI_REG16(0x44ca), 0x8a0e },
	{ CCI_REG16(0x44ce), 0x8b64 },
	{ CCI_REG16(0x44d0), 0x175d },
	{ CCI_REG16(0x44d2), 0x098b },
	{ CCI_REG16(0x44d6), 0xb206 },
	{ CCI_REG16(0x44d8), 0xaaf6 },
	{ CCI_REG16(0x44da), 0xc001 },
	{ CCI_REG16(0x340e), 0xa18b },
	{ CCI_REG16(0x44de), 0x1ab5 },
	{ CCI_REG16(0x44e0), 0x3035 },
	{ CCI_REG16(0x44e2), 0x3021 },
	{ CCI_REG16(0x44be), 0x86f0 },
	{ CCI_REG16(0x32a4), 0x0000 },
	{ AR0830_DIGITAL_GAIN_CTRL, AR0830_DGAIN_DITHER_EN },
	{ CCI_REG16(0x44ba), 0x3349 },
	{ CCI_REG16(0x44c4), 0x0fd3 },
};

static const struct cci_reg_sequence ar0830_pdc_config_rgb[] = {
	{ AR0830_PDC_DYN_EDGE_THRESH, 0xac70 },
	{ AR0830_PDC_DYN_LO_DEFECT_THRESH, 0xfa98 },
	{ AR0830_PDC_DYN_HI_DEFECT_THRESH, 0xfc3f },
};

static const struct cci_reg_sequence ar0830_pdc_config_mono[] = {
	{ AR0830_PDC_DYN_EDGE_THRESH, 0xac20 },
	{ AR0830_PDC_DYN_LO_DEFECT_THRESH, 0x8040 },
	{ AR0830_PDC_DYN_HI_DEFECT_THRESH, 0x6040 },
};

static const struct cci_reg_sequence ar0830_pixel_settings_fast[] = {
	/* Improve Pixel FPN and Dark Shading for LLPCK < 0x2340 */
	{ CCI_REG16(0x3284), 0x8100 },
	{ CCI_REG16(0x44f4), 0x2a2a },
	{ CCI_REG16(0x44f6), 0x8b2b },
	{ CCI_REG16(0x44f8), 0x6462 },
	{ CCI_REG16(0x4062), 0xf016 },
	{ CCI_REG16(0x40ce), 0x1d9f },
	{ CCI_REG16(0x549e), 0x14e3 },
};

static const struct cci_reg_sequence ar0830_pixel_settings_slow[] = {
	/* Improve Pixel FPN and Dark Shading for LLPCK >= 0x2340 */
	{ CCI_REG16(0x3284), 0x8100 },
	{ CCI_REG16(0x44f4), 0x2a2a },
	{ CCI_REG16(0x44f6), 0x8b2b },
	{ CCI_REG16(0x44f8), 0x6462 },
	{ CCI_REG16(0x4062), 0xf016 },
	{ CCI_REG16(0x40cc), 0x80f2 },
	{ CCI_REG16(0x40ce), 0x479f },
	{ CCI_REG16(0x549e), 0x14e3 },
};

static const struct cci_reg_sequence ar0830_gain_table[] = {
	/* Analog gain LUT */
	{ CCI_REG16(0x5500), 0x0000 },
	{ CCI_REG16(0x5502), 0x0001 },
	{ CCI_REG16(0x5504), 0x0006 },
	{ CCI_REG16(0x5506), 0x0008 },
	{ CCI_REG16(0x5508), 0x000f },
	{ CCI_REG16(0x550a), 0x0010 },
	{ CCI_REG16(0x550c), 0x0011 },
	{ CCI_REG16(0x550e), 0x0012 },
	{ CCI_REG16(0x5510), 0x0016 },
	{ CCI_REG16(0x5512), 0x0018 },
	{ CCI_REG16(0x5514), 0x0021 },
	{ CCI_REG16(0x5516), 0x0023 },
	{ CCI_REG16(0x5518), 0x0026 },
	{ CCI_REG16(0x551a), 0x0028 },
	{ CCI_REG16(0x551c), 0x002f },
	{ CCI_REG16(0x551e), 0x0030 },
	/* Coarse Table1 */
	{ CCI_REG16(0x5400), 0x0100 },
	{ CCI_REG16(0x5402), 0x2106 },
	{ CCI_REG16(0x5404), 0x1103 },
	{ CCI_REG16(0x5406), 0x3103 },
	{ CCI_REG16(0x5408), 0x6103 },
	{ CCI_REG16(0x540a), 0x9103 },
	{ CCI_REG16(0x540c), 0xa103 },
	{ CCI_REG16(0x540e), 0xd103 },
	{ CCI_REG16(0x5410), 0xf110 },
	{ CCI_REG16(0x5412), 0xe102 },
	{ CCI_REG16(0x5414), 0xf15e },
	{ CCI_REG16(0x5416), 0xf1ee },
	{ CCI_REG16(0x5418), 0xf2ba },
	{ CCI_REG16(0x541a), 0xf3da },
	{ CCI_REG16(0x541c), 0xf571 },
	{ CCI_REG16(0x541e), 0xf7b0 },
	{ CCI_REG16(0x5420), 0xfadd },
	{ CCI_REG16(0x5422), 0xff58 },
	{ CCI_REG16(0x5424), 0xfffa },
	{ CCI_REG16(0x5426), 0x5557 },
	{ CCI_REG16(0x5428), 0x0005 },
	/* Zone Table1 */
	{ CCI_REG16(0x542a), 0xa550 },
	{ CCI_REG16(0x542c), 0xaaaa },
	{ CCI_REG16(0x542e), 0x000a },

	{ CCI_REG16(0x5460), 0x2269 },
	{ CCI_REG16(0x5462), 0x0b8f },
	{ CCI_REG16(0x5464), 0x0b8f },
	{ CCI_REG16(0x5466), 0x098b },
	{ CCI_REG16(0x5498), 0x2263 },
	{ CCI_REG16(0x549a), 0x54e2 },
	{ CCI_REG16(0x549c), 0x54e3 },
	{ CCI_REG16(0x549e), 0x54e3 },

	{ AR0830_GAIN_TABLE_CTRL, AR0830_GAIN_TABLE_ZONE_REGISTER_UPDATE(255) |
				  AR0830_GAIN_TABLE_EN },
};

static const struct cci_reg_sequence ar0830_gain_table_hdr[] = {
	/* Analog gain LUT */
	{ CCI_REG16(0x5500), 0x0000 },
	{ CCI_REG16(0x5502), 0x0001 },
	{ CCI_REG16(0x5504), 0x0006 },
	{ CCI_REG16(0x5506), 0x0008 },
	{ CCI_REG16(0x5508), 0x000f },
	{ CCI_REG16(0x550a), 0x0010 },
	{ CCI_REG16(0x550c), 0x0011 },
	{ CCI_REG16(0x550e), 0x0012 },
	{ CCI_REG16(0x5510), 0x0016 },
	{ CCI_REG16(0x5512), 0x0018 },
	{ CCI_REG16(0x5514), 0x0021 },
	{ CCI_REG16(0x5516), 0x0023 },
	{ CCI_REG16(0x5518), 0x0026 },
	{ CCI_REG16(0x551a), 0x0028 },
	{ CCI_REG16(0x551c), 0x002f },
	{ CCI_REG16(0x551e), 0x0030 },
	/* Coarse Table1 */
	{ CCI_REG16(0x5430), 0x0100 },
	{ CCI_REG16(0x5432), 0x2106 },
	{ CCI_REG16(0x5434), 0x1103 },
	{ CCI_REG16(0x5436), 0x3103 },
	{ CCI_REG16(0x5438), 0x6103 },
	{ CCI_REG16(0x543a), 0x9103 },
	{ CCI_REG16(0x543c), 0xa103 },
	{ CCI_REG16(0x543e), 0xd103 },
	{ CCI_REG16(0x5440), 0xf110 },
	{ CCI_REG16(0x5442), 0xf139 },
	{ CCI_REG16(0x5444), 0xf1bb },
	{ CCI_REG16(0x5446), 0xf271 },
	{ CCI_REG16(0x5448), 0xf374 },
	{ CCI_REG16(0x544a), 0xf4e0 },
	{ CCI_REG16(0x544c), 0xf6e3 },
	{ CCI_REG16(0x544e), 0xf9bb },
	{ CCI_REG16(0x5450), 0xfdbf },
	{ CCI_REG16(0x5452), 0xfdbf },
	{ CCI_REG16(0x5454), 0xfffa },
	{ CCI_REG16(0x5456), 0x5557 },
	{ CCI_REG16(0x5458), 0x0005 },
	/* Zone Table1 */
	{ CCI_REG16(0x545a), 0xa550 },
	{ CCI_REG16(0x545c), 0xaaaa },
	{ CCI_REG16(0x545e), 0x000a },

	{ CCI_REG16(0x54a0), 0x2269 },
	{ CCI_REG16(0x54a2), 0x098b },
	{ CCI_REG16(0x54a4), 0x098b },
	{ CCI_REG16(0x54a6), 0x098b },
	{ CCI_REG16(0x54d8), 0x2263 },
	{ CCI_REG16(0x54da), 0x54e3 },
	{ CCI_REG16(0x54dc), 0x54e3 },
	{ CCI_REG16(0x54de), 0x54e3 },

	{ AR0830_GAIN_TABLE_CTRL, AR0830_GAIN_TABLE_ZONE_REGISTER_UPDATE(0) |
				  AR0830_GAIN_TABLE_SEL_ZT2 |
				  AR0830_GAIN_TABLE_SEL_GT2 |
				  AR0830_GAIN_TABLE_EN },
};

static int ar0830_configure_pll(struct ar0830 *sensor)
{
	int ret = 0;

	cci_write(sensor->regmap, CCS_R_PRE_PLL_CLK_DIV,
		  sensor->pll.vt_fr.pre_pll_clk_div, &ret);
	cci_write(sensor->regmap, CCS_R_PLL_MULTIPLIER,
		  sensor->pll.vt_fr.pll_multiplier, &ret);
	cci_write(sensor->regmap, CCS_R_VT_PIX_CLK_DIV,
		  sensor->pll.vt_bk.pix_clk_div, &ret);
	cci_write(sensor->regmap, CCS_R_VT_SYS_CLK_DIV,
		  sensor->pll.vt_bk.sys_clk_div, &ret);
	cci_write(sensor->regmap, CCS_R_OP_PRE_PLL_CLK_DIV,
		  sensor->pll.op_fr.pre_pll_clk_div, &ret);
	cci_write(sensor->regmap, CCS_R_OP_PLL_MULTIPLIER,
		  sensor->pll.op_fr.pll_multiplier, &ret);
	cci_write(sensor->regmap, CCS_R_OP_PIX_CLK_DIV,
		  sensor->pll.op_bk.pix_clk_div, &ret);
	cci_write(sensor->regmap, CCS_R_OP_SYS_CLK_DIV,
		  sensor->pll.op_bk.sys_clk_div, &ret);

	return ret;
}

static int ar0830_configure_mipi(struct ar0830 *sensor,
				 const struct ar0830_format_info *info)
{
	unsigned int num_lanes = sensor->bus_cfg.bus.mipi_csi2.num_data_lanes;
	bool cont_clk = !(sensor->bus_cfg.bus.mipi_csi2.flags &
			  V4L2_MBUS_CSI2_NONCONTINUOUS_CLOCK);
	struct phy_configure_opts_mipi_dphy cfg;
	unsigned int tskewcal;
	unsigned int bgap;
	int ret = 0;

	cci_write(sensor->regmap, CCS_R_CSI_LANE_MODE, num_lanes - 1, &ret);

	cci_write(sensor->regmap, AR0830_FRAME_PREAMBLE, 111, &ret);
	cci_write(sensor->regmap, AR0830_LINE_PREAMBLE, 52, &ret);

	/*
	 * Compute the D-PHY timings. The PHY helper provides timings expressed
	 * in time units (mostly picoseconds), convert them to OP pixel clock
	 * units.
	 */
	phy_mipi_dphy_get_default_config_for_hsclk(sensor->pll.link_freq * 2,
						   num_lanes, &cfg);

	dev_info(sensor->dev, "MIPI CLK: pre %u, post %u, prepare %u, zero %u, trail %u\n",
		 cfg.clk_pre, cfg.clk_post, cfg.clk_prepare,
		 cfg.clk_zero, cfg.clk_trail);
	dev_info(sensor->dev, "MIPI HS: exit %u, prepare %u, zero %u, trail %u\n",
		 cfg.hs_exit, cfg.hs_prepare, cfg.hs_zero, cfg.hs_trail);
	dev_info(sensor->dev, "MIPI timings: lpx %u, init %u, wakeup %u\n",
		 cfg.lpx, cfg.init, cfg.wakeup);
	dev_info(sensor->dev, "Converting with OP pix clk %u.%03uMHz\n",
		 sensor->pll.op_bk.pix_clk_freq_hz / 1000000,
		 (sensor->pll.op_bk.pix_clk_freq_hz / 1000) % 1000);

	/* cfg->clk_pre is the exception, and expressed in UIs. */
	cfg.clk_pre = DIV_ROUND_UP(cfg.clk_pre, sensor->pll.op_bk.pix_clk_div);

#define AR0830_CONVERT_DPHY_PARAM(param, unit) \
	DIV64_U64_ROUND_UP((u64)(param) * sensor->pll.op_bk.pix_clk_freq_hz, \
			   unit)

	cfg.clk_post = AR0830_CONVERT_DPHY_PARAM(cfg.clk_post, PSEC_PER_SEC);
	cfg.clk_prepare = AR0830_CONVERT_DPHY_PARAM(cfg.clk_prepare, PSEC_PER_SEC);
	cfg.clk_trail = AR0830_CONVERT_DPHY_PARAM(cfg.clk_trail, PSEC_PER_SEC);
	cfg.clk_zero = AR0830_CONVERT_DPHY_PARAM(cfg.clk_zero, PSEC_PER_SEC);
	cfg.hs_exit = AR0830_CONVERT_DPHY_PARAM(cfg.hs_exit, PSEC_PER_SEC);
	cfg.hs_prepare = AR0830_CONVERT_DPHY_PARAM(cfg.hs_prepare, PSEC_PER_SEC);
	cfg.hs_trail = AR0830_CONVERT_DPHY_PARAM(cfg.hs_trail, PSEC_PER_SEC);
	cfg.hs_zero = AR0830_CONVERT_DPHY_PARAM(cfg.hs_zero, PSEC_PER_SEC);
	cfg.lpx = AR0830_CONVERT_DPHY_PARAM(cfg.lpx, PSEC_PER_SEC);

	/*
	 * cfg->init and cfg->wakeup are expressed in microseconds, and T_INIT
	 * and T_WAKEUP in 1024 and 8192 OP pix clock units respectively.
	 */
	cfg.init = AR0830_CONVERT_DPHY_PARAM(cfg.init, USEC_PER_SEC * 1024);
	cfg.wakeup = AR0830_CONVERT_DPHY_PARAM(cfg.wakeup, USEC_PER_SEC * 8192);

	/*
	 * T_BGAP is documented in publicly available datasheets for other
	 * sensors as the time to enable the bandgap [regulator] before driving
	 * the LP drivers. It is expressed in 512 OP pixel clock units, but the
	 * hardware requirements are not documented. The values programmed in
	 * the sensor seem to vary between 40µs and 45µs. Use the latter for
	 * safety.
	 */
	bgap = AR0830_CONVERT_DPHY_PARAM(45, USEC_PER_SEC * 512);

/*	cfg.clk_pre = 3;
	cfg.clk_post = 15;
	cfg.clk_prepare = 7;
	cfg.clk_zero = 45;
	cfg.clk_trail = 10;
	cfg.hs_exit = 16;
	cfg.hs_prepare = 8;
	cfg.hs_zero = 15;
	cfg.hs_trail = 11;
	cfg.lpx = 9;
	cfg.init = 15;
	cfg.wakeup = 19;
	bgap = 12;*/

	cci_write(sensor->regmap, AR0830_MIPI_TIMING_0,
		  AR0830_MIPI_T_HS_PREPARE(cfg.hs_prepare) |
		  AR0830_MIPI_T_HS_ZERO(cfg.hs_zero) |
		  AR0830_MIPI_T_HS_TRAIL(cfg.hs_trail), &ret);
	cci_write(sensor->regmap, AR0830_MIPI_TIMING_1,
		  AR0830_MIPI_T_CLK_PREPARE(cfg.clk_prepare) |
		  AR0830_MIPI_T_CLK_ZERO(cfg.clk_zero) |
		  AR0830_MIPI_T_CLK_TRAIL(cfg.clk_trail), &ret);
	cci_write(sensor->regmap, AR0830_MIPI_TIMING_2,
		  AR0830_MIPI_T_CLK_PRE(cfg.clk_pre) |
		  AR0830_MIPI_T_CLK_POST(cfg.clk_post), &ret);
	cci_write(sensor->regmap, AR0830_MIPI_TIMING_3,
		  AR0830_MIPI_T_LPX(cfg.lpx) |
		  AR0830_MIPI_T_WAKE_UP(cfg.wakeup), &ret);
	cci_write(sensor->regmap, AR0830_MIPI_TIMING_4,
		  (cont_clk ? AR0830_MIPI_CONT_TX_CLK : 0) |
		  AR0830_MIPI_T_HS_EXIT(cfg.hs_exit) |
		  AR0830_MIPI_T_INIT(cfg.init), &ret);
	cci_write(sensor->regmap, AR0830_MIPI_TIMING_5,
		  AR0830_MIPI_T_BGAP(bgap), &ret);

	/*
	 * The unit for TSKEWCAL is not specified, assume it is also expressed
	 * in OP pix clock cycles. The minimum value required by the MIPI D-PHY
	 * specification is 2^15 (32768) UIs.
	 */
	tskewcal = DIV_ROUND_UP(32768, sensor->pll.bits_per_pixel);
//	tskewcal = 3317;
	cci_write(sensor->regmap, AR0830_MIPI_INIT_CALIBRATION_TSKEWCAL,
		  tskewcal, &ret);

	cci_write(sensor->regmap, AR0830_MIPI_PHY_TRIM_MSB,
		  0x8008, &ret);

	/*
	 * Expected:
	 *
	 * MIPI CLK: pre 3, post 15, prepare 7, zero 45, trail 10
	 * MIPI HS: exit 16, prepare 8, zero 15, trail 11
	 * MIPI timings: lpx 9, init 15, wakeup 19, bgap 12, tskewcal 3317
	 */
	dev_info(sensor->dev, "MIPI CLK: pre %u, post %u, prepare %u, zero %u, trail %u\n",
		 cfg.clk_pre, cfg.clk_post, cfg.clk_prepare,
		 cfg.clk_zero, cfg.clk_trail);
	dev_info(sensor->dev, "MIPI HS: exit %u, prepare %u, zero %u, trail %u\n",
		 cfg.hs_exit, cfg.hs_prepare, cfg.hs_zero, cfg.hs_trail);
	dev_info(sensor->dev, "MIPI timings: lpx %u, init %u, wakeup %u, bgap %u, tskewcal %u\n",
		 cfg.lpx, cfg.init, cfg.wakeup, bgap, tskewcal);

	return ret;
}

static enum ar0830_hdr_mode ar0830_hdr_mode(struct ar0830 *sensor,
					    const struct v4l2_subdev_state *state)
{
	if (state->routing.routes[1].flags & V4L2_SUBDEV_ROUTE_FL_ACTIVE)
		return sensor->hdr_mode->val + 1;
	else
		return AR0830_HDR_MODE_DISABLED;
}

static int ar0830_set_hdr(struct ar0830 *sensor, unsigned int hdr_mode)
{
	/*
	 * The AR0830 supports line-interleaved HDR with two exposures (DOL) or
	 * two gains (DCG). For DOL, the following features are supportes:
	 *
	 * - Combined or separate analog and digital gains
	 * - Exposures ratio or direct control of short exposure
	 * - Optional padding rows (with configurable DT, defaults to NULL)
	 * - Configurable VCs and DTs
	 *
	 * For now, hardcode the HDR parameters.
	 *
	 * The following registers are related to HDR:
	 *
	 * 0x0202 CCS_R_COARSE_INTEGRATION_TIME
	 * 0x0220 CCS_R_HDR_MODE
	 * 0x0222 CCS_R_EXPOSURE_RATIO
	 * 0x0224 CCS_R_DIRECT_SHORT_INTEGRATION_TIME
	 *
	 * 0x3040 AR0830_READ_MODE
	 *	  - [7:4] DELAY_T2_SHUTTER
	 *	  - [3:2] NUM_EXPOSURE
	 *	  - [1:0] HDR_TYPE
	 * 0x3042 AR0830_T1_TO_T2_DIST_CTRL
	 *	  - [15] ENABLE_FIXED_DIST
	 *	  - [14:0] T1_TO_T2_DIST
	 * 0x3062 AR0830_GLOBAL_GAIN_CODE
	 *	  - [15:8] SHORT_GLOBAL_GAIN_CODE
	 *	  - [7:0] GLOBAL_GAIN_CODE
	 * 0x3f18 AR0830_MIPI_JPEG_PN9_DATA_TYPE
	 *	  - [14] MIPI_VCI_MODE
	 *	  - [7:6] MIPI_VIRTUAL_CHAN_PRG
	 * 0x3f1a AR0830_MIPI_DATA_TYPE_INTERLEAVE
	 *	  - [13:8] MIPI_DATA_TYPE_DUMMY
	 *	  - [5:0] MIPI_DATA_TYPE_XMIT
	 * 0x3f7e AR0830_MIPI_EXTRA_CONFIG
	 *	  - [15:6] MIPI_PADDING_DATA
	 *	  - [4] MIPI_PADDING_MANUAL
	 *	  - [3] MIPI_PADDING
	 *	  - [1:0] MIPI_VCI_OPTION
	 *
	 * Additionally, the following registers are mentioned but not
	 * documented.
	 *
	 * 0x3098 Mentioned in AND90140/D ("AR0830 Developer Guide") rev. 3 to
	 *	  enable VC. Programmed in DevWare .ini files, not mentioned in
	 *	  rev. 15 or in Register Reference.
	 * 0x3c74 Mentioned in AND90140/D ("AR0830 Developer Guide") rev. 15 to
	 *	  enable padding rows. Not programmed in DevWare .ini files, not
	 *	  mentioned in AND90140/D rev. 3 or in Register Reference.
	 *
	 * TODO: Check how to handle the frame length (CCS_R_FRAME_LENGTH_LINES).
	 * The value needs to be big enough to accommodate the two exposures or
	 * two gains. It seems to be extended automatically by the sensor.
	 */

	bool dual_vc = hdr_mode == AR0830_HDR_MODE_DOL_2VC;
	int ret = 0;
	u32 val;

	if (hdr_mode == AR0830_HDR_MODE_DISABLED) {
		cci_write(sensor->regmap, CCS_R_HDR_MODE, 0, &ret);
		cci_write(sensor->regmap, AR0830_READ_MODE, 0, &ret);

		return ret;
	}

#if 0
	/*
	 * The DevWare .ini file sets those registers. Some of them are probably
	 * not needed, as the analog gain exponential model registers are not
	 * documented as implemented.
	 */
	cci_write(sensor->regmap, CCS_R_ANALOG_LINEAR_GAIN_GLOBAL, 1 << 8, &ret);
	cci_write(sensor->regmap, CCS_R_ANALOG_EXPONENTIAL_GAIN_GLOBAL, 0, &ret);
	cci_write(sensor->regmap, CCS_R_SHORT_ANALOG_LINEAR_GAIN_GLOBAL, 1 << 8, &ret);
	cci_write(sensor->regmap, CCS_R_SHORT_ANALOG_EXPONENTIAL_GAIN_GLOBAL, 0, &ret);
	cci_write(sensor->regmap, CCS_R_DIGITAL_GAIN_GLOBAL, 1 << 8, &ret);
	cci_write(sensor->regmap, CCS_R_ANALOG_GAIN_CODE_GLOBAL, 0, &ret);
#endif

	/*
	 * Enable line-interleaved HDR with two exposures, using separate analog
	 * and digital gains and direct control over the short exposure.
	 */
	cci_write(sensor->regmap, CCS_R_HDR_MODE,
		  CCS_HDR_MODE_SEPARATE_DIGITAL_GAIN |
		  CCS_HDR_MODE_EXPOSURE_CTRL_DIRECT | CCS_HDR_MODE_TIMING_MODE |
		  CCS_HDR_MODE_SEPARATE_ANALOG_GAIN | CCS_HDR_MODE_ENABLED,
		  &ret);
	cci_write(sensor->regmap, AR0830_READ_MODE,
		  AR0830_READ_MODE_DELAY_T2_SHUTTER(3) |
		  AR0830_READ_MODE_TWO_EXPOSURE, &ret);

	/*
	 * Disable padding rows and configure VC usage, using VC1 to transmit
	 * the T2 lines. The purpose of the VCI_OPTIONS field is not fully
	 * understood.
	 */
	cci_write(sensor->regmap, AR0830_MIPI_EXTRA_CONFIG,
		  AR0830_MIPI_PADDING_DISABLE |
		  (dual_vc ? AR0830_MIPI_VCI_OPTION(2) : 0),
		  &ret);

	val = (dual_vc ? AR0830_MIPI_VCI_MODE : 0)
	    | AR0830_MIPI_DATA_TYPE_P9(MIPI_CSI2_DT_RAW10)
	    | AR0830_MIPI_VIRTUAL_CHANNEL_PRG(dual_vc ? AR0830_HDR_VC : 0)
	    | AR0830_MIPI_DATA_TYPE_JPEG8(MIPI_CSI2_DT_USER_DEFINED(0));
	cci_write(sensor->regmap, AR0830_MIPI_JPEG_PN9_DATA_TYPE, val, &ret);
	cci_write(sensor->regmap, CCI_REG16(0x3098),
		  dual_vc ? AR0830_HDR_VC : 0, &ret);

	/* TODO: Set according to format ? */
	cci_write(sensor->regmap, AR0830_MIPI_DATA_TYPE_INTERLEAVE,
		  AR0830_MIPI_DATA_TYPE_DUMMY(MIPI_CSI2_DT_NULL) |
		  AR0830_MIPI_DATA_TYPE_XMIT(MIPI_CSI2_DT_RAW10), &ret);

#if 0
	/*
	 * Set by the DevWare .ini file. Should be configured by userspace
	 * through HDR controls.
	 */
	cci_write(sensor->regmap, CCS_R_COARSE_INTEGRATION_TIME, 768, &ret);
	cci_write(sensor->regmap, CCS_R_DIRECT_SHORT_INTEGRATION_TIME, 100,
		  &ret);
	cci_write(sensor->regmap, CCS_R_EXPOSURE_RATIO, 10, &ret);
#endif

	return ret;
}

static int ar0830_start_streaming(struct ar0830 *sensor,
				  const struct v4l2_subdev_state *state)
{
	const struct v4l2_mbus_framefmt *format;
	const struct ar0830_format_info *info;
	const struct v4l2_rect *crop;
	const struct v4l2_rect *compose;
	u32 hdr_mode = ar0830_hdr_mode(sensor, state);
	unsigned int bin_x, bin_y;
	unsigned int i;
	u64 revision;
	int ret;

	format = v4l2_subdev_state_get_format(state, AR0830_PAD_SOURCE,
					      AR0830_STREAM_IMAGE);
	crop = v4l2_subdev_state_get_crop(state, AR0830_PAD_IMAGE);
	compose = v4l2_subdev_state_get_compose(state, AR0830_PAD_IMAGE);
	info = ar0830_format_info(sensor, format->code, true);

	/*
	 * The link frequency cannot change during streaming. Grab it first, so
	 * that it won't be set by the __v4l2_ctrl_handler_setup() call below.
	 */
	__v4l2_ctrl_grab(sensor->link_freq, true);

	/*
	 * Program the PLL, the MIPI timings, and load the recommended analog
	 * settings.
	 */
	ret = ar0830_configure_pll(sensor);
	if (ret)
		goto error;

	ret = ar0830_configure_mipi(sensor, info);
	if (ret)
		goto error;

	if (hdr_mode != AR0830_HDR_MODE_DISABLED)
		cci_multi_reg_write(sensor->regmap, ar0830_analog_setup_hdr,
				    ARRAY_SIZE(ar0830_analog_setup_hdr), &ret);
	else
		cci_multi_reg_write(sensor->regmap, ar0830_analog_setup,
				    ARRAY_SIZE(ar0830_analog_setup), &ret);

	cci_read(sensor->regmap, AR0830_REVISION_NUMBER, &revision, &ret);
	if (ret)
		goto error;

	/*
	 * On older revisions, OTPM isn't programmed with the latest recommended
	 * settings. Program them manually.
	 */
	if (revision != AR0830_REVISION_NUMBER_ES_MP_900MHZ) {
		const struct cci_reg_sequence *pdc_config;
		unsigned int count;

		cci_write(sensor->regmap, AR0830_PIX_DEF_CORR,
			  AR0830_PDC_1D_DDC_EN | AR0830_PDC_1D_NEW_FUSE_EN,
			  &ret);

		switch (sensor->model->cfa) {
		case AR0830_CFA_RGB:
			pdc_config = ar0830_pdc_config_rgb;
			count = ARRAY_SIZE(ar0830_pdc_config_rgb);
			break;
		case AR0830_CFA_MONO:
			pdc_config = ar0830_pdc_config_mono;
			count = ARRAY_SIZE(ar0830_pdc_config_mono);
			break;
		default:
			pdc_config = NULL;
			count = 0;
			break;
		}

		if (pdc_config)
			cci_multi_reg_write(sensor->regmap, pdc_config, count,
					    &ret);

		for (i = 0; i < ARRAY_SIZE(ar0830_sequencer_10bit_900mhz); ++i)
			cci_write(sensor->regmap,
				  AR0830_DYNAMIC_SEQUENCER_DATA + i * 2,
				  ar0830_sequencer_10bit_900mhz[i], &ret);
	}

	/* Enable OTPM. */
	cci_write(sensor->regmap, AR0830_OTPM_CTRL, AR0830_OTPM_CTRL_STANDBY_EN,
		  &ret);
	cci_write(sensor->regmap, AR0830_OTPM_REGULATOR_CTRL, 0, &ret);

	cci_multi_reg_write(sensor->regmap, ar0830_pixel_settings_fast,
			    ARRAY_SIZE(ar0830_pixel_settings_fast), &ret);

	/* Data format, crop rectangle, binning/skipping, output size. */
	/* FIXME: check calculations */
	cci_write(sensor->regmap, CCS_R_CSI_DATA_FORMAT,
		  AR0830_CSI_DATA_FORMAT_IN(info->bpp) |
		  AR0830_CSI_DATA_FORMAT_OUT(info->bpp), &ret);

	cci_write(sensor->regmap, CCS_R_X_ADDR_START, crop->left, &ret);
	cci_write(sensor->regmap, CCS_R_Y_ADDR_START, crop->top, &ret);
	cci_write(sensor->regmap, CCS_R_X_ADDR_END,
		  crop->left + crop->width - 1, &ret);
	cci_write(sensor->regmap, CCS_R_Y_ADDR_END,
		  crop->top + crop->height - 1, &ret);

	bin_x = crop->width / compose->width;
	bin_y = crop->height / compose->height;

	cci_write(sensor->regmap, CCS_R_X_EVEN_INC, 1, &ret);
	cci_write(sensor->regmap, CCS_R_X_ODD_INC, (bin_x << 1) - 1, &ret);
	cci_write(sensor->regmap, CCS_R_Y_EVEN_INC, 1, &ret);
	cci_write(sensor->regmap, CCS_R_Y_ODD_INC, (bin_y << 1) - 1, &ret);

	cci_write(sensor->regmap, CCS_R_BINNING_MODE, bin_x > 1 || bin_y > 1,
		  &ret);
	cci_write(sensor->regmap, CCS_R_BINNING_TYPE, (bin_x << 4) | bin_y,
		  &ret);

	cci_write(sensor->regmap, CCS_R_X_OUTPUT_SIZE, compose->width, &ret);
	cci_write(sensor->regmap, CCS_R_Y_OUTPUT_SIZE, compose->height, &ret);

	cci_write(sensor->regmap, AR0830_EMBEDDED_DATA_CTRL, 0, &ret);
	cci_write(sensor->regmap, CCI_REG16(0x3600), 0x94df, &ret);

	if (hdr_mode != AR0830_HDR_MODE_DISABLED)
		cci_multi_reg_write(sensor->regmap, ar0830_gain_table_hdr,
				    ARRAY_SIZE(ar0830_gain_table_hdr), &ret);
	else
		cci_multi_reg_write(sensor->regmap, ar0830_gain_table,
				    ARRAY_SIZE(ar0830_gain_table), &ret);

	/*
	 * Ensure the gain always gets updated on the next frame, independently
	 * of the integration time.
	 */
	cci_write(sensor->regmap, AR0830_ADDR_CTRL,
		  AR0830_GAIN_UPDATE_NEXT_FRAME, &ret);

	if (ret)
		goto error;

	ret = ar0830_set_hdr(sensor, hdr_mode);
	if (ret)
		goto error;

	ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);

	/*
	 * Update the sequencer timings in line-interleaved HDR with increased
	 * shutter period.
	 */
	if (hdr_mode != AR0830_HDR_MODE_DISABLED)
		cci_multi_reg_write(sensor->regmap, ar0830_sequencer_hdr,
				    ARRAY_SIZE(ar0830_sequencer_hdr), &ret);
	u64 val;
	cci_read(sensor->regmap, CCI_REG16(0x421a), &val, &ret);
	dev_dbg(sensor->dev, "Reg 0x421a %llx\n", val);
	cci_read(sensor->regmap, CCS_R_FRAME_FORMAT_DESCRIPTOR_4(1), &val, &ret);
	dev_dbg(sensor->dev, "Format 1 %llx\n", val);
	cci_read(sensor->regmap, CCS_R_FRAME_FORMAT_DESCRIPTOR_4(4), &val, &ret);
	dev_dbg(sensor->dev, "Format 4 %llx\n", val);

	cci_read(sensor->regmap, AR0830_FRAME_PREAMBLE, &val, &ret);
	dev_dbg(sensor->dev, "Frame preamble 0x%llx\n", val);
	cci_read(sensor->regmap, AR0830_LINE_PREAMBLE, &val, &ret);
	dev_dbg(sensor->dev, "Line preamble 0x%llx\n", val);
	cci_read(sensor->regmap, CCS_R_FRAME_COUNT, &val, &ret);
	dev_dbg(sensor->dev, "CCS_R_FRAME_COUNT %lld\n", val);


	/* We're all set, start streaming. */
	cci_write(sensor->regmap, CCS_R_MODE_SELECT, CCS_MODE_SELECT_STREAMING,
		  &ret);

	if (ret)
		goto error;

	return 0;

error:
	__v4l2_ctrl_grab(sensor->link_freq, false);
	return ret;
}

static int ar0830_stop_streaming(struct ar0830 *sensor)
{
	__v4l2_ctrl_grab(sensor->link_freq, false);

	return cci_write(sensor->regmap, CCS_R_MODE_SELECT,
			 CCS_MODE_SELECT_SOFTWARE_STANDBY, NULL);
}

/* -----------------------------------------------------------------------------
 * PLL
 */

static int ar0830_pll_calculate(struct ar0830 *sensor, struct ccs_pll *pll,
				unsigned int link_freq, unsigned int bpp)
{
	struct ccs_pll_limits limits = {
		.min_ext_clk_freq_hz = 6000000,
		.max_ext_clk_freq_hz = 48000000,

		.vt_fr = {
			.min_pre_pll_clk_div = 1,
			.max_pre_pll_clk_div = 63,
			.min_pll_ip_clk_freq_hz = 1000000,
			.max_pll_ip_clk_freq_hz = 48000000,
			.min_pll_multiplier = 4,
			.max_pll_multiplier = 255,
			.min_pll_op_clk_freq_hz = 384000000,
			.max_pll_op_clk_freq_hz = 900000000,
		},
		.op_fr = {
			.min_pre_pll_clk_div = 1,
			.max_pre_pll_clk_div = 63,
			.min_pll_ip_clk_freq_hz = 1000000,
			.max_pll_ip_clk_freq_hz = 48000000,
			.min_pll_multiplier = 4,
			.max_pll_multiplier = 255,
			.min_pll_op_clk_freq_hz = 384000000,
			.max_pll_op_clk_freq_hz = 1800000000,
		},
		.vt_bk = {
			.min_sys_clk_div = 1,
			.max_sys_clk_div = 30,
			.min_pix_clk_div = 4,
			.max_pix_clk_div = 12,
			.min_pix_clk_freq_hz = 64000000,
			.max_pix_clk_freq_hz = 150000000,
		},
		.op_bk = {
			.min_sys_clk_div = 1,
			.max_sys_clk_div = 30,
			.min_pix_clk_div = 4,
			.max_pix_clk_div = 12,
			.min_pix_clk_freq_hz = 0,
			.max_pix_clk_freq_hz = 150000000,
		},

		.min_line_length_pck_bin = 1200 + AR0830_MIN_HBLANK,	/* To be checked */
		.min_line_length_pck = 1200 + AR0830_MIN_HBLANK,
	};
	unsigned int num_lanes = sensor->bus_cfg.bus.mipi_csi2.num_data_lanes;
	int ret;

	/*
	 * There are no documented constraints on the sys clock frequency, for
	 * either branch. Recover them based on the PLL output clock frequency
	 * and sys_clk_div limits on one hand, and the pix clock frequency and
	 * the pix_clk_div limits on the other hand.
	 */
	limits.vt_bk.min_sys_clk_freq_hz =
		max(limits.vt_fr.min_pll_op_clk_freq_hz / limits.vt_bk.max_sys_clk_div,
		    limits.vt_bk.min_pix_clk_freq_hz * limits.vt_bk.min_pix_clk_div);
	limits.vt_bk.max_sys_clk_freq_hz =
		min(limits.vt_fr.max_pll_op_clk_freq_hz / limits.vt_bk.min_sys_clk_div,
		    limits.vt_bk.max_pix_clk_freq_hz * limits.vt_bk.max_pix_clk_div);

	limits.op_bk.min_sys_clk_freq_hz =
		max(limits.op_fr.min_pll_op_clk_freq_hz / limits.op_bk.max_sys_clk_div,
		    limits.op_bk.min_pix_clk_freq_hz * limits.op_bk.min_pix_clk_div);
	limits.op_bk.max_sys_clk_freq_hz =
		min(limits.op_fr.max_pll_op_clk_freq_hz / limits.op_bk.min_sys_clk_div,
		    limits.op_bk.max_pix_clk_freq_hz * limits.op_bk.max_pix_clk_div);

	memset(pll, 0, sizeof(*pll));

	pll->bus_type = CCS_PLL_BUS_TYPE_CSI2_DPHY;
	pll->op_lanes = num_lanes;
	pll->vt_lanes = 4;
	pll->csi2.lanes = num_lanes;
	/*
	 * As the sensor doesn't support FIFO derating, binning doesn't
	 * influence the PLL configuration. Hardcode the binning factors.
	 */
	pll->binning_horizontal = 1;
	pll->binning_vertical = 1;
	pll->scale_m = 1;
	pll->scale_n = 1;
	pll->bits_per_pixel = bpp;
	pll->flags = CCS_PLL_FLAG_LANE_SPEED_MODEL
		   | CCS_PLL_FLAG_EXT_IP_PLL_DIVIDER | CCS_PLL_FLAG_DUAL_PLL;
	pll->link_freq = link_freq;
	pll->ext_clk_freq_hz = clk_get_rate(sensor->clk);

	ret = ccs_pll_calculate(sensor->dev, &limits, pll);
	if (ret)
		return ret;

	dev_info(sensor->dev, "input clock: %u, %u lanes, %u bpp, link frequency: %u\n",
		 pll->ext_clk_freq_hz, num_lanes, bpp, pll->link_freq);

	dev_info(sensor->dev, "VT: %u / %u * %u / %u / %u = %u MPix/s (VCO %u MHz)\n",
		 pll->ext_clk_freq_hz,
		 pll->vt_fr.pre_pll_clk_div,
		 pll->vt_fr.pll_multiplier,
		 pll->vt_bk.sys_clk_div,
		 pll->vt_bk.pix_clk_div,
		 pll->ext_clk_freq_hz
		 / pll->vt_fr.pre_pll_clk_div
		 * pll->vt_fr.pll_multiplier
		 / pll->vt_bk.sys_clk_div
		 / pll->vt_bk.pix_clk_div / 1000000,
		 pll->ext_clk_freq_hz
		 / pll->vt_fr.pre_pll_clk_div
		 * pll->vt_fr.pll_multiplier / 1000000);

	dev_info(sensor->dev, "OP: %u / %u * %u / %u / %u = %u MPix/s (MIPI %u Mb/s)\n",
		 pll->ext_clk_freq_hz,
		 pll->op_fr.pre_pll_clk_div,
		 pll->op_fr.pll_multiplier,
		 pll->op_bk.sys_clk_div,
		 pll->op_bk.pix_clk_div,
		 pll->ext_clk_freq_hz
		 / pll->op_fr.pre_pll_clk_div
		 * pll->op_fr.pll_multiplier
		 / pll->op_bk.sys_clk_div
		 / pll->op_bk.pix_clk_div / 1000000,
		 pll->ext_clk_freq_hz
		 / pll->op_fr.pre_pll_clk_div
		 * pll->op_fr.pll_multiplier
		 / pll->op_bk.sys_clk_div / 1000000);

	return 0;
}

static int ar0830_pll_update(struct ar0830 *sensor,
			     const struct ar0830_format_info *info)
{
	u64 link_freq;
	int ret;

	link_freq = sensor->bus_cfg.link_frequencies[sensor->link_freq->val];
	ret = ar0830_pll_calculate(sensor, &sensor->pll, link_freq, info->bpp);
	if (ret) {
		dev_err(sensor->dev, "PLL calculations failed: %d\n", ret);
		return ret;
	}

	__v4l2_ctrl_s_ctrl_int64(sensor->pixel_rate,
				 sensor->pll.pixel_rate_pixel_array);

	return 0;
}

/* -----------------------------------------------------------------------------
 * V4L2 controls
 */

static const char * const ar0830_hdr_mode_menu[] = {
	"HDR DOL 1VC",
	"HDR DOL 2VC",
};

static const char * const ar0830_test_pattern_menu[] = {
	"Disabled",
	"Solid Colour",
	"100% Color Bars",
	"Fade to Grey Color Bars",
	"PN9",
	"100% Color Tile",
	"Walking 1",
};

static const u32 ar0830_test_pattern_values[] = {
	CCS_TEST_PATTERN_MODE_NONE,
	CCS_TEST_PATTERN_MODE_SOLID_COLOR,
	CCS_TEST_PATTERN_MODE_COLOR_BARS,
	CCS_TEST_PATTERN_MODE_FADE_TO_GREY,
	CCS_TEST_PATTERN_MODE_PN9,
	CCS_TEST_PATTERN_MODE_COLOR_TILE,
	CCS_TEST_PATTERN_MODE_NONE | AR0830_TEST_PATTERN_MODE_MARCHING_1S,
};

static const u32 ar0830_test_pattern_values_hdr[] = {
	CCS_TEST_PATTERN_MODE_NONE,
	CCS_TEST_PATTERN_MODE_SOLID_COLOR,
	CCS_TEST_PATTERN_MODE_COLOR_BARS,
	CCS_TEST_PATTERN_MODE_SOLID_COLOR << 4,
	CCS_TEST_PATTERN_MODE_COLOR_BARS << 4,
	CCS_TEST_PATTERN_MODE_SOLID_COLOR << 4 | CCS_TEST_PATTERN_MODE_SOLID_COLOR,
	CCS_TEST_PATTERN_MODE_COLOR_BARS << 4 | CCS_TEST_PATTERN_MODE_COLOR_BARS,
};

static void ar0830_update_link_freqs(struct ar0830 *sensor,
				     const struct ar0830_format_info *info)
{
	u64 valid_link_freqs;
	unsigned int index;
	unsigned int min;
	unsigned int max;

	index = info - ar0830_formats;
	valid_link_freqs = sensor->valid_link_freqs[index];

	min = __ffs(valid_link_freqs);
	max = __fls(valid_link_freqs);

	__v4l2_ctrl_modify_range(sensor->link_freq, min, max, ~valid_link_freqs,
				 min);
}

static int ar0830_update_exposure(struct ar0830 *sensor,
				  const struct v4l2_subdev_state *state,
				  const struct v4l2_rect *crop)
{
	unsigned int max;

	/*
	 * The coarse integration time is limited to FRAME_LENGTH_LINES.
	 * In dol 2 exposure mode, this limit applies to the sum of all
	 * exposures and must be checked in the control handler.
	 */
	max = crop->height + sensor->vblank->val - AR0830_FRAME_LENGTH_OVERHEAD;
	if (ar0830_hdr_mode(sensor, state) != AR0830_HDR_MODE_DISABLED)
		max += crop->height;

	/*
	 * Todo: __v4l2_ctrl_modify_range doesn't support array controls.
	 */
	sensor->exposure_multi->maximum = max;

	return __v4l2_ctrl_modify_range(sensor->exposure, 1, max, 1,
					clamp(AR0830_DEF_EXPOSURE, 1, max));
}

static void ar0830_update_blanking(struct ar0830 *sensor,
				   const struct v4l2_subdev_state *state)
{
	const struct v4l2_rect *crop;
	unsigned int min;
	unsigned int max;

	crop = v4l2_subdev_state_get_crop(state, AR0830_PAD_IMAGE);

	/*
	 * Horizontally, the line length (in pixel clocks), programmed in the
	 * LINE_LENGTH_PCK register, is equal to the sum of the crop width and
	 * the horizontal blanking. The sensor has an upper bounds for the
	 * LINE_LENGTH_PCK value, as well as a lower bound for the horizontal
	 * blanking.
	 */
	max = AR0830_MAX_LINE_LENGTH_PCK - crop->width;
	__v4l2_ctrl_modify_range(sensor->hblank, AR0830_DEF_HBLANK, max, 4,
				 AR0830_DEF_HBLANK);

	/*
	 * Vertically, the frame length (in lines), programmed in the
	 * FRAME_LENGTH_LINES register, is equal to the sum of the crop height
	 * and the vertical blanking. The sensor has an upper bounds for the
	 * FRAME_LENGTH_LINES value, as well as a lower bound for the vertical
	 * blanking.
         */
	max = AR0830_MAX_FRAME_LENGTH_LINES - crop->height;
	min = AR0830_MIN_VBLANK;
	if (ar0830_hdr_mode(sensor, state) != AR0830_HDR_MODE_DISABLED) {
		max -= crop->height;
		min *= 2;

		/*
		 * In dol mode there is an additional constraint:
		 * FLL >= (y_output_size*2) + CIT2 + 24 + DELAY_T2_SHUTTER
		 * effectively limiting integration time t2 directly by VBLANK.
		 * Until we have a good way to model that, set the min VBLANK,
		 * so that it includes ~70 lines for t2 which is close to the
		 * maximum the imx8mp stitcher can handle.
		 */
		if (min < 100)
			min = 100;
	}

	__v4l2_ctrl_modify_range(sensor->vblank, min, max, 1,
				 clamp(AR0830_DEF_VBLANK, min, max));

	ar0830_update_exposure(sensor, state, crop);
}

static int ar0830_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ar0830 *sensor = container_of(ctrl->handler, struct ar0830, ctrls);
	const struct v4l2_subdev_state *state;
	const struct v4l2_mbus_framefmt *format;
	const struct ar0830_format_info *info;
	const struct v4l2_rect *crop;
	int ret = 0;
	u32 hdr_mode;
	u32 val;

	/*
	 * Return immediately for controls that don't need to be applied to the
	 * device.
	 */
	if (ctrl->flags & (V4L2_CTRL_FLAG_READ_ONLY | V4L2_CTRL_FLAG_GRABBED))
		return 0;

	/*
	 * First process controls that update other parts of the device
	 * configuration.
	 */
	state = v4l2_subdev_get_locked_active_state(&sensor->sd);
	format = v4l2_subdev_state_get_format(state, AR0830_PAD_SOURCE,
					      AR0830_STREAM_IMAGE);
	info = ar0830_format_info(sensor, format->code, true);
	crop = v4l2_subdev_state_get_crop(state, AR0830_PAD_IMAGE);
	hdr_mode = ar0830_hdr_mode(sensor, state);

	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		ret = ar0830_update_exposure(sensor, state, crop);
		break;

	case V4L2_CID_LINK_FREQ:
		ret = ar0830_pll_update(sensor, info);
		break;
	}

	if (ret)
		return ret;

	/* Synchronize multi exposure controls */
	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
	case AR0830_CID_EXPOSURE_MULTI:
		if(sensor->exposure->is_new && !sensor->exposure_multi->is_new)
			sensor->exposure_multi->p_new.p_u32[0] = sensor->exposure->val;
		else
			sensor->exposure->val = sensor->exposure_multi->p_new.p_u32[0];
		break;
	}

	/*
	 * Apply controls to the hardware. If power is down, the controls will
	 * be applied when starting streaming.
	 */
	if (!pm_runtime_get_if_in_use(sensor->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
	case V4L2_CID_DIGITAL_GAIN:
		cci_write(sensor->regmap, AR0830_GAIN_CODE,
			  AR0830_GLOBAL_GAIN_CODE((sensor->again->val << 3) |
						  sensor->dgain->val)
			  | AR0830_SHORT_GLOBAL_GAIN_CODE((sensor->again->val << 3) |
						  sensor->dgain->val),
			  &ret);
		break;

	case V4L2_CID_EXPOSURE:
	case AR0830_CID_EXPOSURE_MULTI:
		/* The sum of exposures must not extend the maximum */
		if (hdr_mode != AR0830_HDR_MODE_DISABLED &&
		    sensor->exposure_multi->p_new.p_u32[0] +
		    sensor->exposure_multi->p_new.p_u32[1] >
		    sensor->exposure->maximum) {
		    ret = -ERANGE;
		    break;
		}

		cci_write(sensor->regmap, CCS_R_COARSE_INTEGRATION_TIME,
			  sensor->exposure_multi->p_new.p_u32[0], &ret);
		cci_write(sensor->regmap, CCS_R_DIRECT_SHORT_INTEGRATION_TIME,
			  sensor->exposure_multi->p_new.p_u32[1], &ret);
		break;

	case V4L2_CID_HBLANK:
		val = crop->width + ctrl->val;
		cci_write(sensor->regmap, CCS_R_LINE_LENGTH_PCK, val
			  , &ret);
		printk("LLP: %d\n",val);
		break;

	case V4L2_CID_VBLANK:
		val = crop->height + ctrl->val;
		if (hdr_mode != AR0830_HDR_MODE_DISABLED)
			val += crop->height;
		printk("FLL: %d\n",val);
		cci_write(sensor->regmap, CCS_R_FRAME_LENGTH_LINES,
			  val, &ret);
		break;

	case V4L2_CID_TEST_PATTERN:
		if (hdr_mode == AR0830_HDR_MODE_DISABLED)
			cci_write(sensor->regmap, CCS_R_TEST_PATTERN_MODE,
				ar0830_test_pattern_values[ctrl->val], &ret);
		else
			cci_write(sensor->regmap, CCS_R_TEST_PATTERN_MODE,
				ar0830_test_pattern_values_hdr[ctrl->val], &ret);
		break;

	case V4L2_CID_TEST_PATTERN_RED:
	case V4L2_CID_TEST_PATTERN_GREENR:
	case V4L2_CID_TEST_PATTERN_BLUE:
	case V4L2_CID_TEST_PATTERN_GREENB:
		cci_write(sensor->regmap, CCS_R_GROUPED_PARAMETER_HOLD,
			  1, &ret);

		cci_write(sensor->regmap, CCS_R_TEST_DATA_RED,
			  sensor->test_data[0]->val, &ret);
		cci_write(sensor->regmap, AR0830_TEST_DATA_RED_T2,
			  sensor->test_data[0]->val, &ret);
		cci_write(sensor->regmap, CCS_R_TEST_DATA_GREENR,
			  sensor->test_data[1]->val, &ret);
		cci_write(sensor->regmap, AR0830_TEST_DATA_GREENR_T2,
			  sensor->test_data[1]->val, &ret);
		cci_write(sensor->regmap, CCS_R_TEST_DATA_BLUE,
			  sensor->test_data[2]->val, &ret);
		cci_write(sensor->regmap, AR0830_TEST_DATA_BLUE_T2,
			  sensor->test_data[2]->val, &ret);
		cci_write(sensor->regmap, CCS_R_TEST_DATA_GREENB,
			  sensor->test_data[3]->val, &ret);
		cci_write(sensor->regmap, AR0830_TEST_DATA_GREENB_T2,
			  sensor->test_data[3]->val, &ret);

		cci_write(sensor->regmap, CCS_R_GROUPED_PARAMETER_HOLD,
			  0, &ret);
		break;

	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
	{
		u16 reg = 0;

		if (sensor->hflip->val)
			reg |= CCS_IMAGE_ORIENTATION_HORIZONTAL_MIRROR;
		if (sensor->vflip->val)
			reg |= CCS_IMAGE_ORIENTATION_VERTICAL_FLIP;

		cci_write(sensor->regmap, CCS_R_IMAGE_ORIENTATION, reg, &ret);
		break;
	}

	case V4L2_CID_LINK_FREQ:
	case V4L2_CID_HDR_SENSOR_MODE:
		break;

	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_mark_last_busy(sensor->dev);
	pm_runtime_put_autosuspend(sensor->dev);

	return ret;
}

static const struct v4l2_ctrl_ops ar0830_ctrl_ops = {
	.s_ctrl = ar0830_s_ctrl,
};

static int ar0830_init_ctrls(struct ar0830 *sensor)
{
	static const u32 test_pattern_ctrls[] = {
		V4L2_CID_TEST_PATTERN_RED,
		V4L2_CID_TEST_PATTERN_GREENR,
		V4L2_CID_TEST_PATTERN_BLUE,
		V4L2_CID_TEST_PATTERN_GREENB,
	};

	static const u32 defaults[AR0830_MAX_EXPOSURES] = { 26, 0 };

	static const struct v4l2_ctrl_config ar0830_ctrl_exposure_multi = {
		.ops = &ar0830_ctrl_ops,
		.id = AR0830_CID_EXPOSURE_MULTI,
		.name = "Exposure Multi",
		.type = V4L2_CTRL_TYPE_U32,
		.min = 1,
		.max = AR0830_MAX_FRAME_LENGTH_LINES - 1,
		.step = 1,
		.def = 26,
		.p_def.p_const = defaults,
		.dims = { AR0830_MAX_EXPOSURES },
	};

	struct v4l2_fwnode_device_properties props;
	unsigned int i;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret < 0)
		return ret;

	v4l2_ctrl_handler_init(&sensor->ctrls, 17);

	v4l2_ctrl_new_fwnode_properties(&sensor->ctrls, &ar0830_ctrl_ops,
					&props);

	/*
	 * Set the link frequency, pixel rate, horizontal blanking and vertical
	 * blanking and exposure to hardcoded values. They will be updated by
	 * ar0830_update_link_freqs(), ar0830_pll_update() and
	 * ar0830_update_blanking().
	 */
	sensor->pixel_rate =
		v4l2_ctrl_new_std(&sensor->ctrls, &ar0830_ctrl_ops,
				  V4L2_CID_PIXEL_RATE, 1, INT_MAX, 1, 1);
	sensor->link_freq =
		v4l2_ctrl_new_int_menu(&sensor->ctrls, &ar0830_ctrl_ops,
				       V4L2_CID_LINK_FREQ,
				       sensor->bus_cfg.nr_of_link_frequencies - 1, 0,
				       sensor->bus_cfg.link_frequencies);

	sensor->hblank = v4l2_ctrl_new_std(&sensor->ctrls, &ar0830_ctrl_ops,
					   V4L2_CID_HBLANK, AR0830_DEF_HBLANK,
					   AR0830_DEF_HBLANK, 1, AR0830_DEF_HBLANK);
	sensor->vblank = v4l2_ctrl_new_std(&sensor->ctrls, &ar0830_ctrl_ops,
					   V4L2_CID_VBLANK, AR0830_DEF_VBLANK,
					   AR0830_DEF_VBLANK, 1, AR0830_DEF_VBLANK);

	sensor->exposure = v4l2_ctrl_new_std(&sensor->ctrls, &ar0830_ctrl_ops,
					     V4L2_CID_EXPOSURE, 1,
					     AR0830_MAX_FRAME_LENGTH_LINES - 1,
					     1, AR0830_DEF_EXPOSURE);
	sensor->exposure_multi =
		v4l2_ctrl_new_custom(&sensor->ctrls,
				     &ar0830_ctrl_exposure_multi, NULL);

	/*
	 * The total gain is expressed in 0.375 dB increments and ranges from 0
	 * to 143. Analog gain has a 3 dB granularity, and the finer steps are
	 * covered by digital gain.
	 * The li-hdr gain table lists only 135 gain codes. Limit to that value
	 * as it is the smalles common denominator.
	 */
	sensor->again = v4l2_ctrl_new_std(&sensor->ctrls, &ar0830_ctrl_ops,
					  V4L2_CID_ANALOGUE_GAIN, 0, 135 / 8,
					  1, 0);
	sensor->dgain = v4l2_ctrl_new_std(&sensor->ctrls, &ar0830_ctrl_ops,
					  V4L2_CID_DIGITAL_GAIN, 0, 7, 1, 0);

	v4l2_ctrl_new_std_menu_items(&sensor->ctrls, &ar0830_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(ar0830_test_pattern_menu) - 1,
				     0, 0, ar0830_test_pattern_menu);

	for (i = 0; i < ARRAY_SIZE(test_pattern_ctrls); ++i)
		sensor->test_data[i] =
			v4l2_ctrl_new_std(&sensor->ctrls, &ar0830_ctrl_ops,
					  test_pattern_ctrls[i], 0, 1023, 1, 0);

	sensor->hflip = v4l2_ctrl_new_std(&sensor->ctrls, &ar0830_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	sensor->vflip = v4l2_ctrl_new_std(&sensor->ctrls, &ar0830_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);

	sensor->hdr_mode =
		v4l2_ctrl_new_std_menu_items(&sensor->ctrls, &ar0830_ctrl_ops,
					     V4L2_CID_HDR_SENSOR_MODE,
					     ARRAY_SIZE(ar0830_hdr_mode_menu) - 1,
					     0, 0, ar0830_hdr_mode_menu);

	if (sensor->ctrls.error) {
		ret = sensor->ctrls.error;
		v4l2_ctrl_handler_free(&sensor->ctrls);
		return ret;
	}

	v4l2_ctrl_cluster(4, sensor->test_data);
	v4l2_ctrl_cluster(2, &sensor->exposure);
	v4l2_ctrl_cluster(2, &sensor->again);
	v4l2_ctrl_cluster(2, &sensor->hflip);

	sensor->sd.ctrl_handler = &sensor->ctrls;

	return 0;
}

/* -----------------------------------------------------------------------------
 * V4L2 subdev operations
 */

static int ar0830_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct ar0830 *sensor = to_ar0830(sd);

	switch (code->pad) {
	case AR0830_PAD_IMAGE: {
		const struct ar0830_format_info *info;

		/* The internal image pad is hardwired to the native format. */
		if (code->index > 0)
			return -EINVAL;

		info = &ar0830_formats[0];
		code->code = info->mbus;
		return 0;
	}

	case AR0830_PAD_EDATA: {
		if (code->index > 0)
			return -EINVAL;

		code->code = MEDIA_BUS_FMT_CCS_EMBEDDED;
		return 0;
	}

	case AR0830_PAD_SOURCE:
	default:
		break;
	}

	/*
	 * On the source pad, the sensor supports multiple image raw formats
	 * with different bit depths. The HDR stream and the embedded data
	 * format bit depth follows the image stream.
	 */
	if (code->stream == AR0830_STREAM_IMAGE) {
		unsigned int index = 0;
		unsigned int i;

		for (i = 0; i < ARRAY_SIZE(ar0830_formats); ++i) {
			const struct ar0830_format_info *info = &ar0830_formats[i];

			if (!(sensor->valid_formats & BIT(i)))
				continue;

			if (code->index == index) {
				code->code = info->mbus;
				return 0;
			}

			index++;
		}

		return -EINVAL;
	} else {
		struct v4l2_mbus_framefmt *fmt;

		if (code->index > 0)
			return -EINVAL;

		fmt = v4l2_subdev_state_get_format(state, AR0830_PAD_SOURCE,
						   code->stream);
		code->code = fmt->code;
	}

	return 0;
}

static int ar0830_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct ar0830 *sensor = to_ar0830(sd);
	const struct ar0830_format_info *info;
	const struct v4l2_mbus_framefmt *fmt;

	if (fse->index > 0)
		return -EINVAL;

	fmt = v4l2_subdev_state_get_format(state, fse->pad, fse->stream);

	/*
	 * Verify the media bus code. On the source image stream multiple
	 * options are supported, while on all other streams the requested code
	 * must match the current format.
	 */
	if (fse->pad == AR0830_PAD_SOURCE &&
	    fse->stream == AR0830_STREAM_IMAGE) {
		info = ar0830_format_info(sensor, fse->code, false);
		if (!info)
			return -EINVAL;
	} else {
		if (fse->code != fmt->code)
			return -EINVAL;
	}

	fse->min_width = fmt->width;
	fse->max_width = fmt->width;
	fse->min_height = fmt->height;
	fse->max_height = fmt->height;

	return 0;
}

static int ar0830_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *format)
{
	struct ar0830 *sensor = to_ar0830(sd);
	const struct ar0830_format_info *info;
	struct v4l2_mbus_framefmt *fmt;

	if (v4l2_subdev_is_streaming(sd) &&
	    format->which == V4L2_SUBDEV_FORMAT_ACTIVE)
		return -EBUSY;

	/* The format can only be set for the image stream on the source pad. */
	if (format->pad != AR0830_PAD_SOURCE ||
	    format->stream != AR0830_STREAM_IMAGE)
		return v4l2_subdev_get_fmt(sd, state, format);

	/*
	 * Only the media bus code can be updated on the source pad, dimensions
	 * are set by the compose on the image pad rectangle.
	 */
	fmt = v4l2_subdev_state_get_format(state, AR0830_PAD_SOURCE,
					   AR0830_STREAM_IMAGE);
	info = ar0830_format_info(sensor, format->format.code, true);
	fmt->code = info->mbus;

	format->format = *fmt;

	/*
	 * Update the format on the source side of the HDR stream (if present)
	 * and embedded data stream.
	 */
	fmt = v4l2_subdev_state_get_format(state, AR0830_PAD_SOURCE,
					   AR0830_STREAM_HDR);
	if (fmt)
		fmt->code = info->mbus;

	fmt = v4l2_subdev_state_get_format(state, AR0830_PAD_SOURCE,
					   AR0830_STREAM_EDATA);
	fmt->code = info->edata;

	if (format->which != V4L2_SUBDEV_FORMAT_ACTIVE)
		return 0;

	ar0830_update_link_freqs(sensor, info);
	ar0830_pll_update(sensor, info);
	ar0830_update_blanking(sensor, state);

	return 0;
}

static int ar0830_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	/*
	 * The sensor doesn't support output crop, selection rectangles are
	 * supported on the internal image pad only.
	 */
	if (sel->pad != AR0830_PAD_IMAGE)
		return -EINVAL;

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r.left = (AR0830_PIXEL_ARRAY_ACTIVE_WIDTH -
			       AR0830_OUTPUT_DEF_WIDTH) / 2;
		sel->r.top = (AR0830_PIXEL_ARRAY_ACTIVE_HEIGHT -
			      AR0830_OUTPUT_DEF_HEIGHT) / 2;
		sel->r.width = AR0830_OUTPUT_DEF_WIDTH;
		sel->r.height = AR0830_OUTPUT_DEF_HEIGHT;
		break;

	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = AR0830_PIXEL_ARRAY_ACTIVE_WIDTH;
		sel->r.height = AR0830_PIXEL_ARRAY_ACTIVE_HEIGHT;
		break;

	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, AR0830_PAD_IMAGE);
		break;

	case V4L2_SEL_TGT_COMPOSE:
		sel->r = *v4l2_subdev_state_get_compose(state, AR0830_PAD_IMAGE);
		break;

	default:
		return -EINVAL;
	}

	return 0;
}

static int ar0830_set_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	struct ar0830 *sensor = to_ar0830(sd);
	struct v4l2_mbus_framefmt *fmt;
	struct v4l2_rect *compose;
	struct v4l2_rect *crop;
	unsigned int bin_x, bin_y;

	/*
	 * The sensor doesn't support output crop, selection rectangles are
	 * supported on the internal image pad only.
	 */
	if (sel->pad != AR0830_PAD_IMAGE)
		return -EINVAL;

	if (v4l2_subdev_is_streaming(sd) &&
	    sel->which == V4L2_SUBDEV_FORMAT_ACTIVE)
		return -EBUSY;

	crop = v4l2_subdev_state_get_crop(state, AR0830_PAD_IMAGE);
	compose = v4l2_subdev_state_get_compose(state, AR0830_PAD_IMAGE);

	/*
	 * Enforce the sensor constraints for cropping and subsampling:
	 *
	 * - X_ADDR_START must be a multiple of 4
	 * - Y_ADDR_START must be a multiple of 2
	 * - X_OUTPUT_SIZE must be a multiple of 4
	 * - Y_OUTPUT_SIZE must be a multiple of 2
	 *
	 * The start constraints are enforced on the crop rectangle left and top
	 * coordinates. The output size constraints apply after subsampling,
	 * which isn't known when setting the crop rectangle. Apply the least
	 * restrictive constraints (assuming no subsampling) on the crop
	 * rectangle size, and the exact constraints on the compose rectangle.
	 */
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		crop->left = min_t(unsigned int, ALIGN(sel->r.left, 4),
				   AR0830_PIXEL_ARRAY_ACTIVE_WIDTH -
				   AR0830_OUTPUT_MIN_WIDTH);
		crop->top = min_t(unsigned int, ALIGN(sel->r.top, 2),
				  AR0830_PIXEL_ARRAY_ACTIVE_HEIGHT -
				  AR0830_OUTPUT_MIN_HEIGHT);
		crop->width = clamp(ALIGN(sel->r.width, 4),
				    AR0830_OUTPUT_MIN_WIDTH,
				    AR0830_PIXEL_ARRAY_ACTIVE_WIDTH -
				    crop->left);
		crop->height = clamp(ALIGN(sel->r.height, 2),
				     AR0830_OUTPUT_MIN_HEIGHT,
				     AR0830_PIXEL_ARRAY_ACTIVE_HEIGHT -
				     crop->top);

		sel->r = *crop;

		compose->width = crop->width;
		compose->height = crop->height;

		if (sel->which == V4L2_SUBDEV_FORMAT_ACTIVE)
			ar0830_update_blanking(sensor, state);
		break;

	case V4L2_SEL_TGT_COMPOSE:
		/*
		 * The output size results from the binning/skipping applied to
		 * the crop rectangle. The x/y increments must be powers of 2.
		 * Clamp the width/height first, to avoid both divisions by 0
		 * and the undefined behaviour of roundup_pow_of_two(0).
		 */
		compose->width = clamp(sel->r.width, 1U, crop->width);
		compose->height = clamp(sel->r.height, 1U, crop->height);
		bin_x = clamp(roundup_pow_of_two(crop->width / compose->width),
			      1, 4);
		bin_y = clamp(roundup_pow_of_two(crop->height / compose->height),
			      1, 4);
		compose->width = ALIGN(crop->width / bin_x, 4);
		compose->height = ALIGN(crop->height / bin_y, 2);

		sel->r = *compose;
		break;

	default:
		return -EINVAL;
	}

	/* Propagate the compose rectangle to the output format. */
	fmt = v4l2_subdev_state_get_format(state, AR0830_PAD_SOURCE,
					   AR0830_STREAM_IMAGE);
	fmt->width = compose->width;
	fmt->height = compose->height;

	fmt = v4l2_subdev_state_get_format(state, AR0830_PAD_SOURCE,
					   AR0830_STREAM_HDR);
	if (fmt) {
		fmt->width = compose->width;
		fmt->height = compose->height;
	}

	/* Update the embedded data stream width. */
	fmt = v4l2_subdev_state_get_format(state, AR0830_PAD_EDATA);
	fmt->width = compose->width;

	fmt = v4l2_subdev_state_get_format(state, AR0830_PAD_SOURCE,
					   AR0830_STREAM_EDATA);
	fmt->width = compose->width;

	return 0;
}

static int ar0830_get_frame_desc(struct v4l2_subdev *sd, unsigned int pad,
				 struct v4l2_mbus_frame_desc *fd)
{
	struct ar0830 *sensor = to_ar0830(sd);
	struct v4l2_mbus_frame_desc_entry *entry = fd->entry;
	const struct ar0830_format_info *info;
	struct v4l2_subdev_state *state;
	u32 hdr_mode;
	u32 img_code;
	u32 ed_code;

	if (pad != AR0830_PAD_SOURCE)
		return -EINVAL;

	state = v4l2_subdev_lock_and_get_active_state(sd);

	img_code = v4l2_subdev_state_get_format(state, AR0830_PAD_SOURCE,
						AR0830_STREAM_IMAGE)->code;
	ed_code = v4l2_subdev_state_get_format(state, AR0830_PAD_SOURCE,
					       AR0830_STREAM_EDATA)->code;
	hdr_mode = ar0830_hdr_mode(sensor, state);

	v4l2_subdev_unlock_state(state);

	info = ar0830_format_info(sensor, img_code, true);

	fd->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;

	entry->pixelcode = img_code;
	entry->stream = AR0830_STREAM_IMAGE;
	entry->bus.csi2.vc = 0;
	entry->bus.csi2.dt = info->dt;
	entry++;

	if (hdr_mode != AR0830_HDR_MODE_DISABLED) {
		entry->pixelcode = img_code;
		entry->stream = AR0830_STREAM_HDR;
		entry->bus.csi2.vc = hdr_mode == AR0830_HDR_MODE_DOL_2VC
				   ? AR0830_HDR_VC : 0;
		entry->bus.csi2.dt = info->dt;
		entry++;
	}

	entry->pixelcode = ed_code;
	entry->stream = AR0830_STREAM_EDATA;
	entry->bus.csi2.vc = 0;
	entry->bus.csi2.dt = MIPI_CSI2_DT_EMBEDDED_8B;
	entry++;

	fd->num_entries = entry - fd->entry;

	/*
	 * TODO: Support embedded stats (2 lines at the bottom of the image,
	 * same DT as embedded data).
	 */
	return 0;
}

static int ar0830_get_mbus_config(struct v4l2_subdev *sd, unsigned int pad,
				  struct v4l2_mbus_config *cfg)
{
	struct ar0830 *sensor = to_ar0830(sd);

	cfg->type = sensor->bus_cfg.bus_type;
	cfg->link_freq = sensor->pll.link_freq;
	cfg->bus.mipi_csi2 = sensor->bus_cfg.bus.mipi_csi2;

	return 0;
}

static int __ar0830_set_routing(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_krouting *user_routing)
{
	struct v4l2_subdev_route routes[] = {
		{
			.sink_pad = AR0830_PAD_IMAGE,
			.sink_stream = 0,
			.source_pad = AR0830_PAD_SOURCE,
			.source_stream = AR0830_STREAM_IMAGE,
			.flags = V4L2_SUBDEV_ROUTE_FL_ACTIVE |
				 V4L2_SUBDEV_ROUTE_FL_IMMUTABLE,
		}, {
			.sink_pad = AR0830_PAD_IMAGE,
			.sink_stream = 1,
			.source_pad = AR0830_PAD_SOURCE,
			.source_stream = AR0830_STREAM_HDR,
			.flags = 0,
		}, {
			.sink_pad = AR0830_PAD_EDATA,
			.sink_stream = 0,
			.source_pad = AR0830_PAD_SOURCE,
			.source_stream = AR0830_STREAM_EDATA,
			.flags = V4L2_SUBDEV_ROUTE_FL_ACTIVE |
				 V4L2_SUBDEV_ROUTE_FL_IMMUTABLE,
		},
	};
	struct v4l2_subdev_krouting routing = {
		.len_routes = ARRAY_SIZE(routes),
		.num_routes = ARRAY_SIZE(routes),
		.routes = routes,
	};
	struct ar0830 *sensor = to_ar0830(sd);
	const struct ar0830_format_info *info;
	struct v4l2_subdev_route *route;
	struct v4l2_mbus_framefmt *hdr_fmt;
	struct v4l2_mbus_framefmt *fmt;
	struct v4l2_rect *crop;
	struct v4l2_rect *compose;
	int ret;

	/*
	 * The only configurable routing parameter is the ACTIVE flag of the HDR
	 * route.
	 */
	for_each_active_route(user_routing, route) {
		if (route->sink_pad == AR0830_PAD_IMAGE &&
		    route->sink_stream == 1) {
			routes[1].flags = V4L2_SUBDEV_ROUTE_FL_ACTIVE;
			break;
		}
	}

	ret = v4l2_subdev_set_routing(sd, state, &routing);
	if (ret)
		return ret;

	user_routing->num_routes = routing.num_routes;
	memcpy(user_routing->routes, routing.routes,
	       min(user_routing->len_routes, user_routing->num_routes) *
	       sizeof(*route));

	/* Image pad. */
	info = &ar0830_formats[0];

	fmt = v4l2_subdev_state_get_format(state, AR0830_PAD_IMAGE, 0);
	fmt->width = AR0830_PIXEL_ARRAY_ACTIVE_WIDTH;
	fmt->height = AR0830_PIXEL_ARRAY_ACTIVE_HEIGHT;
	fmt->code = info->mbus;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;

	hdr_fmt = v4l2_subdev_state_get_format(state, AR0830_PAD_IMAGE, 1);
	if (hdr_fmt)
		*hdr_fmt = *fmt;

	crop = v4l2_subdev_state_get_crop(state, AR0830_PAD_IMAGE);
	crop->left = (AR0830_PIXEL_ARRAY_ACTIVE_WIDTH -
		      AR0830_OUTPUT_DEF_WIDTH) / 2;
	crop->top = (AR0830_PIXEL_ARRAY_ACTIVE_HEIGHT -
		     AR0830_OUTPUT_DEF_HEIGHT) / 2;
	crop->width = AR0830_OUTPUT_DEF_WIDTH;
	crop->height = AR0830_OUTPUT_DEF_HEIGHT;

	compose = v4l2_subdev_state_get_compose(state, AR0830_PAD_IMAGE);
	compose->left = 0;
	compose->top = 0;
	compose->width = AR0830_OUTPUT_DEF_WIDTH;
	compose->height = AR0830_OUTPUT_DEF_HEIGHT;

	/* Embedded data pad. */
	fmt = v4l2_subdev_state_get_format(state, AR0830_PAD_EDATA);
	fmt->width = AR0830_OUTPUT_DEF_WIDTH;
	fmt->height = AR0830_EMBEDDED_DATA_HEIGHT;
	fmt->code = MEDIA_BUS_FMT_CCS_EMBEDDED;
	fmt->field = V4L2_FIELD_NONE;

	/* Source pad, image stream. */
	info = ar0830_format_info(sensor, 0, true);

	fmt = v4l2_subdev_state_get_format(state, AR0830_PAD_SOURCE,
					   AR0830_STREAM_IMAGE);
	fmt->width = AR0830_OUTPUT_DEF_WIDTH;
	fmt->height = AR0830_OUTPUT_DEF_HEIGHT;
	fmt->code = info->mbus;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;

	/* Source pad, HDR stream. */
	hdr_fmt = v4l2_subdev_state_get_format(state, AR0830_PAD_SOURCE,
					       AR0830_STREAM_HDR);
	if (hdr_fmt)
		*hdr_fmt = *fmt;

	/* Source pad, embedded data stream. */
	fmt = v4l2_subdev_state_get_format(state, AR0830_PAD_SOURCE,
					   AR0830_STREAM_EDATA);
	fmt->width = AR0830_OUTPUT_DEF_WIDTH;
	fmt->height = AR0830_EMBEDDED_DATA_HEIGHT;
	fmt->code = info->edata;
	fmt->field = V4L2_FIELD_NONE;

	return 0;
}

static int ar0830_set_routing(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state,
			      enum v4l2_subdev_format_whence which,
			      struct v4l2_subdev_krouting *routing)
{
	if (v4l2_subdev_is_streaming(sd) && which == V4L2_SUBDEV_FORMAT_ACTIVE)
		return -EBUSY;

	return __ar0830_set_routing(sd, state, routing);
}

static int ar0830_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	const u32 image_streams = BIT(AR0830_STREAM_IMAGE)
				| BIT(AR0830_STREAM_HDR);
	struct ar0830 *sensor = to_ar0830(sd);
	int ret;

	/*
	 * The image stream controls sensor streaming, as embedded data isn't
	 * controllable independently.
	 */
	if (!(streams_mask & image_streams) ||
	    sensor->enabled_streams & image_streams)
		goto done;

	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret < 0)
		return ret;

	ret = ar0830_start_streaming(sensor, state);
	if (ret) {
		dev_err(sensor->dev, "Failed to start streaming: %d\n",
			ret);
		pm_runtime_put_sync(sensor->dev);
		return ret;
	}

done:
	sensor->enabled_streams |= streams_mask;
	return 0;
}

static int ar0830_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	const u32 image_streams = BIT(AR0830_STREAM_IMAGE)
				| BIT(AR0830_STREAM_HDR);
	struct ar0830 *sensor = to_ar0830(sd);

	sensor->enabled_streams &= ~streams_mask;

	/*
	 * The image stream controls sensor streaming, as embedded data isn't
	 * controllable independently.
	 */
	if (!(streams_mask & image_streams) ||
	    sensor->enabled_streams & image_streams)
		return 0;

	ar0830_stop_streaming(sensor);
	pm_runtime_mark_last_busy(sensor->dev);
	pm_runtime_put_autosuspend(sensor->dev);

	return 0;
}

static int ar0830_entity_init_state(struct v4l2_subdev *sd,
		struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_krouting routing = {
		.len_routes = 0,
		.num_routes = 0,
		.routes = NULL,
	};

	return __ar0830_set_routing(sd, state, &routing);
}

static const struct v4l2_subdev_pad_ops ar0830_subdev_pad_ops = {
	.enum_mbus_code = ar0830_enum_mbus_code,
	.enum_frame_size = ar0830_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = ar0830_set_fmt,
	.get_selection = ar0830_get_selection,
	.set_selection = ar0830_set_selection,
	.get_frame_desc = ar0830_get_frame_desc,
	.get_mbus_config = ar0830_get_mbus_config,
	.set_routing = ar0830_set_routing,
	.enable_streams = ar0830_enable_streams,
	.disable_streams = ar0830_disable_streams,
};

static const struct v4l2_subdev_ops ar0830_subdev_ops = {
	.pad = &ar0830_subdev_pad_ops,
};

static const struct v4l2_subdev_internal_ops ar0830_subdev_internal_ops = {
	.init_state = ar0830_entity_init_state,
};

static const struct media_entity_operations ar0830_entity_ops = {
	.get_fwnode_pad = v4l2_subdev_get_fwnode_pad_1_to_1,
};

static int ar0830_init_subdev(struct ar0830 *sensor)
{
	struct i2c_client *client = to_i2c_client(sensor->dev);
	struct v4l2_subdev *sd = &sensor->sd;
	const struct v4l2_mbus_framefmt *format;
	const struct ar0830_format_info *info;
	struct v4l2_subdev_state *state;
	int ret;

	v4l2_i2c_subdev_init(sd, client, &ar0830_subdev_ops);

	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE |
		     V4L2_SUBDEV_FL_STREAMS;
	sd->internal_ops = &ar0830_subdev_internal_ops;
	sd->entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sd->entity.ops = &ar0830_entity_ops;

	sensor->pads[AR0830_PAD_SOURCE].flags = MEDIA_PAD_FL_SOURCE;
	sensor->pads[AR0830_PAD_IMAGE].flags = MEDIA_PAD_FL_SINK
					     | MEDIA_PAD_FL_INTERNAL;
	sensor->pads[AR0830_PAD_EDATA].flags = MEDIA_PAD_FL_SINK
					     | MEDIA_PAD_FL_INTERNAL;

	ret = media_entity_pads_init(&sd->entity, ARRAY_SIZE(sensor->pads),
				     sensor->pads);
	if (ret)
		return ret;

	ret = ar0830_init_ctrls(sensor);
	if (ret)
		goto err_entity;

	sensor->sd.state_lock = sensor->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sensor->sd);
	if (ret)
		goto err_ctrls;

	/*
	 * Update the link frequency, PLL configuration (including the pixel
	 * rate) and blanking controls.
	 */
	state = v4l2_subdev_lock_and_get_active_state(sd);
	format = v4l2_subdev_state_get_format(state, AR0830_PAD_SOURCE,
					      AR0830_STREAM_IMAGE);
	info = ar0830_format_info(sensor, format->code, true);

	ar0830_update_link_freqs(sensor, info);
	ar0830_pll_update(sensor, info);
	ar0830_update_blanking(sensor, state);

	v4l2_subdev_unlock_state(state);

	return 0;

err_ctrls:
	v4l2_ctrl_handler_free(&sensor->ctrls);
err_entity:
	media_entity_cleanup(&sd->entity);
	return ret;
}

static void ar0830_cleanup_subdev(struct ar0830 *sensor)
{
	v4l2_subdev_cleanup(&sensor->sd);
	v4l2_ctrl_handler_free(&sensor->ctrls);
	media_entity_cleanup(&sensor->sd.entity);
}

/* -----------------------------------------------------------------------------
 * Power management
 */

static void ar0830_power_off_regulators(struct ar0830 *sensor,
					unsigned int start)
{
	unsigned int i;

	/*
	 * The recommended power down sequence has a minimum 10ms delay between
	 * powering vdd and vddio.
	 */
	for (i = start; i > 0; --i) {
		const struct regulator_bulk_data *supply = &sensor->supplies[i-1];

		regulator_disable(supply->consumer);

		if (i == 2)
			fsleep(10000);
	}
}

static int ar0830_power_on(struct ar0830 *sensor)
{
	u64 reset_delay;
	unsigned int i;
	int ret;

	if (sensor->reset)
		gpiod_set_value_cansleep(sensor->reset, 1);

	/*
	 * The recommended power on sequence has a minimum 1ms delay between
	 * each power supply.
	 */
	for (i = 0; i < ARRAY_SIZE(sensor->supplies); ++i) {
		const struct regulator_bulk_data *supply = &sensor->supplies[i];

		if (i != 0)
			fsleep(1000);

		ret = regulator_enable(supply->consumer);
		if (ret) {
			dev_err(sensor->dev,
				"Failed to enable regulator %s: %d\n",
				supply->supply, ret);
			goto err_regulators;
		}
	}

	ret = clk_prepare_enable(sensor->clk);
	if (ret) {
		dev_err(sensor->dev, "Failed to enable clock\n");
		goto err_regulators;
	}

	fsleep(1000);

	/*
	 * The internal initialization time after hard reset is 38000 EXTCLK
	 * cycles, and 16240 EXTCLK after soft reset.
	 */
	if (sensor->reset) {
		gpiod_set_value_cansleep(sensor->reset, 0);
		reset_delay = 38000ULL;
	} else {
		cci_write(sensor->regmap, CCS_R_SOFTWARE_RESET,
			  CCS_SOFTWARE_RESET_ON, NULL);
		reset_delay = 16240ULL;
	}

	reset_delay = DIV_ROUND_UP_ULL(reset_delay * USEC_PER_SEC,
				       clk_get_rate(sensor->clk));
	fsleep(reset_delay);

	return 0;

err_regulators:
	ar0830_power_off_regulators(sensor, i);
	return ret;
}

static void ar0830_power_off(struct ar0830 *sensor)
{
	if (sensor->reset) {
		gpiod_set_value_cansleep(sensor->reset, 1);
		fsleep(10);
	}

	clk_disable_unprepare(sensor->clk);
	fsleep(10000);

	ar0830_power_off_regulators(sensor, ARRAY_SIZE(sensor->supplies));
}

static int ar0830_runtime_resume(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ar0830 *sensor = to_ar0830(sd);

	return ar0830_power_on(sensor);
}

static int ar0830_runtime_suspend(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ar0830 *sensor = to_ar0830(sd);

	ar0830_power_off(sensor);

	return 0;
}

static const struct dev_pm_ops ar0830_pm_ops = {
	RUNTIME_PM_OPS(ar0830_runtime_suspend, ar0830_runtime_resume, NULL)
};

/* -----------------------------------------------------------------------------
 * Probe & remove
 */

static int __maybe_unused ar0830_read_otpm(struct ar0830 *sensor,
					   unsigned int type, u8 *data,
					   unsigned int len)
{
	int ret = 0;
	u64 val;

	cci_write(sensor->regmap, AR0830_OTPM_RECORD,
		  AR0830_OTPM_RECORD_TYPE(type), &ret);
	cci_write(sensor->regmap, AR0830_OTPM_READ, 0x0400, &ret);
	cci_write(sensor->regmap, AR0830_OTPM_CTRL,
		  AR0830_OTPM_CTRL_STANDBY_EN |
		  AR0830_OTPM_CTRL_SINGLE_RECORD_ONLY |
		  AR0830_OTPM_CTRL_AUTO_RD_START, &ret);

	if (ret) {
		dev_err(sensor->dev, "Failed to initiate OTPM read: %d\n", ret);
		return ret;
	}

	ret = ar0830_read_poll_timeout(sensor, AR0830_OTPM_CTRL, val,
				       val & AR0830_OTPM_CTRL_AUTO_RD_END, 2000,
				       2000000);
	if (ret) {
		dev_err(sensor->dev, "%s while reading OTPM (%d)\n",
			ret == -ETIMEDOUT ? "timeout" : "error", ret);
		return ret;
	}

	if (!(val & AR0830_OTPM_CTRL_AUTO_RD_SUCCESS)) {
		dev_err(sensor->dev, "OTPM read failed\n");
		return -EIO;
	}

	len = min(len, AR0830_OTPM_DATA_LEN);
	ret = regmap_raw_read(sensor->regmap, AR0830_OTPM_DATA, data, len);
	if (ret) {
		dev_err(sensor->dev, "OTPM buffer read failed\n");
		return ret;
	}

	return 0;
}

static int ar0830_identify_device(struct ar0830 *sensor)
{
	const struct ar0830_model *model;
	u64 model_id;
	u64 customer_rev;
	int ret = 0;

	cci_read(sensor->regmap, CCS_R_SENSOR_MODEL_ID, &model_id, &ret);
	cci_read(sensor->regmap, AR0830_CUSTOMER_REV, &customer_rev, &ret);

	if (ret) {
		dev_err(sensor->dev, "Failed to read model: %d\n", ret);
		return ret;
	}

	if (model_id != AR0830_MODEL_ID) {
		dev_err(sensor->dev,
			"Wrong model ID 0x%04x (expected 0x%04x)\n",
			(u32)model_id, AR0830_MODEL_ID);
		return -ENODEV;
	}

	switch (AR0830_CUSTOMER_REV_CFA(customer_rev)) {
	default:
		dev_warn(sensor->dev,
			 "Unknown CFA %u, defaulting to color\n",
			 (u32)AR0830_CUSTOMER_REV_CFA(customer_rev));
		fallthrough;
	case AR0830_CUSTOMER_REV_CFA_RGB:
		model = &ar0830_model_rgb;
		break;
	case AR0830_CUSTOMER_REV_CFA_MONO:
		model = &ar0830_model_mono;
		break;
	case AR0830_CUSTOMER_REV_CFA_RGB_IR:
		model = &ar0830_model_rgb_ir;
		break;
	}

	if (sensor->model && sensor->model != model)
		dev_warn(sensor->dev,
			 "Customer rev CFA doesn't match compatible string\n");

	sensor->model = model;

	if (IS_ENABLED(CONFIG_DYNAMIC_DEBUG) || IS_ENABLED(DEBUG)) {
		u64 revision;

		cci_read(sensor->regmap, AR0830_REVISION_NUMBER, &revision, NULL);

		dev_dbg(sensor->dev,
			"Sensor detected: CREV r%u.%u, CFA %u, CRA %u, revision 0x%04x\n",
			(u32)AR0830_CUSTOMER_REV_CREV(customer_rev),
			(u32)AR0830_CUSTOMER_REV_MINOR_REV(customer_rev),
			(u32)AR0830_CUSTOMER_REV_CFA(customer_rev),
			(u32)AR0830_CUSTOMER_REV_CRA(customer_rev),
			(u32)revision);
	}

	return 0;
}

static int ar0830_parse_dt(struct ar0830 *sensor)
{
	struct v4l2_fwnode_endpoint *ep = &sensor->bus_cfg;
	struct fwnode_handle *endpoint;
	u64 valid_link_freqs = 0;
	unsigned int nlanes;
	unsigned int i, j;
	int ret;

	endpoint = fwnode_graph_get_next_endpoint(dev_fwnode(sensor->dev), NULL);
	if (!endpoint) {
		dev_err(sensor->dev, "Endpoint node not found\n");
		return -EINVAL;
	}

	ep->bus_type = V4L2_MBUS_CSI2_DPHY;
	ret = v4l2_fwnode_endpoint_alloc_parse(endpoint, ep);
	fwnode_handle_put(endpoint);
	if (ret) {
		dev_err(sensor->dev, "Parsing endpoint node failed\n");
		goto error;
	}

	/* Validate the number of data lanes. */
	nlanes = ep->bus.mipi_csi2.num_data_lanes;
	if (nlanes != 1 && nlanes != 2 && nlanes != 4) {
		dev_err(sensor->dev, "Invalid data lanes: %d\n", nlanes);
		ret = -EINVAL;
		goto error;
	}

	/* Get and validate the link frequencies. */
	if (!ep->nr_of_link_frequencies) {
		dev_err(sensor->dev, "link-frequency property not found in DT\n");
		ret = -EINVAL;
		goto error;
	}

	if (ep->nr_of_link_frequencies > 64) {
		dev_err(sensor->dev, "Too many link-frequency entries\n");
		ret = -EINVAL;
		goto error;
	}

	for (i = 0; i < ARRAY_SIZE(ar0830_formats); ++i) {
		const struct ar0830_format_info *info = &ar0830_formats[i];

		for (j = 0; j < ep->nr_of_link_frequencies; ++j) {
			u64 freq = ep->link_frequencies[j];
			struct ccs_pll pll;

			ret = ar0830_pll_calculate(sensor, &pll, freq,
						   info->bpp);
			if (ret) {
				dev_warn(sensor->dev,
					"pll calc failed %llu %u bpp\n",
					freq, info->bpp);
				continue;
			}

			sensor->valid_link_freqs[i] |= BIT(j);
			valid_link_freqs |= BIT(j);
		}

		if (!sensor->valid_link_freqs[i]) {
			dev_warn(sensor->dev,
				 "No valid link frequency for %u bpp\n",
				 info->bpp);
			continue;
		}

		sensor->valid_formats |= BIT(i);
	}

	if (!sensor->valid_formats) {
		dev_err(sensor->dev,
			"No valid link frequency found for any format\n");
		ret = -EINVAL;
		goto error;
	}

	for (i = 0; i < ep->nr_of_link_frequencies; ++i) {
		if (!(valid_link_freqs & BIT(i)))
			dev_warn(sensor->dev,
				 "Link frequency %llu not valid for any format\n",
				 ep->link_frequencies[i]);
	}

	dev_dbg(sensor->dev, "Using %u data lanes and %u link frequencies\n",
		nlanes, ep->nr_of_link_frequencies);

	return 0;

error:
	v4l2_fwnode_endpoint_free(&sensor->bus_cfg);
	return ret;
}

static int ar0830_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ar0830 *sensor;
	unsigned int i;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	sensor->dev = dev;
	sensor->model = device_get_match_data(sensor->dev);

	/* Acquire resources. */
	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap))
		return dev_err_probe(dev, PTR_ERR(sensor->regmap),
				     "Unable to initialize I2C\n");

	sensor->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(sensor->clk))
		return dev_err_probe(dev, PTR_ERR(sensor->clk),
				     "Cannot get clock\n");

	sensor->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(dev, PTR_ERR(sensor->reset),
				     "Cannot get reset gpio\n");

	for (i = 0; i < ARRAY_SIZE(sensor->supplies); i++)
		sensor->supplies[i].supply = ar0830_supply_name[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sensor->supplies),
				      sensor->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot get supplies\n");

	/* Parse the DT properties. */
	ret = ar0830_parse_dt(sensor);
	if (ret)
		return ret;

	/*
	 * Enable power management. The driver supports runtime PM, but needs to
	 * work when runtime PM is disabled in the kernel. To that end, power
	 * the sensor on manually here, identify it, and fully initialize it.
	 */
	ret = ar0830_power_on(sensor);
	if (ret < 0) {
		dev_err_probe(dev, ret, "Could not power on the device\n");
		goto err_dt;
	}

	ret = ar0830_identify_device(sensor);
	if (ret)
		goto err_power;

	/*
	 * Enable runtime PM with autosuspend. As the device has been powered
	 * manually, mark it as active, and increase the usage count without
	 * resuming the device.
	 */
	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	/* Initialize and register the subdev. */
	ret = ar0830_init_subdev(sensor);
	if (ret) {
		dev_err(dev, "Subdev initialization error %d\n", ret);
		goto err_pm;
	}

	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (ret) {
		dev_err(dev, "Could not register V4L2 subdevice\n");
		goto err_subdev;
	}

	/*
	 * Decrease the PM usage count. The device will get suspended after the
	 * autosuspend delay, turning the power off.
	 */
	pm_runtime_mark_last_busy(dev);
	pm_runtime_put_autosuspend(dev);

	return 0;

err_subdev:
	ar0830_cleanup_subdev(sensor);
err_pm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	ar0830_power_off(sensor);
err_dt:
	v4l2_fwnode_endpoint_free(&sensor->bus_cfg);
	return ret;
}

static void ar0830_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ar0830 *sensor = to_ar0830(sd);

	v4l2_async_unregister_subdev(&sensor->sd);
	ar0830_cleanup_subdev(sensor);
	v4l2_fwnode_endpoint_free(&sensor->bus_cfg);

	/*
	 * Disable runtime PM. In case runtime PM is disabled in the kernel,
	 * make sure to turn power off manually.
	 */
	pm_runtime_disable(sensor->dev);
	if (!pm_runtime_status_suspended(sensor->dev))
		ar0830_power_off(sensor);
	pm_runtime_set_suspended(sensor->dev);
}

static const struct of_device_id ar0830_of_match[] = {
	{ .compatible = "onnn,ar0830", NULL },
	{ .compatible = "onnn,ar0830c", &ar0830_model_rgb },
	{ .compatible = "onnn,ar0830m", &ar0830_model_mono },
	{ .compatible = "onnn,ar0830h", &ar0830_model_rgb_ir },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ar0830_of_match);

static struct i2c_driver ar0830_i2c_driver = {
	.driver = {
		.name = "ar0830",
		.of_match_table = ar0830_of_match,
		.pm = pm_ptr(&ar0830_pm_ops),
	},
	.probe = ar0830_probe,
	.remove = ar0830_remove,
};

module_i2c_driver(ar0830_i2c_driver);

MODULE_DESCRIPTION("onsemi AR0830 Camera Sensor Driver");
MODULE_LICENSE("GPL");
