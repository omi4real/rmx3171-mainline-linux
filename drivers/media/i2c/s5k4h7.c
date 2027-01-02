// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S5K4H7 8MP RAW10 MIPI CSI-2 image sensor driver
 *
 * Register tables and power-up sequence derived from the Realme MT6768
 * (oppo6769 / Pascal-I) GPL kernel imgsensor driver (pascali_hlt_front_s5k4h7).
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#define S5K4H7_MCLK_FREQ_24MHZ		(24 * HZ_PER_MHZ)
#define S5K4H7_LINK_FREQ_366MHZ		(366 * HZ_PER_MHZ)
#define S5K4H7_PIXEL_RATE		(272 * HZ_PER_MHZ)
#define S5K4H7_DATA_LANES		4

/* Chip ID and status registers */
#define S5K4H7_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5K4H7_CHIP_ID			0x487b
#define S5K4H7_REG_FRAME_CNT		CCI_REG8(0x0005)
#define S5K4H7_FRAME_CNT_STANDBY	0xff

/* Mode select */
#define S5K4H7_REG_MODE_SELECT		CCI_REG8(0x0100)
#define S5K4H7_MODE_STANDBY		0x00
#define S5K4H7_MODE_STREAMING		0x01

/* Exposure (integration time in lines) */
#define S5K4H7_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5K4H7_EXPOSURE_MIN		2
#define S5K4H7_EXPOSURE_STEP		1
#define S5K4H7_EXPOSURE_MARGIN		5
#define S5K4H7_EXPOSURE_DEFAULT		0x03d0

/* Analogue gain (SMIA linear: gain = reg / 32, 1x = 0x20 .. 16x = 0x200) */
#define S5K4H7_REG_AGAIN		CCI_REG16(0x0204)
#define S5K4H7_AGAIN_MIN		0x0020
#define S5K4H7_AGAIN_MAX		0x0200
#define S5K4H7_AGAIN_STEP		1
#define S5K4H7_AGAIN_DEFAULT		0x0020

/* Frame timing */
#define S5K4H7_REG_VTS			CCI_REG16(0x0340)
#define S5K4H7_VTS_MAX			0xffff
#define S5K4H7_HTS_DEFAULT		3580
#define S5K4H7_VTS_DEFAULT		2530

/* Native and active pixel array geometry (0x0344..0x034b) */
#define S5K4H7_NATIVE_WIDTH		3280U
#define S5K4H7_NATIVE_HEIGHT		2464U
#define S5K4H7_PIXEL_ARRAY_LEFT		8U
#define S5K4H7_PIXEL_ARRAY_TOP		8U
#define S5K4H7_PIXEL_ARRAY_WIDTH	3264U
#define S5K4H7_PIXEL_ARRAY_HEIGHT	2448U

/* Test pattern */
#define S5K4H7_REG_TEST_PATTERN		CCI_REG8(0x0601)

/* Bulk supply indices (order matches stock power-up sequence) */
enum {
	S5K4H7_SUPPLY_AVDD = 0,
	S5K4H7_SUPPLY_DVDD,
	S5K4H7_SUPPLY_DOVDD,
	S5K4H7_NUM_SUPPLIES,
};

static const char * const s5k4h7_supply_names[S5K4H7_NUM_SUPPLIES] = {
	[S5K4H7_SUPPLY_AVDD] = "avdd",
	[S5K4H7_SUPPLY_DVDD] = "dvdd",
	[S5K4H7_SUPPLY_DOVDD] = "dovdd",
};

static const s64 s5k4h7_link_freq_menu[] = {
	S5K4H7_LINK_FREQ_366MHZ,
};

static const char * const s5k4h7_test_pattern_menu[] = {
	"Disabled",
	"Solid Color",
	"Color Bar",
	"Fade to Grey Color Bar",
	"PN9",
};

struct s5k4h7_reg_list {
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct s5k4h7_mode {
	u32 width;
	u32 height;
	struct v4l2_rect crop;
	u32 hts;
	u32 vts;
	struct s5k4h7_reg_list reg_list;
};

struct s5k4h7 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *powerdown_gpio;
	struct regulator_bulk_data supplies[S5K4H7_NUM_SUPPLIES];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;

	const struct s5k4h7_mode *cur_mode;
};

static inline struct s5k4h7 *to_s5k4h7(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5k4h7, sd);
}

static const struct cci_reg_sequence s5k4h7_init_regs[] = {
	{ CCI_REG8(0x0100), 0x00 },
	{ CCI_REG8(0x0b05), 0x01 },
	{ CCI_REG8(0x3074), 0x06 },
	{ CCI_REG8(0x3075), 0x2f },
	{ CCI_REG8(0x308a), 0x20 },
	{ CCI_REG8(0x308b), 0x08 },
	{ CCI_REG8(0x308c), 0x0b },
	{ CCI_REG8(0x3081), 0x07 },
	{ CCI_REG8(0x307b), 0x85 },
	{ CCI_REG8(0x307a), 0x0a },
	{ CCI_REG8(0x3079), 0x0a },
	{ CCI_REG8(0x306e), 0x71 },
	{ CCI_REG8(0x306f), 0x28 },
	{ CCI_REG8(0x301f), 0x20 },
	{ CCI_REG8(0x306b), 0x9a },
	{ CCI_REG8(0x3091), 0x1f },
	{ CCI_REG8(0x30c4), 0x06 },
	{ CCI_REG8(0x3200), 0x09 },
	{ CCI_REG8(0x306a), 0x79 },
	{ CCI_REG8(0x30b0), 0xff },
	{ CCI_REG8(0x306d), 0x08 },
	{ CCI_REG8(0x3080), 0x00 },
	{ CCI_REG8(0x3929), 0x3f },
	{ CCI_REG8(0x3084), 0x16 },
	{ CCI_REG8(0x3070), 0x0f },
	{ CCI_REG8(0x3b45), 0x01 },
	{ CCI_REG8(0x30c2), 0x05 },
	{ CCI_REG8(0x3069), 0x87 },
	{ CCI_REG8(0x3924), 0x7f },
	{ CCI_REG8(0x3925), 0xfd },
	{ CCI_REG8(0x3c08), 0xff },
	{ CCI_REG8(0x3c09), 0xff },
	{ CCI_REG8(0x3c31), 0xff },
	{ CCI_REG8(0x3c32), 0xff },
	{ CCI_REG8(0x0a02), 0x14 },
	{ CCI_REG8(0x300a), 0x52 },
	{ CCI_REG8(0x3012), 0x52 },
	{ CCI_REG8(0x3013), 0x36 },
	{ CCI_REG8(0x3019), 0x5f },
	{ CCI_REG8(0x301a), 0x57 },
	{ CCI_REG8(0x3024), 0x10 },
	{ CCI_REG8(0x3025), 0x4e },
	{ CCI_REG8(0x3026), 0x9a },
	{ CCI_REG8(0x302d), 0x0b },
	{ CCI_REG8(0x302e), 0x09 },
	{ CCI_REG8(0x392f), 0x01 },
	{ CCI_REG8(0x3930), 0x80 },
};

static const struct cci_reg_sequence s5k4h7_mode_3264x2448_regs[] = {
	{ CCI_REG8(0x0136), 0x18 },
	{ CCI_REG8(0x0137), 0x00 },
	{ CCI_REG8(0x0305), 0x06 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x88 },
	{ CCI_REG8(0x030d), 0x06 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xb7 },
	{ CCI_REG8(0x3c1f), 0x00 },
	{ CCI_REG8(0x3c17), 0x00 },
	{ CCI_REG8(0x3c1c), 0x05 },
	{ CCI_REG8(0x3c1d), 0x15 },
	{ CCI_REG8(0x0301), 0x04 },
	{ CCI_REG8(0x0820), 0x02 },
	{ CCI_REG8(0x0821), 0xdc },
	{ CCI_REG8(0x0822), 0x00 },
	{ CCI_REG8(0x0823), 0x00 },
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x3906), 0x00 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x08 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x08 },
	{ CCI_REG8(0x0348), 0x0c },
	{ CCI_REG8(0x0349), 0xc7 },
	{ CCI_REG8(0x034a), 0x09 },
	{ CCI_REG8(0x034b), 0x97 },
	{ CCI_REG8(0x034c), 0x0c },
	{ CCI_REG8(0x034d), 0xc0 },
	{ CCI_REG8(0x034e), 0x09 },
	{ CCI_REG8(0x034f), 0x90 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x00 },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0101), 0x00 },
	{ CCI_REG8(0x0340), 0x09 },
	{ CCI_REG8(0x0341), 0xe2 },
	{ CCI_REG8(0x0342), 0x0d },
	{ CCI_REG8(0x0343), 0xfc },
	{ CCI_REG8(0x0200), 0x0d },
	{ CCI_REG8(0x0201), 0x6c },
	{ CCI_REG8(0x0202), 0x00 },
	{ CCI_REG8(0x0203), 0x02 },
	{ CCI_REG8(0x3400), 0x01 },
};

static const struct cci_reg_sequence s5k4h7_mode_1632x1224_regs[] = {
	{ CCI_REG8(0x0136), 0x18 },
	{ CCI_REG8(0x0137), 0x00 },
	{ CCI_REG8(0x0305), 0x06 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x88 },
	{ CCI_REG8(0x030d), 0x06 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xb7 },
	{ CCI_REG8(0x3c1f), 0x00 },
	{ CCI_REG8(0x3c17), 0x00 },
	{ CCI_REG8(0x3c1c), 0x05 },
	{ CCI_REG8(0x3c1d), 0x15 },
	{ CCI_REG8(0x0301), 0x04 },
	{ CCI_REG8(0x0820), 0x02 },
	{ CCI_REG8(0x0821), 0xdc },
	{ CCI_REG8(0x0822), 0x00 },
	{ CCI_REG8(0x0823), 0x00 },
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x3906), 0x00 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x08 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x08 },
	{ CCI_REG8(0x0348), 0x0c },
	{ CCI_REG8(0x0349), 0xc7 },
	{ CCI_REG8(0x034a), 0x09 },
	{ CCI_REG8(0x034b), 0x97 },
	{ CCI_REG8(0x034c), 0x06 },
	{ CCI_REG8(0x034d), 0x60 },
	{ CCI_REG8(0x034e), 0x04 },
	{ CCI_REG8(0x034f), 0xc8 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x03 },
	{ CCI_REG8(0x0101), 0x00 },
	{ CCI_REG8(0x0340), 0x09 },
	{ CCI_REG8(0x0341), 0xe2 },
	{ CCI_REG8(0x0342), 0x0d },
	{ CCI_REG8(0x0343), 0xfc },
	{ CCI_REG8(0x0200), 0x0d },
	{ CCI_REG8(0x0201), 0x6c },
	{ CCI_REG8(0x0202), 0x00 },
	{ CCI_REG8(0x0203), 0x02 },
	{ CCI_REG8(0x3400), 0x01 },
};

static const struct s5k4h7_mode s5k4h7_supported_modes[] = {
	{
		.width = 3264,
		.height = 2448,
		.crop = {
			.left = S5K4H7_PIXEL_ARRAY_LEFT,
			.top = S5K4H7_PIXEL_ARRAY_TOP,
			.width = S5K4H7_PIXEL_ARRAY_WIDTH,
			.height = S5K4H7_PIXEL_ARRAY_HEIGHT,
		},
		.hts = S5K4H7_HTS_DEFAULT,
		.vts = S5K4H7_VTS_DEFAULT,
		.reg_list = {
			.regs = s5k4h7_mode_3264x2448_regs,
			.num_regs = ARRAY_SIZE(s5k4h7_mode_3264x2448_regs),
		},
	},
	{
		.width = 1632,
		.height = 1224,
		.crop = {
			.left = S5K4H7_PIXEL_ARRAY_LEFT,
			.top = S5K4H7_PIXEL_ARRAY_TOP,
			.width = S5K4H7_PIXEL_ARRAY_WIDTH,
			.height = S5K4H7_PIXEL_ARRAY_HEIGHT,
		},
		.hts = S5K4H7_HTS_DEFAULT,
		.vts = S5K4H7_VTS_DEFAULT,
		.reg_list = {
			.regs = s5k4h7_mode_1632x1224_regs,
			.num_regs = ARRAY_SIZE(s5k4h7_mode_1632x1224_regs),
		},
	},
};

static int s5k4h7_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k4h7 *s5k4h7 = container_of(ctrl->handler, struct s5k4h7,
					     ctrl_handler);
	const struct s5k4h7_mode *mode = s5k4h7->cur_mode;
	s64 exposure_max;
	int ret;

	if (ctrl->id == V4L2_CID_VBLANK) {
		exposure_max = mode->height + ctrl->val - S5K4H7_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(s5k4h7->exposure,
					 s5k4h7->exposure->minimum,
					 exposure_max,
					 s5k4h7->exposure->step,
					 min_t(s64, s5k4h7->exposure->val,
					       exposure_max));
	}

	if (!pm_runtime_get_if_active(s5k4h7->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(s5k4h7->regmap, S5K4H7_REG_AGAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_EXPOSURE:
		ret = cci_write(s5k4h7->regmap, S5K4H7_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(s5k4h7->regmap, S5K4H7_REG_VTS,
				mode->height + ctrl->val, NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(s5k4h7->regmap, S5K4H7_REG_TEST_PATTERN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_HBLANK:
	case V4L2_CID_LINK_FREQ:
	case V4L2_CID_PIXEL_RATE:
		ret = 0;
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(s5k4h7->dev);

	return ret;
}

static const struct v4l2_ctrl_ops s5k4h7_ctrl_ops = {
	.s_ctrl = s5k4h7_set_ctrl,
};

static int s5k4h7_init_controls(struct s5k4h7 *s5k4h7)
{
	const struct s5k4h7_mode *mode = s5k4h7->cur_mode;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl_handler *hdlr = &s5k4h7->ctrl_handler;
	s64 hblank, vblank, exposure_max;
	int ret;

	ret = v4l2_ctrl_handler_init(hdlr, 9);
	if (ret)
		return ret;

	s5k4h7->link_freq = v4l2_ctrl_new_int_menu(hdlr, &s5k4h7_ctrl_ops,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(s5k4h7_link_freq_menu) - 1,
						   0, s5k4h7_link_freq_menu);
	if (s5k4h7->link_freq)
		s5k4h7->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	s5k4h7->pixel_rate = v4l2_ctrl_new_std(hdlr, &s5k4h7_ctrl_ops,
					       V4L2_CID_PIXEL_RATE,
					       S5K4H7_PIXEL_RATE,
					       S5K4H7_PIXEL_RATE, 1,
					       S5K4H7_PIXEL_RATE);
	if (s5k4h7->pixel_rate)
		s5k4h7->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	hblank = mode->hts - mode->width;
	s5k4h7->hblank = v4l2_ctrl_new_std(hdlr, &s5k4h7_ctrl_ops,
					   V4L2_CID_HBLANK, hblank, hblank, 1,
					   hblank);
	if (s5k4h7->hblank)
		s5k4h7->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	s5k4h7->vblank = v4l2_ctrl_new_std(hdlr, &s5k4h7_ctrl_ops,
					   V4L2_CID_VBLANK, vblank,
					   S5K4H7_VTS_MAX - mode->height, 1,
					   vblank);

	exposure_max = mode->vts - S5K4H7_EXPOSURE_MARGIN;
	s5k4h7->exposure = v4l2_ctrl_new_std(hdlr, &s5k4h7_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5K4H7_EXPOSURE_MIN, exposure_max,
					     S5K4H7_EXPOSURE_STEP,
					     S5K4H7_EXPOSURE_DEFAULT);

	v4l2_ctrl_new_std(hdlr, &s5k4h7_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  S5K4H7_AGAIN_MIN, S5K4H7_AGAIN_MAX,
			  S5K4H7_AGAIN_STEP, S5K4H7_AGAIN_DEFAULT);

	v4l2_ctrl_new_std_menu_items(hdlr, &s5k4h7_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5k4h7_test_pattern_menu) - 1,
				     0, 0, s5k4h7_test_pattern_menu);

	if (hdlr->error) {
		ret = hdlr->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(s5k4h7->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdlr, &s5k4h7_ctrl_ops, &props);
	if (ret)
		goto err_free;

	s5k4h7->sd.ctrl_handler = hdlr;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdlr);
	return ret;
}

static void s5k4h7_update_pad_format(const struct s5k4h7_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int s5k4h7_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	const struct s5k4h7_mode *mode = &s5k4h7_supported_modes[0];

	s5k4h7_update_pad_format(mode, v4l2_subdev_state_get_format(state, 0));
	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;

	return 0;
}

static int s5k4h7_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SGRBG10_1X10;

	return 0;
}

static int s5k4h7_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(s5k4h7_supported_modes))
		return -EINVAL;

	if (fse->code != MEDIA_BUS_FMT_SGRBG10_1X10)
		return -EINVAL;

	fse->min_width = s5k4h7_supported_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = s5k4h7_supported_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int s5k4h7_set_pad_format(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct s5k4h7 *s5k4h7 = to_s5k4h7(sd);
	const struct s5k4h7_mode *mode;
	s64 hblank, vblank, exposure_max;

	mode = v4l2_find_nearest_size(s5k4h7_supported_modes,
				      ARRAY_SIZE(s5k4h7_supported_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);

	s5k4h7_update_pad_format(mode, &fmt->format);

	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;
	*v4l2_subdev_state_get_crop(state, fmt->pad) = mode->crop;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || s5k4h7->cur_mode == mode)
		return 0;

	s5k4h7->cur_mode = mode;

	hblank = mode->hts - mode->width;
	__v4l2_ctrl_modify_range(s5k4h7->hblank, hblank, hblank, 1, hblank);

	vblank = mode->vts - mode->height;
	__v4l2_ctrl_modify_range(s5k4h7->vblank, vblank,
				 S5K4H7_VTS_MAX - mode->height, 1, vblank);
	__v4l2_ctrl_s_ctrl(s5k4h7->vblank, vblank);

	exposure_max = mode->vts - S5K4H7_EXPOSURE_MARGIN;
	__v4l2_ctrl_modify_range(s5k4h7->exposure, S5K4H7_EXPOSURE_MIN,
				 exposure_max, S5K4H7_EXPOSURE_STEP,
				 min_t(s64, S5K4H7_EXPOSURE_DEFAULT,
				       exposure_max));

	return s5k4h7->sd.ctrl_handler->error;
}

static int s5k4h7_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	struct s5k4h7 *s5k4h7 = to_s5k4h7(sd);

	switch (sel->target) {
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = S5K4H7_NATIVE_WIDTH;
		sel->r.height = S5K4H7_NATIVE_HEIGHT;
		return 0;
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r.left = S5K4H7_PIXEL_ARRAY_LEFT;
		sel->r.top = S5K4H7_PIXEL_ARRAY_TOP;
		sel->r.width = S5K4H7_PIXEL_ARRAY_WIDTH;
		sel->r.height = S5K4H7_PIXEL_ARRAY_HEIGHT;
		return 0;
	case V4L2_SEL_TGT_CROP:
		if (sel->which == V4L2_SUBDEV_FORMAT_TRY)
			sel->r = *v4l2_subdev_state_get_crop(state, sel->pad);
		else
			sel->r = s5k4h7->cur_mode->crop;
		return 0;
	default:
		return -EINVAL;
	}
}

static void s5k4h7_log_stream_state(struct s5k4h7 *s5k4h7)
{
	u64 mode = 0, cnt1 = 0, cnt2 = 0, lanes = 0;
	u64 r0305 = 0, r0306 = 0, r0307 = 0, r030b = 0;
	u64 r030d = 0, r030e = 0, r030f = 0;
	u64 r0820 = 0, r0821 = 0, r0822 = 0, r0823 = 0;

	msleep(20);
	cci_read(s5k4h7->regmap, S5K4H7_REG_MODE_SELECT, &mode, NULL);
	cci_read(s5k4h7->regmap, S5K4H7_REG_FRAME_CNT, &cnt1, NULL);
	cci_read(s5k4h7->regmap, CCI_REG8(0x0305), &r0305, NULL);
	cci_read(s5k4h7->regmap, CCI_REG8(0x0306), &r0306, NULL);
	cci_read(s5k4h7->regmap, CCI_REG8(0x0307), &r0307, NULL);
	cci_read(s5k4h7->regmap, CCI_REG8(0x030b), &r030b, NULL);
	cci_read(s5k4h7->regmap, CCI_REG8(0x030d), &r030d, NULL);
	cci_read(s5k4h7->regmap, CCI_REG8(0x030e), &r030e, NULL);
	cci_read(s5k4h7->regmap, CCI_REG8(0x030f), &r030f, NULL);
	cci_read(s5k4h7->regmap, CCI_REG8(0x0114), &lanes, NULL);
	cci_read(s5k4h7->regmap, CCI_REG8(0x0820), &r0820, NULL);
	cci_read(s5k4h7->regmap, CCI_REG8(0x0821), &r0821, NULL);
	cci_read(s5k4h7->regmap, CCI_REG8(0x0822), &r0822, NULL);
	cci_read(s5k4h7->regmap, CCI_REG8(0x0823), &r0823, NULL);
	msleep(50);
	cci_read(s5k4h7->regmap, S5K4H7_REG_FRAME_CNT, &cnt2, NULL);

	dev_info(s5k4h7->dev,
		 "stream on: mode=%02llx frame_cnt=%02llx->%02llx pll=%02llx/%02llx/%02llx/%02llx/%02llx/%02llx/%02llx lanes=%02llx mipi=%02llx%02llx%02llx%02llx\n",
		 mode, cnt1, cnt2, r0305, r0306, r0307, r030b,
		 r030d, r030e, r030f, lanes, r0820, r0821, r0822, r0823);
}

static int s5k4h7_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5k4h7 *s5k4h7 = to_s5k4h7(sd);
	int ret;

	ret = pm_runtime_resume_and_get(s5k4h7->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(s5k4h7->regmap, s5k4h7_init_regs,
				  ARRAY_SIZE(s5k4h7_init_regs), NULL);
	if (ret)
		goto err_pm_put;

	ret = cci_multi_reg_write(s5k4h7->regmap,
				  s5k4h7->cur_mode->reg_list.regs,
				  s5k4h7->cur_mode->reg_list.num_regs, NULL);
	if (ret)
		goto err_pm_put;

	ret = __v4l2_ctrl_handler_setup(s5k4h7->sd.ctrl_handler);
	if (ret)
		goto err_pm_put;

	ret = cci_write(s5k4h7->regmap, S5K4H7_REG_MODE_SELECT,
			S5K4H7_MODE_STREAMING, NULL);
	if (ret)
		goto err_pm_put;

	usleep_range(10000, 12000);
	s5k4h7_log_stream_state(s5k4h7);

	return 0;

err_pm_put:
	dev_err(s5k4h7->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_sync(s5k4h7->dev);
	return ret;
}

static int s5k4h7_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5k4h7 *s5k4h7 = to_s5k4h7(sd);
	u64 frame_cnt = 0;
	int ret;

	ret = cci_write(s5k4h7->regmap, S5K4H7_REG_MODE_SELECT,
			S5K4H7_MODE_STANDBY, NULL);
	if (ret) {
		dev_err(s5k4h7->dev, "failed to stop streaming: %d\n", ret);
		goto out_pm_put;
	}

	ret = read_poll_timeout(cci_read, ret,
				ret == 0 && frame_cnt == S5K4H7_FRAME_CNT_STANDBY,
				10000, 100000, false,
				s5k4h7->regmap, S5K4H7_REG_FRAME_CNT,
				&frame_cnt, NULL);
	if (ret)
		dev_warn(s5k4h7->dev, "stream-off timeout (frame_cnt=0x%llx)\n",
			 frame_cnt);

out_pm_put:
	pm_runtime_put_sync(s5k4h7->dev);
	return ret;
}

static const struct v4l2_subdev_pad_ops s5k4h7_pad_ops = {
	.enum_mbus_code = s5k4h7_enum_mbus_code,
	.enum_frame_size = s5k4h7_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5k4h7_set_pad_format,
	.get_selection = s5k4h7_get_selection,
	.enable_streams = s5k4h7_enable_streams,
	.disable_streams = s5k4h7_disable_streams,
};

static const struct v4l2_subdev_ops s5k4h7_subdev_ops = {
	.pad = &s5k4h7_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k4h7_internal_ops = {
	.init_state = s5k4h7_init_state,
};

static const struct media_entity_operations s5k4h7_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int s5k4h7_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k4h7 *s5k4h7 = to_s5k4h7(sd);
	int ret;

	/* Hold PDN and RST asserted while rails ramp */
	gpiod_set_value_cansleep(s5k4h7->powerdown_gpio, 1);
	gpiod_set_value_cansleep(s5k4h7->reset_gpio, 1);

	ret = regulator_enable(s5k4h7->supplies[S5K4H7_SUPPLY_AVDD].consumer);
	if (ret)
		return ret;

	ret = regulator_enable(s5k4h7->supplies[S5K4H7_SUPPLY_DVDD].consumer);
	if (ret)
		goto err_avdd;
	usleep_range(5000, 6000);

	ret = regulator_enable(s5k4h7->supplies[S5K4H7_SUPPLY_DOVDD].consumer);
	if (ret)
		goto err_dvdd;
	usleep_range(1000, 1500);

	gpiod_set_value_cansleep(s5k4h7->reset_gpio, 0);
	usleep_range(3000, 4000);

	gpiod_set_value_cansleep(s5k4h7->powerdown_gpio, 0);
	usleep_range(3000, 4000);

	ret = clk_prepare_enable(s5k4h7->xclk);
	if (ret)
		goto err_dovdd;
	usleep_range(3000, 4000);

	return 0;

err_dovdd:
	gpiod_set_value_cansleep(s5k4h7->powerdown_gpio, 1);
	gpiod_set_value_cansleep(s5k4h7->reset_gpio, 1);
	regulator_disable(s5k4h7->supplies[S5K4H7_SUPPLY_DOVDD].consumer);
err_dvdd:
	regulator_disable(s5k4h7->supplies[S5K4H7_SUPPLY_DVDD].consumer);
err_avdd:
	regulator_disable(s5k4h7->supplies[S5K4H7_SUPPLY_AVDD].consumer);
	return ret;
}

static int s5k4h7_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k4h7 *s5k4h7 = to_s5k4h7(sd);

	clk_disable_unprepare(s5k4h7->xclk);

	gpiod_set_value_cansleep(s5k4h7->powerdown_gpio, 1);
	gpiod_set_value_cansleep(s5k4h7->reset_gpio, 1);

	regulator_disable(s5k4h7->supplies[S5K4H7_SUPPLY_DOVDD].consumer);
	regulator_disable(s5k4h7->supplies[S5K4H7_SUPPLY_DVDD].consumer);
	regulator_disable(s5k4h7->supplies[S5K4H7_SUPPLY_AVDD].consumer);

	return 0;
}

static int s5k4h7_identify_module(struct s5k4h7 *s5k4h7)
{
	u64 chip_id = 0;
	int ret;

	ret = cci_read(s5k4h7->regmap, S5K4H7_REG_CHIP_ID, &chip_id, NULL);
	if (ret)
		return ret;

	if (chip_id != S5K4H7_CHIP_ID) {
		dev_err(s5k4h7->dev, "unexpected chip ID: 0x%04llx\n", chip_id);
		return -ENXIO;
	}

	dev_info(s5k4h7->dev, "detected Samsung S5K4H7 sensor (ID 0x%04llx)\n",
		 chip_id);

	return 0;
}

static int s5k4h7_check_hwcfg(struct s5k4h7 *s5k4h7)
{
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct fwnode_handle *ep;
	unsigned long freq_bitmap;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(s5k4h7->dev), NULL);
	if (!ep)
		return -EPROBE_DEFER;

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != S5K4H7_DATA_LANES) {
		dev_err(s5k4h7->dev, "unsupported number of data lanes: %u\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto out_free;
	}

	ret = v4l2_link_freq_to_bitmap(s5k4h7->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       s5k4h7_link_freq_menu,
				       ARRAY_SIZE(s5k4h7_link_freq_menu),
				       &freq_bitmap);

out_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int s5k4h7_probe(struct i2c_client *client)
{
	struct s5k4h7 *s5k4h7;
	unsigned long freq;
	unsigned int i;
	int ret;

	s5k4h7 = devm_kzalloc_obj(&client->dev, *s5k4h7);
	if (!s5k4h7)
		return -ENOMEM;

	s5k4h7->dev = &client->dev;
	v4l2_i2c_subdev_init(&s5k4h7->sd, client, &s5k4h7_subdev_ops);

	s5k4h7->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s5k4h7->regmap))
		return dev_err_probe(s5k4h7->dev, PTR_ERR(s5k4h7->regmap),
				     "failed to init CCI regmap\n");

	ret = s5k4h7_check_hwcfg(s5k4h7);
	if (ret)
		return dev_err_probe(s5k4h7->dev, ret,
				     "failed to check HW configuration\n");

	s5k4h7->xclk = devm_v4l2_sensor_clk_get(s5k4h7->dev, NULL);
	if (IS_ERR(s5k4h7->xclk))
		return dev_err_probe(s5k4h7->dev, PTR_ERR(s5k4h7->xclk),
				     "failed to get xclk\n");

	freq = clk_get_rate(s5k4h7->xclk);
	if (freq != S5K4H7_MCLK_FREQ_24MHZ)
		return dev_err_probe(s5k4h7->dev, -EINVAL,
				     "unsupported xclk rate: %lu\n", freq);

	s5k4h7->reset_gpio = devm_gpiod_get_optional(s5k4h7->dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(s5k4h7->reset_gpio))
		return dev_err_probe(s5k4h7->dev, PTR_ERR(s5k4h7->reset_gpio),
				     "failed to get reset GPIO\n");

	s5k4h7->powerdown_gpio = devm_gpiod_get_optional(s5k4h7->dev,
							 "powerdown",
							 GPIOD_OUT_HIGH);
	if (IS_ERR(s5k4h7->powerdown_gpio))
		return dev_err_probe(s5k4h7->dev,
				     PTR_ERR(s5k4h7->powerdown_gpio),
				     "failed to get powerdown GPIO\n");

	for (i = 0; i < S5K4H7_NUM_SUPPLIES; i++)
		s5k4h7->supplies[i].supply = s5k4h7_supply_names[i];

	ret = devm_regulator_bulk_get(s5k4h7->dev, S5K4H7_NUM_SUPPLIES,
				      s5k4h7->supplies);
	if (ret)
		return dev_err_probe(s5k4h7->dev, ret,
				     "failed to get supply regulators\n");

	ret = s5k4h7_power_on(s5k4h7->dev);
	if (ret)
		return ret;

	ret = s5k4h7_identify_module(s5k4h7);
	if (ret)
		goto err_power_off;

	s5k4h7->cur_mode = &s5k4h7_supported_modes[0];
	ret = s5k4h7_init_controls(s5k4h7);
	if (ret)
		goto err_power_off;

	s5k4h7->sd.state_lock = s5k4h7->ctrl_handler.lock;
	s5k4h7->sd.internal_ops = &s5k4h7_internal_ops;
	s5k4h7->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s5k4h7->sd.entity.ops = &s5k4h7_entity_ops;
	s5k4h7->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s5k4h7->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&s5k4h7->sd.entity, 1, &s5k4h7->pad);
	if (ret)
		goto err_ctrl_free;

	ret = v4l2_subdev_init_finalize(&s5k4h7->sd);
	if (ret)
		goto err_entity_cleanup;

	pm_runtime_set_active(s5k4h7->dev);
	pm_runtime_enable(s5k4h7->dev);

	ret = v4l2_async_register_subdev_sensor(&s5k4h7->sd);
	if (ret)
		goto err_subdev_cleanup;

	pm_runtime_idle(s5k4h7->dev);

	return 0;

err_subdev_cleanup:
	v4l2_subdev_cleanup(&s5k4h7->sd);
	pm_runtime_disable(s5k4h7->dev);
	pm_runtime_set_suspended(s5k4h7->dev);
err_entity_cleanup:
	media_entity_cleanup(&s5k4h7->sd.entity);
err_ctrl_free:
	v4l2_ctrl_handler_free(s5k4h7->sd.ctrl_handler);
err_power_off:
	s5k4h7_power_off(s5k4h7->dev);
	return ret;
}

static void s5k4h7_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k4h7 *s5k4h7 = to_s5k4h7(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);

	pm_runtime_disable(s5k4h7->dev);
	if (!pm_runtime_status_suspended(s5k4h7->dev)) {
		s5k4h7_power_off(s5k4h7->dev);
		pm_runtime_set_suspended(s5k4h7->dev);
	}
}

static DEFINE_RUNTIME_DEV_PM_OPS(s5k4h7_pm_ops, s5k4h7_power_off,
				 s5k4h7_power_on, NULL);

static const struct of_device_id s5k4h7_of_match[] = {
	{ .compatible = "samsung,s5k4h7" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s5k4h7_of_match);

static struct i2c_driver s5k4h7_i2c_driver = {
	.driver = {
		.name = "s5k4h7",
		.pm = pm_ptr(&s5k4h7_pm_ops),
		.of_match_table = s5k4h7_of_match,
	},
	.probe = s5k4h7_probe,
	.remove = s5k4h7_remove,
};
module_i2c_driver(s5k4h7_i2c_driver);

MODULE_DESCRIPTION("Samsung S5K4H7 8MP RAW10 image sensor driver");
MODULE_LICENSE("GPL");
