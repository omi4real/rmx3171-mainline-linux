// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022 MediaTek Inc.
 */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/debugfs.h>
#include <linux/seq_file.h>
#include <linux/property.h>
#include <linux/videodev2.h>
#include <media/media-device.h>
#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-mc.h>
#include <media/v4l2-subdev.h>

#include "mtk_seninf_reg.h"

#define SENINF_TIMESTAMP_STEP		0x67
#define SENINF_SETTLE_DELAY		0x15
#define SENINF_HS_TRAIL_PARAMETER	0x8

#define SENINF_MAX_NUM_INPUTS		4
#define SENINF_MAX_NUM_OUTPUTS		6
#define SENINF_MAX_NUM_MUXES		8
#define SENINF_MAX_NUM_PADS		(SENINF_MAX_NUM_INPUTS + \
					 SENINF_MAX_NUM_OUTPUTS)

#define SENINF_DEFAULT_BUS_FMT		MEDIA_BUS_FMT_SGRBG10_1X10
#define SENINF_DEFAULT_WIDTH		1920
#define SENINF_DEFAULT_HEIGHT		1080

#define SENINF_PAD_10BIT		0

#define SENINF_TEST_MODEL		0
#define SENINF_NORMAL_MODEL		1
#define SENINF_ALL_ERR_IRQ_EN		0x7f
#define SENINF_IRQ_CLR_SEL		0x80000000

#define SENINF_MIPI_SENSOR		0x8

#define MTK_CSI_MAX_LANES 4

/* Port number in the device tree. */
enum mtk_seninf_port {
	CSI_PORT_0 = 0,	/* 4D1C or 2D1C */
	CSI_PORT_1,	/* 4D1C */
	CSI_PORT_2,	/* 4D1C */
	CSI_PORT_0B,	/* 2D1C */
};

enum mtk_seninf_id {
	SENINF_1 = 0,
	SENINF_2 = 1,
	SENINF_3 = 2,
	SENINF_4 = 3,
	SENINF_5 = 4,
};

/* MT8183/MT8365: 5 inputs (SENINF1..5), CSI2 lands on SENINF5. */
static const u8 port_to_seninf_id_mt8183[] = {
	[CSI_PORT_0] = SENINF_1,
	[CSI_PORT_1] = SENINF_3,
	[CSI_PORT_2] = SENINF_5,
	[CSI_PORT_0B] = SENINF_2,
};

enum mtk_seninf_phy_mode {
	SENINF_PHY_MODE_NONE,
	SENINF_PHY_MODE_4D1C,
	SENINF_PHY_MODE_2D1C,
};

enum mtk_seninf_format_flag {
	MTK_SENINF_FORMAT_BAYER = BIT(0),
	MTK_SENINF_FORMAT_DPCM = BIT(1),
	MTK_SENINF_FORMAT_JPEG = BIT(2),
	MTK_SENINF_FORMAT_INPUT_ONLY = BIT(3),
};

/**
 * struct mtk_seninf_conf - Model-specific SENINF parameters
 * @model: Model description
 * @nb_inputs: Number of SENINF inputs
 * @nb_muxes: Number of SENINF MUX (FIFO) instances
 * @nb_outputs: Number of outputs (to CAM and CAMSV instances)
 * @two_pixel_mode: MUX PIX_SEL 2-pixel (MT8365/MT6768) vs 1-pixel mode
 * @set_ck_sel_2: Force PHY_SENINF_CTL_CSI0.CK_SEL_2 = 2
 * @cam_mux_8365: Hard-wire CAM2 <- mux0 and CAM3 <- mux1 (MT8365)
 * @init_top_ctrl: Initialize TOP_CTRL pixel clock enables
 * @csi2_spare0_hq: Write 0xfffffffe to SENINF_CSI2_SPARE0 instead of clearing bit 0
 * @hs_trail: Value for SENINF_CSI2_HS_TRAIL parameter
 * @port_to_seninf_id: Mapping table from DT port to SENINF input ID
 */
struct mtk_seninf_conf {
	const char *model;
	u8 nb_inputs;
	u8 nb_muxes;
	u8 nb_outputs;
	bool two_pixel_mode;	/* MUX PIX_SEL 2-pixel (MT8365/MT6768) vs 1-pixel */
	bool set_ck_sel_2;	/* force PHY_SENINF_CTL_CSI0.CK_SEL_2 = 2 */
	bool cam_mux_8365;	/* CAM2 <- mux0, CAM3 <- mux1 hard-wired */
	bool init_top_ctrl;	/* TOP_CTRL resets to MUX_LP_MODE, pixel clocks off */
	bool csi2_spare0_hq;	/* MT8365/MT8183 write 0xfffffffe to CSI2_SPARE0 */
	u8 hs_trail;		/* SENINF_CSI2_HS_TRAIL value */
	const u8 *port_to_seninf_id;	/* DT port -> SENINF input id */
};

/* MT8183 bring-up knobs */
static int lane_mux_override = -1;
module_param(lane_mux_override, int, 0644);
MODULE_PARM_DESC(lane_mux_override, "raw MIPI_RX_CON24 LN0..3 mux byte (bits 31:24), e.g. 0xc9 (-1 = from DT)");
static bool test_pattern;
module_param(test_pattern, bool, 0644);
MODULE_PARM_DESC(test_pattern, "feed the seninf test-pattern generator instead of the sensor (sensor still streams)");
static int test_model;
module_param(test_model, int, 0644);
MODULE_PARM_DESC(test_model, "route internal SENINF test-model color bars into active MUX instead of CSI-2 RX (0 = off, 1 = on)");
static int tm_src = -1;
module_param(tm_src, int, 0644);
MODULE_PARM_DESC(tm_src, "SENINF instance for internal test-model generator (-1 = mux's paired SENINF: 0 for MUX0/CAMSV0, 1 for MUX1/CAMSV1)");
static int lens_focus = -1;
module_param(lens_focus, int, 0644);
MODULE_PARM_DESC(lens_focus, "lens (VCM) position applied while streaming, returned to 0 afterwards (-1 = leave lens alone)");
static int settle_delay = -1;
module_param(settle_delay, int, 0644);
MODULE_PARM_DESC(settle_delay, "CSI2 DATA_SETTLE_PARAMETER override (-1 = auto from link_freq & top_mux clk)");
static int hs_trail_override = -1;
module_param(hs_trail_override, int, 0644);
MODULE_PARM_DESC(hs_trail_override, "CSI2 HS_TRAIL_PARAMETER override (-1 = SoC default)");
static int csi_clock_hs_opt;
module_param(csi_clock_hs_opt, int, 0644);
MODULE_PARM_DESC(csi_clock_hs_opt, "SENINF_CSI2_CTL.CLOCK_HS_OPTION (0 = default, 1 = enable)");
static int csi_ck_sel_2 = -1;
module_param(csi_ck_sel_2, int, 0644);
MODULE_PARM_DESC(csi_ck_sel_2, "TOP_PHY_SENINF_CTL_CSI*.CK_SEL_2 override (-1 = SoC default CSI0-only 2, 0..3 = force on active port)");
static bool post_rst;
module_param(post_rst, bool, 0644);
MODULE_PARM_DESC(post_rst, "pulse SENINF_CTRL_CSI2_SW_RST after sensor stream-on (default: false)");
static bool top_ctrl_lp_clr;
module_param(top_ctrl_lp_clr, bool, 0644);
MODULE_PARM_DESC(top_ctrl_lp_clr, "clear SENINF_TOP_CTRL BIT(31) on start (default: false)");
static int data_term;
module_param(data_term, int, 0644);
MODULE_PARM_DESC(data_term, "CSI2 DATA_TERM_PARAMETER in LNRD_TIMING[7:0] (default: 0)");
static int ch0_csi_port = -1;
module_param(ch0_csi_port, int, 0644);
MODULE_PARM_DESC(ch0_csi_port, "Override channel 0 CSI port (-1 = DT, 0 = CSI0/SENINF1, 1 = CSI1/SENINF3, 2 = CSI2/SENINF5, 3 = CSI2/SENINF4)");
static int ch1_csi_port = -1;
module_param(ch1_csi_port, int, 0644);
MODULE_PARM_DESC(ch1_csi_port, "Override channel 1 CSI port (-1 = DT, 0 = CSI0/SENINF1, 1 = CSI1/SENINF3, 2 = CSI2/SENINF5, 3 = CSI2/SENINF4)");
/* MT8183: CAM2 feeds CAMSV1 and CAM3 feeds CAMSV2 (same as MT8365, found on HW). */
static int cam_mux_out = 2;
module_param(cam_mux_out, int, 0644);
MODULE_PARM_DESC(cam_mux_out, "MT8183: CAMx output fed by output pad i is CAM(cam_mux_out + i) (default 2: CAM2->CAMSV1, CAM3->CAMSV2); -1 = route the mux to ALL 8 CAMx outputs (single camera only)");

/**
 * struct mtk_seninf_format_info - Information about media bus formats
 * @code: V4L2 media bus code
 * @uncompressed: Uncompressed media bus code for DPCM formats
 * @flags: Flags describing the format, as a combination of MTK_SENINF_FORMAT_*
 * @bpp: Bits per pixel
 */
struct mtk_seninf_format_info {
	u32 code;
	u32 uncompressed;
	u32 flags;
	u8 bpp;
};

/**
 * struct mtk_seninf_input - SENINF input block
 * @pad: DT port number
 * @seninf_id: SENINF hardware instance ID
 * @ch_idx: Bound output channel index (UINT_MAX if unassigned)
 * @base: Memory mapped I/O based address
 * @seninf: Back pointer to the mtk_seninf
 * @phy: PHY connected to the input
 * @phy_mode: PHY operation mode (NONE when the input is not connected)
 * @bus: CSI-2 bus configuration from DT
 * @source_sd: Source subdev connected to the input
 * @source_pad: Source pad connected to the input
 * @lens: Optional ancillary VCM lens subdev linked to the sensor
 * @lens_active: True while the lens subdev is powered on for streaming
 * @tm_clk_enabled: True while camtm_clk is held by test model on this input
 * @tm_seninf_id: SENINF instance running the internal test model
 * @csi2_override_active: True while ch0_csi_port == CSI_PORT_2 override is active
 * @orig_seninf_id: Saved SENINF ID while ch0_csi_port override is active
 * @orig_base: Saved MMIO base while ch0_csi_port override is active
 * @orig_phy: Saved PHY pointer while ch0_csi_port override is active
 */
struct mtk_seninf_input {
	enum mtk_seninf_port pad;
	enum mtk_seninf_id seninf_id;
	unsigned int ch_idx;
	void __iomem *base;
	struct mtk_seninf *seninf;

	struct phy *phy;
	enum mtk_seninf_phy_mode phy_mode;

	struct v4l2_mbus_config_mipi_csi2 bus;

	struct v4l2_subdev *source_sd;
	struct media_pad *source_pad;

	struct v4l2_subdev *lens;
	bool lens_active;
	bool tm_clk_enabled;
	enum mtk_seninf_id tm_seninf_id;
	bool csi2_override_active;
	enum mtk_seninf_id orig_seninf_id;
	void __iomem *orig_base;
	struct phy *orig_phy;
};

/**
 * struct mtk_seninf_mux - SENINF MUX channel
 * @pad: DT port number
 * @mux_id: MUX hardware instance ID
 * @base: Memory mapped I/O based address
 * @seninf: Back pointer to the mtk_seninf
 */
struct mtk_seninf_mux {
	unsigned int pad;
	unsigned int mux_id;
	void __iomem *base;
	struct mtk_seninf *seninf;
};

#define SENINF_CH_PAD_SINK	0
#define SENINF_CH_PAD_SOURCE	1
#define SENINF_CH_NUM_PADS	2

/**
 * struct mtk_seninf_channel - Per-channel 2-pad V4L2 subdevice
 * @id: Channel index (maps 1:1 to output mux id)
 * @seninf: Back pointer to top-level mtk_seninf
 * @input: Assigned SENINF input routed to this channel
 * @subdev: 2-pad V4L2 subdevice (pad 0 sink, pad 1 source)
 * @pads: Media pads for this channel
 * @used: True if DT has an endpoint on this channel
 * @registered: True if subdev has been registered with v4l2_dev
 */
struct mtk_seninf_channel {
	unsigned int id;
	struct mtk_seninf *seninf;
	struct mtk_seninf_input *input;
	struct v4l2_subdev subdev;
	struct media_pad pads[SENINF_CH_NUM_PADS];
	bool used;
	bool registered;
};

/**
 * struct mtk_seninf - Top-level SENINF device
 * @dev: The (platform) device
 * @lock: Serializes shared TOP_CTRL / TOP_MUX_CTRL register updates
 * @phy: PHYs at the SENINF inputs
 * @num_clks: Number of clocks in the clks array
 * @clks: Clocks
 * @camtm_clk: Optional CLK_TOP_CAMTM_SEL test-model pixel clock
 * @base: Memory mapped I/O base address
 * @media_dev: Media controller device
 * @v4l2_dev: V4L2 device
 * @notifier: V4L2 async notifier for source subdevs
 * @channels: Per-channel 2-pad subdevs for unambiguous routing
 * @inputs: Array of SENINF inputs
 * @muxes: Array of MUXes
 * @conf: Model-specific SENINF parameters
 * @dbg: Debugfs directory for register inspection
 */
struct mtk_seninf {
	struct device *dev;
	struct mutex lock;
	struct phy *phy[5];
	unsigned int num_clks;
	struct clk_bulk_data *clks;
	struct clk *camtm_clk;
	void __iomem *base;

	struct media_device media_dev;
	struct v4l2_device v4l2_dev;
	struct v4l2_async_notifier notifier;

	struct mtk_seninf_channel channels[SENINF_MAX_NUM_OUTPUTS];
	struct mtk_seninf_input inputs[SENINF_MAX_NUM_INPUTS];
	struct mtk_seninf_mux muxes[SENINF_MAX_NUM_MUXES];

	const struct mtk_seninf_conf *conf;
	struct dentry *dbg;
};

static inline struct mtk_seninf_channel *
sd_to_mtk_seninf_ch(struct v4l2_subdev *sd)
{
	return container_of(sd, struct mtk_seninf_channel, subdev);
}

static inline bool mtk_seninf_pad_is_sink(struct mtk_seninf *priv,
					  unsigned int pad)
{
	return pad < priv->conf->nb_inputs;
}

static inline bool mtk_seninf_pad_is_source(struct mtk_seninf *priv,
					    unsigned int pad)
{
	return !mtk_seninf_pad_is_sink(priv, pad);
}

/* -----------------------------------------------------------------------------
 * Formats
 */

static const struct mtk_seninf_format_info mtk_seninf_formats[] = {
	{
		.code = MEDIA_BUS_FMT_SBGGR8_1X8,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 8,
	}, {
		.code = MEDIA_BUS_FMT_SGBRG8_1X8,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 8,
	}, {
		.code = MEDIA_BUS_FMT_SGRBG8_1X8,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 8,
	}, {
		.code = MEDIA_BUS_FMT_SRGGB8_1X8,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 8,
	}, {
		.code = MEDIA_BUS_FMT_SGRBG10_1X10,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 10,
	}, {
		.code = MEDIA_BUS_FMT_SRGGB10_1X10,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 10,
	}, {
		.code = MEDIA_BUS_FMT_SBGGR10_1X10,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 10,
	}, {
		.code = MEDIA_BUS_FMT_SGBRG10_1X10,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 10,
	}, {
		.code = MEDIA_BUS_FMT_SBGGR12_1X12,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 12,
	}, {
		.code = MEDIA_BUS_FMT_SGBRG12_1X12,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 12,
	}, {
		.code = MEDIA_BUS_FMT_SGRBG12_1X12,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 12,
	}, {
		.code = MEDIA_BUS_FMT_SRGGB12_1X12,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 12,
	}, {
		.code = MEDIA_BUS_FMT_SBGGR14_1X14,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 14,
	}, {
		.code = MEDIA_BUS_FMT_SGBRG14_1X14,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 14,
	}, {
		.code = MEDIA_BUS_FMT_SGRBG14_1X14,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 14,
	}, {
		.code = MEDIA_BUS_FMT_SRGGB14_1X14,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 14,
	}, {
		.code = MEDIA_BUS_FMT_SBGGR16_1X16,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 16,
	}, {
		.code = MEDIA_BUS_FMT_SGBRG16_1X16,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 16,
	}, {
		.code = MEDIA_BUS_FMT_SGRBG16_1X16,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 16,
	}, {
		.code = MEDIA_BUS_FMT_SRGGB16_1X16,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 16,
	}, {
		.code = MEDIA_BUS_FMT_UYVY8_1X16,
		.bpp = 16,
	}, {
		.code = MEDIA_BUS_FMT_VYUY8_1X16,
		.bpp = 16,
	}, {
		.code = MEDIA_BUS_FMT_YUYV8_1X16,
		.bpp = 16,
	}, {
		.code = MEDIA_BUS_FMT_YVYU8_1X16,
		.bpp = 16,
	}, {
		.code = MEDIA_BUS_FMT_JPEG_1X8,
		.flags = MTK_SENINF_FORMAT_JPEG,
		.bpp = 8,
	}, {
		.code = MEDIA_BUS_FMT_S5C_UYVY_JPEG_1X8,
		.flags = MTK_SENINF_FORMAT_JPEG,
		.bpp = 8,
	},
	/* Keep the input-only formats last. */
	{
		.code = MEDIA_BUS_FMT_SGRBG10_DPCM8_1X8,
		.uncompressed = MEDIA_BUS_FMT_SGRBG10_1X10,
		.flags = MTK_SENINF_FORMAT_DPCM | MTK_SENINF_FORMAT_INPUT_ONLY,
		.bpp = 8,
	}, {
		.code = MEDIA_BUS_FMT_SRGGB10_DPCM8_1X8,
		.uncompressed = MEDIA_BUS_FMT_SRGGB10_1X10,
		.flags = MTK_SENINF_FORMAT_DPCM | MTK_SENINF_FORMAT_INPUT_ONLY,
		.bpp = 8,
	}, {
		.code = MEDIA_BUS_FMT_SBGGR10_DPCM8_1X8,
		.uncompressed = MEDIA_BUS_FMT_SBGGR10_1X10,
		.flags = MTK_SENINF_FORMAT_DPCM | MTK_SENINF_FORMAT_INPUT_ONLY,
		.bpp = 8,
	}, {
		.code = MEDIA_BUS_FMT_SGBRG10_DPCM8_1X8,
		.uncompressed = MEDIA_BUS_FMT_SGBRG10_1X10,
		.flags = MTK_SENINF_FORMAT_DPCM | MTK_SENINF_FORMAT_INPUT_ONLY,
		.bpp = 8,
	}
};

static const struct mtk_seninf_format_info *mtk_seninf_format_info(u32 code)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mtk_seninf_formats); ++i) {
		if (mtk_seninf_formats[i].code == code)
			return &mtk_seninf_formats[i];
	}

	return NULL;
}

static u32 mtk_seninf_read(struct mtk_seninf *priv, u32 reg)
{
	return readl(priv->base + reg);
}

static void mtk_seninf_write(struct mtk_seninf *priv, u32 reg, u32 value)
{
	writel(value, priv->base + reg);
}

static void __mtk_seninf_update(struct mtk_seninf *priv, u32 reg,
				u32 mask, u32 value)
{
	u32 val = mtk_seninf_read(priv, reg);

	writel((val & ~mask) | (value & mask), priv->base + reg);
}

#define mtk_seninf_update(priv, reg, field, val)		\
	__mtk_seninf_update(priv, reg, reg##_##field,		\
			    FIELD_PREP(reg##_##field, val))

static u32 mtk_seninf_input_read(struct mtk_seninf_input *input, u32 reg)
{
	return readl(input->base + reg);
}

static void mtk_seninf_input_write(struct mtk_seninf_input *input, u32 reg,
				   u32 value)
{
	writel(value, input->base + reg);
}

static void __mtk_seninf_input_update(struct mtk_seninf_input *input, u32 reg,
				      u32 mask, u32 value)
{
	u32 val = mtk_seninf_input_read(input, reg);

	mtk_seninf_input_write(input, reg, (val & ~mask) | (value & mask));
}

#define mtk_seninf_input_update(input, reg, field, val)		\
	__mtk_seninf_input_update(input, reg, reg##_##field,	\
				  FIELD_PREP(reg##_##field, val))

static u32 mtk_seninf_mux_read(struct mtk_seninf_mux *mux, u32 reg)
{
	return readl(mux->base + reg);
}

static void mtk_seninf_mux_write(struct mtk_seninf_mux *mux, u32 reg,
				 u32 value)
{
	writel(value, mux->base + reg);
}

static void __mtk_seninf_mux_update(struct mtk_seninf_mux *mux, u32 reg,
				    u32 mask, u32 value)
{
	u32 val = mtk_seninf_mux_read(mux, reg);

	mtk_seninf_mux_write(mux, reg, (val & ~mask) | (value & mask));
}

#define mtk_seninf_mux_update(mux, reg, field, val)		\
	__mtk_seninf_mux_update(mux, reg, reg##_##field,	\
				FIELD_PREP(reg##_##field, val))

/* -----------------------------------------------------------------------------
 * Hardware Configuration
 *
 * The SENINF is the camera sensor interface. On the input side it contains
 * input channels (also named SENINF), each made of a CSI-2 receiver, an
 * interface for parallel sensors, and a test pattern generator. The inputs are
 * routed through a N:M crossbar switch (TOP MUX) to VC/DT filters with a FIFO
 * (MUX). The MUX are routed to another N:M crossbar switch (CAM MUX), whose
 * output is then connected to other IP cores.
 *
 *            +-------------------------------------------------------+
 *            | SENINF                                                |
 *            |                                                       |
 * +-------+  |   +----------+    TOP MUX                             |
 * |       |  |   |  SENINF  |      |\                        CAM MUX |
 * | D-PHY | ---> | CSI-2 RX | ---> | |      +------------+      |\   |
 * |       |  |   |   TPG    |   -> | | ---> | MUX (FIFO) | ---> | | ---> CAMSV
 * +-------+  |   +----------+   -> | |      +------------+   -> | |  |
 *            |                     |/                        -> | |  |
 *            |                                                  |/   |
 *            |                                                       |
 *    ...     |       ...                         ...                --->
 *            |                                                       |
 *            |                                                       |
 *            +-------------------------------------------------------+
 *
 * The number of PHYs, SENINF and MUX differ between SoCs. MT8167 has a single
 * MUX and thus no output CAM MUX crossbar switch.
 */

static void mtk_seninf_setup_top_phy_port(struct mtk_seninf *priv,
					  enum mtk_seninf_port csi_port,
					  u32 clock_lane)
{
	switch (csi_port) {
	case CSI_PORT_0:
		mtk_seninf_update(priv, SENINF_TOP_PHY_SENINF_CTL_CSI0,
				  DPHY_MODE, 0 /* 4D1C */);
		mtk_seninf_update(priv, SENINF_TOP_PHY_SENINF_CTL_CSI0,
				  CK_SEL_1, clock_lane);
		if (csi_ck_sel_2 >= 0)
			mtk_seninf_update(priv, SENINF_TOP_PHY_SENINF_CTL_CSI0,
					  CK_SEL_2, csi_ck_sel_2 & 0x3);
		else if (priv->conf->set_ck_sel_2)
			mtk_seninf_update(priv, SENINF_TOP_PHY_SENINF_CTL_CSI0,
					  CK_SEL_2, 2);
		mtk_seninf_update(priv, SENINF_TOP_PHY_SENINF_CTL_CSI0,
				  PHY_SENINF_LANE_MUX_CSI0_EN, 1);
		break;
	case CSI_PORT_1:
		mtk_seninf_update(priv, SENINF_TOP_PHY_SENINF_CTL_CSI1,
				  DPHY_MODE, 0 /* 4D1C */);
		mtk_seninf_update(priv, SENINF_TOP_PHY_SENINF_CTL_CSI1,
				  CK_SEL_1, clock_lane);
		if (csi_ck_sel_2 >= 0)
			mtk_seninf_update(priv, SENINF_TOP_PHY_SENINF_CTL_CSI1,
					  CK_SEL_2, csi_ck_sel_2 & 0x3);
		mtk_seninf_update(priv, SENINF_TOP_PHY_SENINF_CTL_CSI1,
				  PHY_SENINF_LANE_MUX_CSI1_EN, 1);
		break;
	case CSI_PORT_2:
		mtk_seninf_update(priv, SENINF_TOP_PHY_SENINF_CTL_CSI2,
				  DPHY_MODE, 0 /* 4D1C */);
		mtk_seninf_update(priv, SENINF_TOP_PHY_SENINF_CTL_CSI2,
				  CK_SEL_1, clock_lane);
		if (csi_ck_sel_2 >= 0)
			mtk_seninf_update(priv, SENINF_TOP_PHY_SENINF_CTL_CSI2,
					  CK_SEL_2, csi_ck_sel_2 & 0x3);
		mtk_seninf_update(priv, SENINF_TOP_PHY_SENINF_CTL_CSI2,
				  PHY_SENINF_LANE_MUX_CSI2_EN, 1);
		break;
	default:
		break;
	}
}

static void mtk_seninf_csi2_setup_phy(struct mtk_seninf *priv)
{
	/* CSI0 */
	if (priv->inputs[CSI_PORT_0].phy)
		mtk_seninf_setup_top_phy_port(priv, CSI_PORT_0,
					      priv->inputs[CSI_PORT_0].bus.clock_lane);

	/* CSI1 */
	if (priv->inputs[CSI_PORT_1].phy)
		mtk_seninf_setup_top_phy_port(priv, CSI_PORT_1,
					      priv->inputs[CSI_PORT_1].bus.clock_lane);

	/* CSI2 */
	if (priv->inputs[CSI_PORT_2].phy)
		mtk_seninf_setup_top_phy_port(priv, CSI_PORT_2,
					      priv->inputs[CSI_PORT_2].bus.clock_lane);
}

static void mtk_seninf_input_setup_csi2_rx(struct mtk_seninf_input *input)
{
	unsigned int lanes[MTK_CSI_MAX_LANES] = { };
	unsigned int i;

	/*
	 * Configure data lane muxing. In 2D1C mode, lanes 0 to 2 correspond to
	 * CSIx[AB]_L{0,1,2}, and in 4D1C lanes 0 to 5 correspond to
	 * CSIxA_L{0,1,2}, CSIxB_L{0,1,2}.
	 *
	 * The clock lane must be skipped when calculating the index of the
	 * physical data lane. For instance, in 4D1C mode, the sensor clock
	 * lane is typically connected to lane 2 (CSIxA_L2), and the sensor
	 * data lanes 0-3 to lanes 1 (CSIxA_L1), 3 (CSIxB_L0), 0 (CSIxA_L0) and
	 * 4 (CSIxB_L1). The when skipping the clock lane, the data lane
	 * indices become 1, 2, 0 and 3.
	 */
	for (i = 0; i < input->bus.num_data_lanes; ++i) {
		lanes[i] = input->bus.data_lanes[i];
		if (lanes[i] > input->bus.clock_lane)
			lanes[i]--;
	}

	if (lane_mux_override >= 0)
		for (i = 0; i < MTK_CSI_MAX_LANES; ++i)
			lanes[i] = (lane_mux_override >> (2 * i)) & 0x3;

	dev_dbg(input->seninf->dev,
		 "input %u: %u data lanes, clock lane %u, lane mux %u %u %u %u\n",
		 input->pad, input->bus.num_data_lanes, input->bus.clock_lane,
		 lanes[0], lanes[1], lanes[2], lanes[3]);

	mtk_seninf_input_update(input, MIPI_RX_CON24_CSI0,
				CSI0_BIST_LN0_MUX, lanes[0]);
	mtk_seninf_input_update(input, MIPI_RX_CON24_CSI0,
				CSI0_BIST_LN1_MUX, lanes[1]);
	mtk_seninf_input_update(input, MIPI_RX_CON24_CSI0,
				CSI0_BIST_LN2_MUX, lanes[2]);
	mtk_seninf_input_update(input, MIPI_RX_CON24_CSI0,
				CSI0_BIST_LN3_MUX, lanes[3]);
}

static s64 mtk_seninf_get_clk_divider(struct mtk_seninf_input *input,
				      u8 bpp, unsigned int num_data_lanes)
{
	s64 link_frequency;
	u64 pixel_clock, rate, div;

	if (!input->source_pad)
		return 0;

	link_frequency = v4l2_get_link_freq(input->source_pad, bpp,
					    num_data_lanes * 2);
	if (link_frequency <= 0)
		return 0;

	pixel_clock = div_u64((u64)link_frequency * 2 * num_data_lanes, bpp);
	if (!pixel_clock)
		return 0;

	/*
	 * According to datasheet: Sensor master clock = ISP_clock/(CLKCNT +1)
	 * we also have the following constraint:
	 * pixel_clock >= Sensor master clock
	 */
	rate = clk_get_rate(input->seninf->clks[0].clk);
	div = div_u64(rate, pixel_clock);
	return div > 0 ? min_t(u64, div - 1, 0x3f) : 0;
}

static u32 mtk_seninf_get_settle_delay(void)
{
	if (settle_delay >= 0)
		return clamp_t(u32, settle_delay, 0, 0xff);

	return SENINF_SETTLE_DELAY;
}

static void mtk_seninf_input_setup_csi2(struct mtk_seninf_input *input,
				       struct v4l2_subdev_state *state)
{
	const struct mtk_seninf_conf *conf = input->seninf->conf;
	const struct mtk_seninf_format_info *fmtinfo;
	const struct v4l2_mbus_framefmt *format;
	unsigned int num_data_lanes = input->bus.num_data_lanes;
	unsigned int val = 0;
	s64 clock_count;

	format = v4l2_subdev_state_get_format(state, SENINF_CH_PAD_SINK);
	fmtinfo = mtk_seninf_format_info(format->code);

	/* Configure timestamp */
	mtk_seninf_input_write(input, SENINF_TG1_TM_STP, SENINF_TIMESTAMP_STEP);

	/* HQ */
	/*
	 * Configure phase counter. Zero means:
	 * - Sensor master clock: ISP_CLK
	 * - Sensor clock polarity: Rising edge
	 * - Sensor reset deasserted
	 * - Sensor powered up
	 * - Pixel clock inversion disabled
	 * - Sensor master clock polarity disabled
	 * - Phase counter disabled
	 */
	mtk_seninf_input_write(input, SENINF_TG1_PH_CNT, 0x0);

	clock_count = mtk_seninf_get_clk_divider(input, fmtinfo->bpp,
						 num_data_lanes);

	clock_count = FIELD_PREP(SENINF_TG1_SEN_CK_CLKCNT, clock_count) | 0x1;
	mtk_seninf_input_write(input, SENINF_TG1_SEN_CK, clock_count);

	/* First Enable Sensor interface and select pad (0x1a04_0200) */
	mtk_seninf_input_update(input, SENINF_CTRL, SENINF_EN, 1);
	mtk_seninf_input_update(input, SENINF_CTRL, PAD2CAM_DATA_SEL,
				SENINF_PAD_10BIT);
	mtk_seninf_input_update(input, SENINF_CTRL, SENINF_SRC_SEL, 0);
	mtk_seninf_input_update(input, SENINF_CTRL_EXT, SENINF_CSI2_IP_EN, 1);
	mtk_seninf_input_update(input, SENINF_CTRL_EXT, SENINF_NCSI2_IP_EN, 0);

	/* DPCM Enable */
	if (fmtinfo->flags & MTK_SENINF_FORMAT_DPCM)
		val = SENINF_CSI2_DPCM_DI_2A_DPCM_EN;
	else
		val = 0;
	mtk_seninf_input_write(input, SENINF_CSI2_DPCM, val);

	/* Clear VC/DT interleaving filters (matching stock setSeninfVC) */
	mtk_seninf_input_write(input, SENINF_CSI2_DI, 0);
	mtk_seninf_input_write(input, SENINF_CSI2_DI_CTRL, 0);
	mtk_seninf_input_write(input, SENINF_CSI2_DI_EXT, 0);
	mtk_seninf_input_write(input, SENINF_CSI2_DI_CTRL_EXT, 0);

	/* Settle delay */
	mtk_seninf_input_write(input, SENINF_CSI2_LNRD_TIMING,
			       FIELD_PREP(SENINF_CSI2_LNRD_TIMING_DATA_SETTLE_PARAMETER,
					  mtk_seninf_get_settle_delay()) |
			       clamp_t(u32, data_term, 0, 0xff));

	/* CSI2 control */
	val = mtk_seninf_input_read(input, SENINF_CSI2_CTL);
	val &= ~(SENINF_CSI2_CTL_CLOCK_LANE_EN | GENMASK(3, 0));
	val |= FIELD_PREP(SENINF_CSI2_CTL_ED_SEL,
			  DATA_HEADER_ORDER_DI_WCL_WCH) |
	       SENINF_CSI2_CTL_CLOCK_LANE_EN | (BIT(num_data_lanes) - 1);
	mtk_seninf_input_write(input, SENINF_CSI2_CTL, val);

	mtk_seninf_input_update(input, SENINF_CSI2_RESYNC_MERGE_CTL,
				BYPASS_LANE_RESYNC, 0);
	mtk_seninf_input_update(input, SENINF_CSI2_RESYNC_MERGE_CTL,
				CDPHY_SEL, 0);
	mtk_seninf_input_update(input, SENINF_CSI2_RESYNC_MERGE_CTL,
				CPHY_LANE_RESYNC_CNT, 3);
	mtk_seninf_input_update(input, SENINF_CSI2_MODE, CSR_CSI2_MODE, 0);
	mtk_seninf_input_update(input, SENINF_CSI2_MODE, CSR_CSI2_HEADER_LEN,
				0);
	mtk_seninf_input_update(input, SENINF_CSI2_DPHY_SYNC, SYNC_SEQ_MASK_0,
				0xff00);
	mtk_seninf_input_update(input, SENINF_CSI2_DPHY_SYNC, SYNC_SEQ_PAT_0,
				0x001d);

	mtk_seninf_input_update(input, SENINF_CSI2_CTL, CLOCK_HS_OPTION,
				csi_clock_hs_opt ? 1 : 0);
	mtk_seninf_input_update(input, SENINF_CSI2_CTL, HSRX_DET_EN, 0);
	mtk_seninf_input_update(input, SENINF_CSI2_CTL, HS_TRAIL_EN, 1);
	mtk_seninf_input_update(input, SENINF_CSI2_HS_TRAIL, HS_TRAIL_PARAMETER,
				hs_trail_override >= 0 ?
				clamp_t(u32, hs_trail_override, 0, 0xff) :
				conf->hs_trail);

	/* Set debug port to output packet number */
	mtk_seninf_input_update(input, SENINF_CSI2_DGB_SEL, DEBUG_EN, 1);
	mtk_seninf_input_update(input, SENINF_CSI2_DGB_SEL, DEBUG_SEL, 0x1a);

	if (conf->csi2_spare0_hq)
		mtk_seninf_input_write(input, SENINF_CSI2_SPARE0, 0xfffffffe);
	else
		mtk_seninf_input_write(input, SENINF_CSI2_SPARE0,
				       mtk_seninf_input_read(input, SENINF_CSI2_SPARE0) & ~BIT(0));

	/* Enable and clear all CSI2 interrupts so that the status latches */
	mtk_seninf_input_write(input, SENINF_CSI2_INT_EN, 0xffffffff);
	mtk_seninf_input_write(input, SENINF_CSI2_INT_STATUS, 0xffffffff);
	mtk_seninf_input_write(input, SENINF_CSI2_INT_EN_EXT, 0x1f);
	mtk_seninf_input_write(input, SENINF_CSI2_INT_STATUS_EXT, 0x1f);

	/* Reset the CSI2 to commit changes */
	mtk_seninf_input_update(input, SENINF_CTRL, CSI2_SW_RST, 1);
	udelay(1);
	mtk_seninf_input_update(input, SENINF_CTRL, CSI2_SW_RST, 0);
}

static void mtk_seninf_mux_setup(struct mtk_seninf_mux *mux,
				 struct mtk_seninf_input *input,
				 struct v4l2_subdev_state *state)
{
	const struct mtk_seninf_format_info *fmtinfo;
	const struct v4l2_mbus_framefmt *format;
	unsigned int pix_sel_ext;
	unsigned int pix_sel;
	unsigned int hs_pol = 0;
	unsigned int vs_pol = 0;
	unsigned int val;
	u32 rst_mask;

	format = v4l2_subdev_state_get_format(state, SENINF_CH_PAD_SINK);
	fmtinfo = mtk_seninf_format_info(format->code);

	/* Enable mux */
	mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, SENINF_MUX_EN, 1);
	mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, SENINF_SRC_SEL,
			      SENINF_MIPI_SENSOR);
	mtk_seninf_mux_update(mux, SENINF_MUX_CTRL_EXT, SENINF_SRC_SEL_EXT,
			      SENINF_NORMAL_MODEL);

	pix_sel_ext = 0;
	pix_sel = input->seninf->conf->two_pixel_mode ? 1 : 0;
	mtk_seninf_mux_update(mux, SENINF_MUX_CTRL_EXT, SENINF_PIX_SEL_EXT,
			      pix_sel_ext);
	mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, SENINF_PIX_SEL, pix_sel);

	if (fmtinfo->flags & MTK_SENINF_FORMAT_JPEG) {
		mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, FIFO_FULL_WR_EN, 0);
		mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, FIFO_FLUSH_EN,
				      FIFO_FLUSH_EN_JPEG_2_PIXEL_MODE);
		mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, FIFO_PUSH_EN,
				      FIFO_PUSH_EN_JPEG_2_PIXEL_MODE);
	} else {
		mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, FIFO_FULL_WR_EN, 2);
		mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, FIFO_FLUSH_EN,
				      FIFO_FLUSH_EN_NORMAL_MODE);
		mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, FIFO_PUSH_EN,
				      FIFO_PUSH_EN_NORMAL_MODE);
	}

	mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, SENINF_HSYNC_POL, hs_pol);
	mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, SENINF_VSYNC_POL, vs_pol);

	val = mtk_seninf_mux_read(mux, SENINF_MUX_CTRL);
	rst_mask = SENINF_MUX_CTRL_SENINF_IRQ_SW_RST |
		   SENINF_MUX_CTRL_SENINF_MUX_SW_RST;

	mtk_seninf_mux_write(mux, SENINF_MUX_CTRL, val | rst_mask);
	mtk_seninf_mux_write(mux, SENINF_MUX_CTRL, val & ~rst_mask);
	mtk_seninf_mux_write(mux, SENINF_MUX_CTRL_EXT,
			     mtk_seninf_mux_read(mux, SENINF_MUX_CTRL_EXT) |
			     BIT(8));

	/* HQ */
	val = SENINF_FIFO_FULL_SEL;

	/* SPARE field meaning is unknown */
	val |= 0xc0000;
	mtk_seninf_mux_write(mux, SENINF_MUX_SPARE, val);
}

static void mtk_seninf_top_mux_setup(struct mtk_seninf *priv,
				     enum mtk_seninf_id seninf_id,
				     const struct mtk_seninf_mux *mux)
{
	unsigned int val;

	/*
	 * Use the top mux (from SENINF input to MUX) to configure routing, and
	 * hardcode a 1:1 mapping from the MUX instances to the SENINF outputs.
	 */
	val = mtk_seninf_read(priv, SENINF_TOP_MUX_CTRL)
		    & ~(0xf << (mux->mux_id * 4));
	val |= (seninf_id & 0xf) << (mux->mux_id * 4);
	mtk_seninf_write(priv, SENINF_TOP_MUX_CTRL, val);

	if (priv->conf->cam_mux_8365) {
		/*
		 * We currently support only seninf version 3.0
		 * where camsv0 and camsv1 are hardwired respectively to
		 * SENINF_CAM2 and SENINF_CAM3 i.e :
		 *  - SENINF_TOP_CAM_MUX_CTRL[11:8] = 0
		 *  - SENINF_TOP_CAM_MUX_CTRL[15:12] = 1
		 * so we hardcode it here
		 */
		mtk_seninf_update(priv, SENINF_TOP_CAM_MUX_CTRL,
				  SENINF_CAM2_MUX_SRC_SEL, 0);
		mtk_seninf_update(priv, SENINF_TOP_CAM_MUX_CTRL,
				  SENINF_CAM3_MUX_SRC_SEL, 1);
		return;
	}

	/*
	 * MT8183: CAMx -> CAMSV wiring found on hardware: CAM2 -> CAMSV1,
	 * CAM3 -> CAMSV2. cam_mux_out = -1 routes the mux to every CAMx
	 * output instead (as the ChromeOS driver did by writing 0), which only
	 * works with one camera streaming at a time.
	 */
	if (cam_mux_out < 0) {
		val = 0;
		for (unsigned int i = 0; i < 8; i++)
			val |= (mux->mux_id & 0xf) << (i * 4);
	} else {
		unsigned int out = cam_mux_out + mux->pad - priv->conf->nb_inputs;

		val = mtk_seninf_read(priv, SENINF_TOP_CAM_MUX_CTRL);
		val &= ~(0xf << (out * 4));
		val |= (mux->mux_id & 0xf) << (out * 4);
	}
	mtk_seninf_write(priv, SENINF_TOP_CAM_MUX_CTRL, val);
	dev_dbg(priv->dev, "TOP_MUX_CTRL %08x CAM_MUX_CTRL %08x\n",
		 mtk_seninf_read(priv, SENINF_TOP_MUX_CTRL), val);
}

static enum mtk_seninf_id mtk_seninf_tm_id(const struct mtk_seninf_mux *mux)
{
	if (tm_src >= 0 && tm_src <= SENINF_4)
		return (enum mtk_seninf_id)tm_src;

	return (enum mtk_seninf_id)mux->mux_id;
}

static void mtk_seninf_test_pattern(struct mtk_seninf_input *input,
				    struct mtk_seninf_mux *mux,
				    struct v4l2_subdev_state *state)
{
	struct mtk_seninf *priv = input->seninf;
	const struct v4l2_mbus_framefmt *format;
	enum mtk_seninf_id tm_id = mtk_seninf_tm_id(mux);
	void __iomem *tm_base = priv->base + 0x1000 * tm_id;
	u32 val, rst_mask;

	format = v4l2_subdev_state_get_format(state, SENINF_CH_PAD_SINK);
	input->tm_seninf_id = tm_id;

	mutex_lock(&priv->lock);
	val = readl(tm_base + SENINF_CTRL);
	val &= ~(SENINF_CTRL_PAD2CAM_DATA_SEL | SENINF_CTRL_SENINF_SRC_SEL);
	val |= SENINF_CTRL_SENINF_EN |
	       FIELD_PREP(SENINF_CTRL_PAD2CAM_DATA_SEL, SENINF_PAD_10BIT) |
	       FIELD_PREP(SENINF_CTRL_SENINF_SRC_SEL, 1);
	writel(val, tm_base + SENINF_CTRL);

	val = readl(tm_base + SENINF_CTRL_EXT);
	val |= SENINF_CTRL_EXT_SENINF_TESTMDL_IP_EN;
	writel(val, tm_base + SENINF_CTRL_EXT);

	writel(0x0, tm_base + SENINF_TG1_PH_CNT);
	writel(0x00010001, tm_base + SENINF_TG1_SEN_CK);
	writel(FIELD_PREP(SENINF_TG1_TM_SIZE_TM_LINE, format->height + 8) |
	       FIELD_PREP(SENINF_TG1_TM_SIZE_TM_PXL, format->width),
	       tm_base + SENINF_TG1_TM_SIZE);
	writel(TEST_MODEL_CLK_DIVIDED_CNT, tm_base + SENINF_TG1_TM_CLK);
	writel(TIME_STAMP_DIVIDER, tm_base + SENINF_TG1_TM_STP);
	writel(SENINF_TG1_TM_CTL_TM_EN |
	       FIELD_PREP(SENINF_TG1_TM_CTL_TM_PAT, 0xc) |
	       FIELD_PREP(SENINF_TG1_TM_CTL_TM_VSYNC, 4) |
	       FIELD_PREP(SENINF_TG1_TM_CTL_TM_DUMMYPXL, 0x28),
	       tm_base + SENINF_TG1_TM_CTL);

	mtk_seninf_top_mux_setup(priv, tm_id, mux);
	mutex_unlock(&priv->lock);

	mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, SENINF_SRC_SEL, 1);
	mtk_seninf_mux_update(mux, SENINF_MUX_CTRL_EXT, SENINF_SRC_SEL_EXT,
			      SENINF_TEST_MODEL);

	val = mtk_seninf_mux_read(mux, SENINF_MUX_CTRL);
	rst_mask = SENINF_MUX_CTRL_SENINF_IRQ_SW_RST |
		   SENINF_MUX_CTRL_SENINF_MUX_SW_RST;
	mtk_seninf_mux_write(mux, SENINF_MUX_CTRL, val | rst_mask);
	mtk_seninf_mux_write(mux, SENINF_MUX_CTRL, val & ~rst_mask);

	dev_dbg(priv->dev, "test pattern %ux%u on input %u tm %u mux %u\n",
		format->width, format->height, input->pad, tm_id, mux->mux_id);
}

/*
 * The simple libcamera pipeline does not drive lenses, and a voice-coil lens
 * left at its rest position is focused beyond infinity. Move the lens linked
 * to the sensor (DT lens-focus -> ancillary link) to a fixed position while
 * streaming, and back to rest (no coil current) when the stream stops.
 */
static struct v4l2_subdev *mtk_seninf_find_lens(struct mtk_seninf_input *input)
{
	struct media_entity *sensor = &input->source_sd->entity;
	struct media_link *link;

	list_for_each_entry(link, &sensor->links, list) {
		struct media_entity *ent;

		if ((link->flags & MEDIA_LNK_FL_LINK_TYPE) !=
		    MEDIA_LNK_FL_ANCILLARY_LINK)
			continue;

		ent = gobj_to_entity(link->gobj1);
		if (ent == sensor)
			ent = gobj_to_entity(link->gobj0);
		if (ent->function == MEDIA_ENT_F_LENS &&
		    is_media_entity_v4l2_subdev(ent))
			return media_entity_to_v4l2_subdev(ent);
	}

	return NULL;
}

static void mtk_seninf_lens_set(struct mtk_seninf_input *input, bool on)
{
	struct v4l2_ctrl *ctrl;
	int ret;

	if (on) {
		if (lens_focus < 0 || input->lens_active)
			return;
		input->lens = mtk_seninf_find_lens(input);
		if (!input->lens)
			return;
		ret = pm_runtime_resume_and_get(input->lens->dev);
		if (ret < 0) {
			dev_warn(input->seninf->dev, "lens power-up failed: %d\n", ret);
			return;
		}
		input->lens_active = true;
	} else if (!input->lens_active) {
		return;
	}

	ctrl = v4l2_ctrl_find(input->lens->ctrl_handler, V4L2_CID_FOCUS_ABSOLUTE);
	if (ctrl) {
		ret = v4l2_ctrl_s_ctrl(ctrl, on ? clamp_t(s32, lens_focus, ctrl->minimum,
							  ctrl->maximum) :
				       ctrl->minimum);
		if (ret)
			dev_warn(input->seninf->dev, "lens focus: %d\n", ret);
		else
			dev_dbg(input->seninf->dev, "lens %s at %d\n",
				input->lens->name, on ? lens_focus : 0);
	}

	if (!on) {
		pm_runtime_put_sync_suspend(input->lens->dev);
		input->lens_active = false;
	}
}

static void mtk_seninf_restore_csi2_override(struct mtk_seninf_input *input)
{
	if (!input->csi2_override_active)
		return;

	input->seninf_id = input->orig_seninf_id;
	input->base = input->orig_base;
	input->phy = input->orig_phy;
	input->csi2_override_active = false;
}

static bool mtk_seninf_apply_csi_override(struct mtk_seninf *priv,
					  struct mtk_seninf_input *input)
{
	enum mtk_seninf_port target_port;
	enum mtk_seninf_id target_seninf;
	int override;

	if (input->ch_idx == 0)
		override = ch0_csi_port;
	else if (input->ch_idx == 1)
		override = ch1_csi_port;
	else
		return false;

	switch (override) {
	case 0:
		target_port = CSI_PORT_0;
		target_seninf = SENINF_1;
		break;
	case 1:
		target_port = CSI_PORT_1;
		target_seninf = SENINF_3;
		break;
	case 2:
		target_port = CSI_PORT_2;
		target_seninf = SENINF_5;
		break;
	case 3:
		target_port = CSI_PORT_2;
		target_seninf = SENINF_4;
		break;
	default:
		return false;
	}

	if (!priv->phy[target_port])
		return false;

	input->orig_seninf_id = input->seninf_id;
	input->orig_base = input->base;
	input->orig_phy = input->phy;
	input->seninf_id = target_seninf;
	input->base = priv->base + 0x1000 * target_seninf;
	input->phy = priv->phy[target_port];
	input->csi2_override_active = true;

	dev_info(priv->dev, "override ch%u -> csi%u seninf%u\n",
		 input->ch_idx, target_port, target_seninf + 1);

	mutex_lock(&priv->lock);
	mtk_seninf_setup_top_phy_port(priv, target_port, input->bus.clock_lane);
	mutex_unlock(&priv->lock);

	return true;
}

static int mtk_seninf_start(struct mtk_seninf *priv,
			    struct v4l2_subdev_state *state,
			    struct mtk_seninf_input *input,
			    struct mtk_seninf_mux *mux)
{
	int ret;

	if (priv->conf->init_top_ctrl) {
		u32 val;

		mutex_lock(&priv->lock);
		val = mtk_seninf_read(priv, SENINF_TOP_CTRL);
		val &= ~(SENINF_TOP_CTRL_SENINF_PCLK_EN |
			 SENINF_TOP_CTRL_SENINF2_PCLK_EN);
		if (top_ctrl_lp_clr)
			val &= ~SENINF_TOP_CTRL_MUX_LP_MODE;
		mtk_seninf_write(priv, SENINF_TOP_CTRL, val);
		mutex_unlock(&priv->lock);
	}

	if (!mtk_seninf_apply_csi_override(priv, input)) {
		mutex_lock(&priv->lock);
		mtk_seninf_csi2_setup_phy(priv);
		mutex_unlock(&priv->lock);
	}

	ret = phy_power_on(input->phy);
	if (ret) {
		dev_err(priv->dev, "failed to power on PHY: %d\n", ret);
		mtk_seninf_restore_csi2_override(input);
		return ret;
	}

	mtk_seninf_lens_set(input, true);

	mtk_seninf_input_setup_csi2_rx(input);
	mtk_seninf_input_setup_csi2(input, state);

	mutex_lock(&priv->lock);
	mtk_seninf_top_mux_setup(priv, input->seninf_id, mux);
	mutex_unlock(&priv->lock);
	mtk_seninf_mux_setup(mux, input, state);

	if (test_model || test_pattern) {
		ret = clk_prepare_enable(priv->camtm_clk);
		if (ret) {
			dev_err(priv->dev, "failed to enable camtm clk: %d\n",
				ret);
			mtk_seninf_lens_set(input, false);
			phy_power_off(input->phy);
			mtk_seninf_restore_csi2_override(input);
			return ret;
		}
		input->tm_clk_enabled = true;
		mtk_seninf_test_pattern(input, mux, state);
	}

	return 0;
}

static void mtk_seninf_stop(struct mtk_seninf_input *input,
			    struct mtk_seninf_mux *mux)
{
	struct mtk_seninf *priv = input->seninf;
	u32 rst_mask;
	unsigned int val;

	if (input->tm_clk_enabled) {
		void __iomem *tm_base = priv->base + 0x1000 * input->tm_seninf_id;

		mutex_lock(&priv->lock);
		writel(0, tm_base + SENINF_TG1_TM_CTL);
		writel(readl(tm_base + SENINF_CTRL_EXT) &
		       ~SENINF_CTRL_EXT_SENINF_TESTMDL_IP_EN,
		       tm_base + SENINF_CTRL_EXT);
		val = readl(tm_base + SENINF_CTRL);
		val &= ~SENINF_CTRL_SENINF_SRC_SEL;
		if (input->tm_seninf_id != input->seninf_id)
			val &= ~SENINF_CTRL_SENINF_EN;
		writel(val, tm_base + SENINF_CTRL);
		mtk_seninf_top_mux_setup(priv, input->seninf_id, mux);
		mutex_unlock(&priv->lock);
		clk_disable_unprepare(priv->camtm_clk);
		input->tm_clk_enabled = false;
	}

	/* Disable CSI2(2.5G) first */
	val = mtk_seninf_input_read(input, SENINF_CSI2_CTL);
	val &= ~(SENINF_CSI2_CTL_CLOCK_LANE_EN |
		 SENINF_CSI2_CTL_DATA_LANE3_EN |
		 SENINF_CSI2_CTL_DATA_LANE2_EN |
		 SENINF_CSI2_CTL_DATA_LANE1_EN |
		 SENINF_CSI2_CTL_DATA_LANE0_EN);
	mtk_seninf_input_write(input, SENINF_CSI2_CTL, val);

	mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, SENINF_MUX_EN, 0);
	mtk_seninf_mux_write(mux, SENINF_MUX_INTSTA, 0xffffffff);
	val = mtk_seninf_mux_read(mux, SENINF_MUX_CTRL);
	rst_mask = SENINF_MUX_CTRL_SENINF_IRQ_SW_RST |
		   SENINF_MUX_CTRL_SENINF_MUX_SW_RST;
	mtk_seninf_mux_write(mux, SENINF_MUX_CTRL, val | rst_mask);
	mtk_seninf_mux_write(mux, SENINF_MUX_CTRL, val & ~rst_mask);
	mtk_seninf_input_update(input, SENINF_CTRL, SENINF_EN, 0);

	mtk_seninf_lens_set(input, false);

	phy_power_off(input->phy);
	mtk_seninf_restore_csi2_override(input);
}

/* -----------------------------------------------------------------------------
 * V4L2 Subdev Operations
 */

static void mtk_seninf_log_csi2_state(struct mtk_seninf_input *input,
				      const char *phase)
{
	struct mtk_seninf *priv = input->seninf;
	u32 phy_reg = SENINF_TOP_PHY_SENINF_CTL_CSI0;

	if (input->seninf_id == SENINF_3)
		phy_reg = SENINF_TOP_PHY_SENINF_CTL_CSI1;
	else if (input->seninf_id >= SENINF_4)
		phy_reg = SENINF_TOP_PHY_SENINF_CTL_CSI2;

	dev_info(priv->dev,
		 "seninf%u %s: ctl=%08x tim=%08x int=%08x/%08x lnrc=%02x lnrd=%08x hsrx=%08x dbg=%08x fln=%08x\n",
		 input->seninf_id + 1, phase,
		 mtk_seninf_input_read(input, SENINF_CSI2_CTL),
		 mtk_seninf_input_read(input, SENINF_CSI2_LNRD_TIMING),
		 mtk_seninf_input_read(input, SENINF_CSI2_INT_STATUS),
		 mtk_seninf_input_read(input, SENINF_CSI2_INT_STATUS_EXT),
		 mtk_seninf_input_read(input, SENINF_CSI2_LNRC_FSM),
		 mtk_seninf_input_read(input, SENINF_CSI2_LNRD_FSM),
		 mtk_seninf_input_read(input, SENINF_CSI2_HSRX_DBG),
		 mtk_seninf_input_read(input, SENINF_CSI2_DBG_PORT),
		 mtk_seninf_input_read(input, SENINF_CSI2_FRAME_LINE_NUM));
	dev_info(priv->dev,
		 "seninf%u %s: top=%08x phy=%08x con24=%08x mode=%08x sync=%08x resync=%08x spare0=%08x det2=%08x\n",
		 input->seninf_id + 1, phase,
		 mtk_seninf_read(priv, SENINF_TOP_CTRL),
		 mtk_seninf_read(priv, phy_reg),
		 mtk_seninf_input_read(input, MIPI_RX_CON24_CSI0),
		 mtk_seninf_input_read(input, SENINF_CSI2_MODE),
		 mtk_seninf_input_read(input, SENINF_CSI2_DPHY_SYNC),
		 mtk_seninf_input_read(input, SENINF_CSI2_RESYNC_MERGE_CTL),
		 mtk_seninf_input_read(input, SENINF_CSI2_SPARE0),
		 mtk_seninf_input_read(input, SENINF_CSI2_DETECT_DBG2));
}

static int seninf_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct mtk_seninf_channel *ch = sd_to_mtk_seninf_ch(sd);
	struct mtk_seninf *priv = ch->seninf;
	struct mtk_seninf_input *input;
	struct mtk_seninf_mux *mux;
	struct v4l2_subdev *source;
	int ret;

	/* Stream control can only operate on source pad 1. */
	if (pad != SENINF_CH_PAD_SOURCE)
		return -EINVAL;

	if (ch->id >= priv->conf->nb_outputs)
		return -ENOLINK;

	input = ch->input;
	mux = &priv->muxes[ch->id];
	if (!input || !input->source_sd || !input->source_pad || !input->base)
		return -ENOLINK;

	source = input->source_sd;

	ret = pm_runtime_resume_and_get(priv->dev);
	if (ret < 0) {
		dev_err(priv->dev, "failed to get pm_runtime: %d\n", ret);
		return ret;
	}

	/* Start the SENINF first and then the source. */
	ret = mtk_seninf_start(priv, state, input, mux);
	if (ret)
		goto err_pm_put;

	if (!(test_model || test_pattern))
		mtk_seninf_log_csi2_state(input, "pre-stream");

	ret = v4l2_subdev_enable_streams(source, input->source_pad->index, BIT(0));
	if (ret) {
		dev_err(priv->dev, "failed to start source %s: %d\n",
			source->entity.name, ret);
		goto err_no_stream;
	}

	if (!(test_model || test_pattern)) {
		mtk_seninf_input_write(input, SENINF_CSI2_INT_STATUS,
				       0xffffffff);
		mtk_seninf_input_write(input, SENINF_CSI2_INT_STATUS_EXT,
				       0x1f);
		if (post_rst) {
			mtk_seninf_input_update(input, SENINF_CTRL,
						CSI2_SW_RST, 1);
			udelay(1);
			mtk_seninf_input_update(input, SENINF_CTRL,
						CSI2_SW_RST, 0);
			mtk_seninf_input_write(input, SENINF_CSI2_INT_STATUS,
					       0xffffffff);
			mtk_seninf_input_write(input,
					       SENINF_CSI2_INT_STATUS_EXT,
					       0x1f);
		}
		msleep(50);
		mtk_seninf_log_csi2_state(input, "post-stream");
	}

	return 0;

err_no_stream:
	mtk_seninf_stop(input, mux);
err_pm_put:
	pm_runtime_put_sync_suspend(priv->dev);

	return ret;
}

static int seninf_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct mtk_seninf_channel *ch = sd_to_mtk_seninf_ch(sd);
	struct mtk_seninf *priv = ch->seninf;
	struct mtk_seninf_input *input;
	struct mtk_seninf_mux *mux;
	struct v4l2_subdev *source;
	int ret = 0;

	/* Stream control can only operate on source pad 1. */
	if (pad != SENINF_CH_PAD_SOURCE)
		return -EINVAL;

	if (ch->id >= priv->conf->nb_outputs)
		return -ENOLINK;

	input = ch->input;
	mux = &priv->muxes[ch->id];
	if (!input)
		return -ENOLINK;

	source = input->source_sd;

	if (source && input->source_pad) {
		ret = v4l2_subdev_disable_streams(source,
						  input->source_pad->index,
						  BIT(0));
		if (ret)
			dev_err(priv->dev, "failed to stop source %s: %d\n",
				source->entity.name, ret);
	}

	mtk_seninf_stop(input, mux);
	pm_runtime_put_sync_suspend(priv->dev);
	return ret;
}

static const struct v4l2_mbus_framefmt mtk_seninf_default_fmt = {
	.code = SENINF_DEFAULT_BUS_FMT,
	.width = SENINF_DEFAULT_WIDTH,
	.height = SENINF_DEFAULT_HEIGHT,
	.field = V4L2_FIELD_NONE,
	.colorspace = V4L2_COLORSPACE_SRGB,
	.xfer_func = V4L2_XFER_FUNC_DEFAULT,
	.ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT,
	.quantization = V4L2_QUANTIZATION_DEFAULT,
};

static int seninf_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_mbus_framefmt *fmt;

	fmt = v4l2_subdev_state_get_format(state, SENINF_CH_PAD_SINK);
	if (fmt)
		*fmt = mtk_seninf_default_fmt;

	fmt = v4l2_subdev_state_get_format(state, SENINF_CH_PAD_SOURCE);
	if (fmt)
		*fmt = mtk_seninf_default_fmt;

	return 0;
}

static int seninf_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	const struct mtk_seninf_format_info *fmtinfo;

	if (code->index >= ARRAY_SIZE(mtk_seninf_formats))
		return -EINVAL;

	fmtinfo = &mtk_seninf_formats[code->index];
	if (fmtinfo->flags & MTK_SENINF_FORMAT_INPUT_ONLY &&
	    code->pad == SENINF_CH_PAD_SOURCE)
		return -EINVAL;

	code->code = fmtinfo->code;

	return 0;
}

static int seninf_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	const struct mtk_seninf_format_info *fmtinfo;
	struct v4l2_mbus_framefmt *format;

	/*
	 * Default to the first format if the requested media bus code isn't
	 * supported.
	 */
	fmtinfo = mtk_seninf_format_info(fmt->format.code);
	if (!fmtinfo) {
		fmtinfo = &mtk_seninf_formats[0];
		fmt->format.code = fmtinfo->code;
	}

	/* Interlaced formats are not supported yet. */
	fmt->format.field = V4L2_FIELD_NONE;

	/* Store the format. */
	format = v4l2_subdev_state_get_format(state, fmt->pad);
	if (!format)
		return -EINVAL;

	*format = fmt->format;

	if (fmt->pad == SENINF_CH_PAD_SOURCE)
		return 0;

	/* Propagate the format from sink pad 0 to source pad 1. */
	format = v4l2_subdev_state_get_format(state, SENINF_CH_PAD_SOURCE);
	if (!format)
		return -EINVAL;

	*format = fmt->format;

	if (fmtinfo->flags & MTK_SENINF_FORMAT_INPUT_ONLY)
		format->code = fmtinfo->uncompressed;

	return 0;
}

static const struct v4l2_subdev_core_ops seninf_subdev_core_ops = {
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_pad_ops seninf_subdev_pad_ops = {
	.enum_mbus_code = seninf_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = seninf_set_fmt,
	.link_validate = v4l2_subdev_link_validate_default,
	.enable_streams = seninf_enable_streams,
	.disable_streams = seninf_disable_streams,
};

static const struct v4l2_subdev_ops seninf_subdev_ops = {
	.core = &seninf_subdev_core_ops,
	.pad = &seninf_subdev_pad_ops,
};

static const struct v4l2_subdev_internal_ops seninf_subdev_internal_ops = {
	.init_state = seninf_init_state,
};

/* -----------------------------------------------------------------------------
 * Media Entity Operations
 */

static const struct media_entity_operations seninf_media_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int seninf_channel_subdev_init(struct mtk_seninf *priv, unsigned int id)
{
	struct mtk_seninf_channel *ch = &priv->channels[id];
	struct v4l2_subdev *sd = &ch->subdev;
	struct device *dev = priv->dev;
	int ret;

	ch->id = id;
	ch->seninf = priv;
	ch->pads[SENINF_CH_PAD_SINK].flags = MEDIA_PAD_FL_SINK;
	ch->pads[SENINF_CH_PAD_SOURCE].flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sd->entity, SENINF_CH_NUM_PADS, ch->pads);
	if (ret)
		return ret;

	v4l2_subdev_init(sd, &seninf_subdev_ops);
	sd->internal_ops = &seninf_subdev_internal_ops;
	sd->dev = dev;
	sd->entity.function = MEDIA_ENT_F_VID_IF_BRIDGE;
	sd->entity.ops = &seninf_media_ops;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;
	snprintf(sd->name, sizeof(sd->name), "%s-%u", dev_name(dev), id);
	v4l2_set_subdevdata(sd, ch);

	ret = v4l2_device_register_subdev(&priv->v4l2_dev, sd);
	if (ret) {
		dev_err_probe(dev, ret, "Failed to register channel %u subdev\n", id);
		goto err_media;
	}

	ret = v4l2_subdev_init_finalize(sd);
	if (ret)
		goto err_unreg;

	ch->registered = true;
	return 0;

err_unreg:
	v4l2_device_unregister_subdev(sd);
err_media:
	media_entity_cleanup(&sd->entity);
	return ret;
}

static void seninf_channels_cleanup(struct mtk_seninf *priv)
{
	unsigned int i;

	for (i = 0; i < priv->conf->nb_outputs; i++) {
		struct mtk_seninf_channel *ch = &priv->channels[i];

		if (!ch->registered)
			continue;

		v4l2_device_unregister_subdev(&ch->subdev);
		v4l2_subdev_cleanup(&ch->subdev);
		media_entity_cleanup(&ch->subdev.entity);
		ch->registered = false;
	}
}

/* -----------------------------------------------------------------------------
 * Async Subdev Notifier
 */

struct mtk_seninf_async_subdev {
	struct v4l2_async_connection asc;
	struct mtk_seninf_input *input;
	unsigned int port;
};

static int mtk_seninf_fwnode_parse(struct device *dev, unsigned int id)
{
	static const char * const phy_names[] = {
		"csi0", "csi1", "csi2", "csi0b"
	};
	struct mtk_seninf *priv = dev_get_drvdata(dev);
	struct fwnode_handle *ep, *fwnode;
	struct mtk_seninf_input *input;
	struct mtk_seninf_async_subdev *asd;
	struct v4l2_fwnode_endpoint vep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	unsigned int port, ch_idx;
	int ret;

	ep = fwnode_graph_get_endpoint_by_id(dev_fwnode(dev), id, 0, 0);
	if (!ep)
		return 0;

	fwnode = fwnode_graph_get_remote_endpoint(ep);
	if (!fwnode) {
		ret = 0;
		goto out;
	}
	ret = v4l2_fwnode_endpoint_parse(ep, &vep);
	if (ret) {
		dev_err(dev, "Failed to parse %p fw\n", to_of_node(fwnode));
		ret = -EINVAL;
		goto out;
	}

	asd = v4l2_async_nf_add_fwnode(&priv->notifier, fwnode,
				       struct mtk_seninf_async_subdev);
	if (IS_ERR(asd)) {
		ret = PTR_ERR(asd);
		goto out;
	}

	port = vep.base.port;
	asd->port = port;

	if (mtk_seninf_pad_is_source(priv, port)) {
		ch_idx = port - priv->conf->nb_inputs;
		if (ch_idx < priv->conf->nb_outputs)
			priv->channels[ch_idx].used = true;
		ret = 0;
		goto out;
	}

	input = &priv->inputs[port];

	input->pad = port;
	input->ch_idx = UINT_MAX;
	input->seninf_id = priv->conf->port_to_seninf_id[port];
	input->base = priv->base + 0x1000 * input->seninf_id;
	input->seninf = priv;

	input->bus = vep.bus.mipi_csi2;

	if (priv->phy[port]) {
		input->phy = priv->phy[port];
	} else {
		input->phy = devm_phy_get(dev, phy_names[port]);
		if (IS_ERR(input->phy)) {
			dev_err(dev, "failed to get phy: %ld\n",
				PTR_ERR(input->phy));
			ret = PTR_ERR(input->phy);
			goto out;
		}
		priv->phy[port] = input->phy;
	}
	input->phy_mode = SENINF_PHY_MODE_4D1C;

	asd->input = input;

	ret = 0;
out:
	fwnode_handle_put(ep);
	fwnode_handle_put(fwnode);
	return ret;
}


static int mtk_seninf_notifier_bound(struct v4l2_async_notifier *notifier,
				     struct v4l2_subdev *sd,
				     struct v4l2_async_connection *asc)
{
	struct mtk_seninf *priv = container_of(notifier, struct mtk_seninf,
					       notifier);
	struct mtk_seninf_async_subdev *asd =
		container_of(asc, struct mtk_seninf_async_subdev, asc);
	struct mtk_seninf_channel *ch;
	unsigned int ch_idx;
	int ret;

	dev_dbg(priv->dev, "%s bound to SENINF port %u\n", sd->entity.name,
		asd->port);

	if (mtk_seninf_pad_is_sink(priv, asd->port)) {
		struct mtk_seninf_input *input = asd->input;
		int src_pad;

		ch_idx = input->ch_idx;
		if (ch_idx >= priv->conf->nb_outputs ||
		    !priv->channels[ch_idx].registered)
			return -EINVAL;
		ch = &priv->channels[ch_idx];

		src_pad = media_entity_get_fwnode_pad(&sd->entity,
						      asc->match.fwnode,
						      MEDIA_PAD_FL_SOURCE);
		if (src_pad < 0)
			src_pad = 0;

		ret = media_create_pad_link(&sd->entity, src_pad,
					    &ch->subdev.entity,
					    SENINF_CH_PAD_SINK,
					    MEDIA_LNK_FL_IMMUTABLE |
					    MEDIA_LNK_FL_ENABLED);
		if (ret)
			return ret;

		input->source_pad = &sd->entity.pads[src_pad];
		input->source_sd = sd;
	} else {
		struct device_link *link;

		ch_idx = asd->port - priv->conf->nb_inputs;
		if (ch_idx >= priv->conf->nb_outputs ||
		    !priv->channels[ch_idx].registered)
			return -EINVAL;
		ch = &priv->channels[ch_idx];

		link = device_link_add(sd->dev, priv->dev,
				       DL_FLAG_PM_RUNTIME | DL_FLAG_STATELESS);
		if (!link) {
			dev_err(priv->dev,
				"Failed to create device link to output %s\n",
				sd->name);
			return -EINVAL;
		}

		ret = media_create_pad_link(&ch->subdev.entity,
					    SENINF_CH_PAD_SOURCE,
					    &sd->entity, 0,
					    MEDIA_LNK_FL_IMMUTABLE |
					    MEDIA_LNK_FL_ENABLED);
	}

	if (ret) {
		dev_err(priv->dev, "Failed to create links between SENINF port %u and %s (%d)\n",
			asd->port, sd->entity.name, ret);
		return ret;
	}

	return 0;
}

static int mtk_seninf_notifier_complete(struct v4l2_async_notifier *notifier)
{
	struct mtk_seninf *priv = container_of(notifier, struct mtk_seninf,
					       notifier);
	int ret;

	ret = v4l2_device_register_subdev_nodes(&priv->v4l2_dev);
	if (ret) {
		dev_err(priv->dev, "Failed to register subdev nodes: %d\n",
			ret);
		return ret;
	}

	return 0;
}

static const struct v4l2_async_notifier_operations mtk_seninf_async_ops = {
	.bound = mtk_seninf_notifier_bound,
	.complete = mtk_seninf_notifier_complete,
};

static int mtk_seninf_v4l2_async_register(struct mtk_seninf *priv)
{
	const struct mtk_seninf_conf *conf = priv->conf;
	struct device *dev = priv->dev;
	unsigned int i, j;
	int ret;

	v4l2_async_nf_init(&priv->notifier, &priv->v4l2_dev);

	for (i = 0; i < conf->nb_inputs + conf->nb_outputs; ++i) {
		ret = mtk_seninf_fwnode_parse(dev, i);

		if (ret) {
			dev_err(dev,
				"Failed to parse endpoint at port %u: %d\n",
				i, ret);
			goto err_clean_notififer;
		}
	}

	/* Pass 1: preserve 1:1 port-to-channel affinity where output exists. */
	for (i = 0; i < conf->nb_inputs; ++i) {
		if (!priv->inputs[i].base)
			continue;
		if (i < conf->nb_outputs && priv->channels[i].used &&
		    !priv->channels[i].input) {
			priv->channels[i].input = &priv->inputs[i];
			priv->inputs[i].ch_idx = i;
		}
	}

	/* Pass 2: bind remaining inputs (e.g. CSI2/port@2) to free channels. */
	for (i = 0; i < conf->nb_inputs; ++i) {
		if (!priv->inputs[i].base || priv->inputs[i].ch_idx != UINT_MAX)
			continue;
		for (j = 0; j < conf->nb_outputs; ++j) {
			if (priv->channels[j].used && !priv->channels[j].input) {
				priv->channels[j].input = &priv->inputs[i];
				priv->inputs[i].ch_idx = j;
				break;
			}
		}
		if (priv->inputs[i].ch_idx == UINT_MAX) {
			dev_err(dev, "No free output channel for input port %u\n",
				i);
			ret = -EINVAL;
			goto err_clean_notififer;
		}
	}

	for (i = 0; i < conf->nb_outputs; ++i) {
		if (!priv->channels[i].used)
			continue;

		ret = seninf_channel_subdev_init(priv, i);
		if (ret)
			goto err_clean_channels;
	}

	priv->notifier.ops = &mtk_seninf_async_ops;
	ret = v4l2_async_nf_register(&priv->notifier);
	if (ret) {
		dev_err(dev, "Failed to register async notifier: %d\n", ret);
		goto err_clean_channels;
	}
	return 0;

err_clean_channels:
	seninf_channels_cleanup(priv);
err_clean_notififer:
	v4l2_async_nf_cleanup(&priv->notifier);

	return ret;
}

/* -----------------------------------------------------------------------------
 * Probe & Remove
 */

static int mtk_seninf_v4l2_register(struct mtk_seninf *priv)
{
	struct device *dev = priv->dev;
	int ret;

	/* Initialize media device & v4l2_device. */
	struct media_device *media_dev = &priv->media_dev;
	const struct mtk_seninf_conf *conf = priv->conf;

	media_dev->dev = dev;
	strscpy(media_dev->model, conf->model, sizeof(media_dev->model));
	media_dev->hw_revision = 0;
	media_device_init(media_dev);

	priv->v4l2_dev.mdev = &priv->media_dev;

	ret = v4l2_device_register(dev, &priv->v4l2_dev);
	if (ret) {
		dev_err_probe(dev, ret, "Failed to register V4L2 device\n");
		goto err_clean_media;
	}

	/* Set up async device and per-channel subdevs */
	ret = mtk_seninf_v4l2_async_register(priv);
	if (ret) {
		dev_err_probe(dev, ret,
			      "Failed to register v4l2 async notifier\n");
		goto err_unreg_v4l2;
	}

	/* Register media device */
	ret = media_device_register(&priv->media_dev);
	if (ret) {
		dev_err_probe(dev, ret, "Failed to register media device\n");
		goto err_unreg_notifier;
	}

	return 0;

err_unreg_notifier:
	v4l2_async_nf_unregister(&priv->notifier);
	v4l2_async_nf_cleanup(&priv->notifier);
	seninf_channels_cleanup(priv);
err_unreg_v4l2:
	v4l2_device_unregister(&priv->v4l2_dev);
err_clean_media:
	media_device_cleanup(&priv->media_dev);
	return ret;
}

static int seninf_regs_show(struct seq_file *m, void *unused)
{
	struct mtk_seninf *priv = m->private;
	unsigned int nb_seninf = priv->conf->nb_inputs;
	unsigned int i;

	if (!pm_runtime_get_if_in_use(priv->dev)) {
		seq_puts(m, "not powered (only readable while streaming)\n");
		return 0;
	}

	seq_puts(m, "top:\n");
	seq_printf(m, "  TOP_CTRL                = 0x%08x\n",
		   readl(priv->base + SENINF_TOP_CTRL));
	seq_printf(m, "  TOP_MUX_CTRL            = 0x%08x\n",
		   readl(priv->base + SENINF_TOP_MUX_CTRL));
	seq_printf(m, "  TOP_CAM_MUX_CTRL        = 0x%08x\n",
		   readl(priv->base + SENINF_TOP_CAM_MUX_CTRL));
	seq_printf(m, "  TOP_PHY_SENINF_CTL_CSI0 = 0x%08x\n",
		   readl(priv->base + SENINF_TOP_PHY_SENINF_CTL_CSI0));
	seq_printf(m, "  TOP_PHY_SENINF_CTL_CSI1 = 0x%08x\n",
		   readl(priv->base + SENINF_TOP_PHY_SENINF_CTL_CSI1));
	seq_printf(m, "  TOP_PHY_SENINF_CTL_CSI2 = 0x%08x\n",
		   readl(priv->base + SENINF_TOP_PHY_SENINF_CTL_CSI2));

	if (priv->phy[CSI_PORT_2] &&
	    priv->conf->port_to_seninf_id[CSI_PORT_2] >= nb_seninf)
		nb_seninf = priv->conf->port_to_seninf_id[CSI_PORT_2] + 1;

	for (i = 0; i < nb_seninf; i++) {
		void __iomem *b = priv->base + 0x1000 * i;

		seq_printf(m, "seninf%u:\n", i + 1);
		seq_printf(m, "  CTRL                    = 0x%08x\n",
			   readl(b + SENINF_CTRL));
		seq_printf(m, "  CTRL_EXT                = 0x%08x\n",
			   readl(b + SENINF_CTRL_EXT));
		seq_printf(m, "  TG1_SEN_CK              = 0x%08x\n",
			   readl(b + SENINF_TG1_SEN_CK));
		seq_printf(m, "  TG1_TM_CTL              = 0x%08x\n",
			   readl(b + SENINF_TG1_TM_CTL));
		seq_printf(m, "  TG1_TM_SIZE             = 0x%08x\n",
			   readl(b + SENINF_TG1_TM_SIZE));
		seq_printf(m, "  MIPI_RX_CON24           = 0x%08x\n",
			   readl(b + MIPI_RX_CON24_CSI0));
		seq_printf(m, "  CSI2_CTL                = 0x%08x\n",
			   readl(b + SENINF_CSI2_CTL));
		seq_printf(m, "  CSI2_LNRC_TIMING        = 0x%08x\n",
			   readl(b + SENINF_CSI2_LNRC_TIMING));
		seq_printf(m, "  CSI2_LNRD_TIMING        = 0x%08x\n",
			   readl(b + SENINF_CSI2_LNRD_TIMING));
		seq_printf(m, "  CSI2_INT_EN             = 0x%08x\n",
			   readl(b + SENINF_CSI2_INT_EN));
		seq_printf(m, "  CSI2_INT_STATUS         = 0x%08x\n",
			   readl(b + SENINF_CSI2_INT_STATUS));
		seq_printf(m, "  CSI2_DGB_SEL            = 0x%08x\n",
			   readl(b + SENINF_CSI2_DGB_SEL));
		seq_printf(m, "  CSI2_DBG_PORT           = 0x%08x\n",
			   readl(b + SENINF_CSI2_DBG_PORT));
		seq_printf(m, "  CSI2_SPARE0             = 0x%08x\n",
			   readl(b + SENINF_CSI2_SPARE0));
		seq_printf(m, "  CSI2_LNRC_FSM           = 0x%08x\n",
			   readl(b + SENINF_CSI2_LNRC_FSM));
		seq_printf(m, "  CSI2_LNRD_FSM           = 0x%08x\n",
			   readl(b + SENINF_CSI2_LNRD_FSM));
		seq_printf(m, "  CSI2_FRAME_LINE_NUM     = 0x%08x\n",
			   readl(b + SENINF_CSI2_FRAME_LINE_NUM));
		seq_printf(m, "  CSI2_HSRX_DBG           = 0x%08x\n",
			   readl(b + SENINF_CSI2_HSRX_DBG));
		seq_printf(m, "  CSI2_DI                 = 0x%08x\n",
			   readl(b + SENINF_CSI2_DI));
		seq_printf(m, "  CSI2_HS_TRAIL           = 0x%08x\n",
			   readl(b + SENINF_CSI2_HS_TRAIL));
		seq_printf(m, "  CSI2_DI_CTRL            = 0x%08x\n",
			   readl(b + SENINF_CSI2_DI_CTRL));
		seq_printf(m, "  CSI2_RESYNC_MERGE_CTL   = 0x%08x\n",
			   readl(b + SENINF_CSI2_RESYNC_MERGE_CTL));
		seq_printf(m, "  CSI2_INT_EN_EXT         = 0x%08x\n",
			   readl(b + SENINF_CSI2_INT_EN_EXT));
		seq_printf(m, "  CSI2_INT_STATUS_EXT     = 0x%08x\n",
			   readl(b + SENINF_CSI2_INT_STATUS_EXT));
		seq_printf(m, "  CSI2_MODE               = 0x%08x\n",
			   readl(b + SENINF_CSI2_MODE));
		seq_printf(m, "  CSI2_DPHY_SYNC          = 0x%08x\n",
			   readl(b + SENINF_CSI2_DPHY_SYNC));
		seq_printf(m, "  CSI2_DETECT_DBG2        = 0x%08x\n",
			   readl(b + SENINF_CSI2_DETECT_DBG2));
	}

	for (i = 0; i < priv->conf->nb_muxes; i++) {
		void __iomem *b = priv->muxes[i].base;

		seq_printf(m, "mux%u:\n", i);
		seq_printf(m, "  MUX_CTRL                = 0x%08x\n",
			   readl(b + SENINF_MUX_CTRL));
		seq_printf(m, "  MUX_INTEN               = 0x%08x\n",
			   readl(b + SENINF_MUX_INTEN));
		seq_printf(m, "  MUX_INTSTA              = 0x%08x\n",
			   readl(b + SENINF_MUX_INTSTA));
		seq_printf(m, "  MUX_SIZE                = 0x%08x\n",
			   readl(b + SENINF_MUX_SIZE));
		seq_printf(m, "  MUX_DEBUG_1             = 0x%08x\n",
			   readl(b + SENINF_MUX_DEBUG_1));
		seq_printf(m, "  MUX_DEBUG_2             = 0x%08x\n",
			   readl(b + SENINF_MUX_DEBUG_2));
		seq_printf(m, "  MUX_SPARE               = 0x%08x\n",
			   readl(b + SENINF_MUX_SPARE));
		seq_printf(m, "  MUX_CTRL_EXT            = 0x%08x\n",
			   readl(b + SENINF_MUX_CTRL_EXT));
	}

	pm_runtime_put(priv->dev);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(seninf_regs);

#ifdef CONFIG_PM
static int seninf_pm_suspend(struct device *dev)
{
	struct mtk_seninf *priv = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(priv->num_clks, priv->clks);

	return 0;
}

static int seninf_pm_resume(struct device *dev)
{
	struct mtk_seninf *priv = dev_get_drvdata(dev);
	int ret;

	ret = clk_bulk_prepare_enable(priv->num_clks, priv->clks);
	if (ret) {
		dev_err(dev, "failed to enable clocks: %d\n", ret);
		return ret;
	}

	mtk_seninf_csi2_setup_phy(priv);

	return 0;
}
#endif

static const struct dev_pm_ops runtime_pm_ops = {
	SET_RUNTIME_PM_OPS(seninf_pm_suspend, seninf_pm_resume, NULL)
	SET_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend,
				pm_runtime_force_resume)
};

static int seninf_probe(struct platform_device *pdev)
{
	static const char * const clk_names[] = { "camsys", "top_mux" };
	static const char * const phy_names[] = { "csi0", "csi1", "csi2" };
	struct device *dev = &pdev->dev;
	struct mtk_seninf *priv;
	unsigned int i;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->conf = device_get_match_data(dev);
	mutex_init(&priv->lock);

	dev_set_drvdata(dev, priv);
	priv->dev = dev;

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	priv->num_clks = ARRAY_SIZE(clk_names);
	priv->clks = devm_kcalloc(dev, priv->num_clks,
				  sizeof(*priv->clks), GFP_KERNEL);
	if (!priv->clks)
		return -ENOMEM;

	for (i = 0; i < priv->num_clks; ++i)
		priv->clks[i].id = clk_names[i];

	ret = devm_clk_bulk_get(dev, priv->num_clks, priv->clks);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get seninf clocks\n");

	priv->camtm_clk = devm_clk_get_optional(dev, "camtm");
	if (IS_ERR(priv->camtm_clk))
		return dev_err_probe(dev, PTR_ERR(priv->camtm_clk),
				     "Failed to get camtm clock\n");

	for (i = 0; i < ARRAY_SIZE(phy_names); ++i) {
		priv->phy[i] = devm_phy_optional_get(dev, phy_names[i]);
		if (IS_ERR(priv->phy[i]))
			return dev_err_probe(dev, PTR_ERR(priv->phy[i]),
					     "Failed to get %s phy\n",
					     phy_names[i]);
	}

	for (i = 0; i < priv->conf->nb_muxes; ++i) {
		struct mtk_seninf_mux *mux = &priv->muxes[i];

		mux->pad = priv->conf->nb_inputs + i;
		mux->mux_id = i;
		mux->base = priv->base + 0x1000 * i;
		mux->seninf = priv;
	}

	devm_pm_runtime_enable(dev);

	priv->dbg = debugfs_create_dir(dev_name(dev), NULL);
	debugfs_create_file("regs", 0400, priv->dbg, priv, &seninf_regs_fops);

	ret = mtk_seninf_v4l2_register(priv);
	if (ret)
		debugfs_remove_recursive(priv->dbg);
	return ret;
}

static void seninf_remove(struct platform_device *pdev)
{
	struct mtk_seninf *priv = dev_get_drvdata(&pdev->dev);

	debugfs_remove_recursive(priv->dbg);
	media_device_unregister(&priv->media_dev);
	media_device_cleanup(&priv->media_dev);
	v4l2_async_nf_unregister(&priv->notifier);
	v4l2_async_nf_cleanup(&priv->notifier);
	seninf_channels_cleanup(priv);
	v4l2_device_unregister(&priv->v4l2_dev);
}

static const struct mtk_seninf_conf seninf_8365_conf = {
	.model = "mtk-camsys-3.0",
	.nb_inputs = 4,
	.nb_muxes = 6,
	.nb_outputs = 4,
	.two_pixel_mode = true,
	.set_ck_sel_2 = true,
	.cam_mux_8365 = true,
	.csi2_spare0_hq = true,
	.hs_trail = 0x8,
	.port_to_seninf_id = port_to_seninf_id_mt8183,
};

/* MT8183: outputs are DT ports 4..7 -> CAMSV1..4, 1:1 with MUX0..3. */
static const struct mtk_seninf_conf seninf_8183_conf = {
	.model = "mtk-camsys-mt8183",
	.nb_inputs = 4,
	.nb_muxes = 8,
	.nb_outputs = 4,
	.init_top_ctrl = true,
	.csi2_spare0_hq = true,
	.hs_trail = 0x8,
	.port_to_seninf_id = port_to_seninf_id_mt8183,
};

/* MT6768: 4 active DT inputs (CSI0/1/2), 4 MUX, CSI2 lands on SENINF5. */
static const struct mtk_seninf_conf seninf_6768_conf = {
	.model = "mtk-camsys-mt6768",
	.nb_inputs = 4,
	.nb_muxes = 4,
	.nb_outputs = 4,
	.two_pixel_mode = true,
	.set_ck_sel_2 = true,
	.init_top_ctrl = true,
	.csi2_spare0_hq = false,
	.hs_trail = 0x1b,
	.port_to_seninf_id = port_to_seninf_id_mt8183,
};

static const struct of_device_id mtk_seninf_of_match[] = {
	{ .compatible = "mediatek,mt8365-seninf", .data = &seninf_8365_conf },
	{ .compatible = "mediatek,mt8183-seninf", .data = &seninf_8183_conf },
	{ .compatible = "mediatek,mt6768-seninf", .data = &seninf_6768_conf },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, mtk_seninf_of_match);

static struct platform_driver seninf_pdrv = {
	.driver	= {
		.name = "mtk-seninf",
		.pm = &runtime_pm_ops,
		.of_match_table = mtk_seninf_of_match,
	},
	.probe	= seninf_probe,
	.remove	= seninf_remove,
};

module_platform_driver(seninf_pdrv);

MODULE_DESCRIPTION("MTK sensor interface driver");
MODULE_AUTHOR("Louis Kuo <louis.kuo@mediatek.com>");
MODULE_LICENSE("GPL");
