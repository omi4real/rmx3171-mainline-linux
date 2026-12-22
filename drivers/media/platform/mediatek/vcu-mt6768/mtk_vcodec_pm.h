/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_VCODEC_PM_H_
#define _MTK_VCODEC_PM_H_

#include <linux/clk.h>
#include <linux/device.h>

#define MTK_PLATFORM_STR	"platform:mt6768"

enum mtk_dec_dtsi_reg_idx {
	VDEC_VLD = 0,
	VDEC_MISC = 1,
	NUM_MAX_VDEC_REG_BASE,
};

struct mtk_vcodec_dev;

struct mtk_vcodec_pm {
	struct device *dev;
	struct device *larbvdec;
	struct mtk_vcodec_dev *mtkdev;
	struct clk_bulk_data *clks;
	int num_clks;
	atomic_t pwr_refcnt;
};

#endif /* _MTK_VCODEC_PM_H_ */
