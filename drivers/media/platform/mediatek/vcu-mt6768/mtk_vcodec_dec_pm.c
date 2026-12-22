// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2016 MediaTek Inc.
 * Adapted for mainline Linux 7.4 on MT6768/MT6769Z:
 * - Uses clk_bulk + runtime PM (no legacy MT_SCP_SYS_* clocks or DVFS/EMI BW).
 */

#include <linux/atomic.h>
#include <linux/clk.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#include "mtk_vcodec_dec_pm.h"
#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_util.h"

static const char *const vdec_clk_names[] = {
	"vdec",
	"larb1",
};

void mtk_dec_init_ctx_pm(struct mtk_vcodec_ctx *ctx)
{
	ctx->input_driven = 0;
	/*
	 * Stock MT6768 vpud 0.2.14 (libvpud_vcodec.so) leaves the eVideoLockHW
	 * callback NULL and never sends VCU_IPIMSG_DEC_LOCK_CORE/UNLOCK_CORE,
	 * so the kernel must power, clock, and IRQ-prepare VDEC in vdec_drv_if.
	 */
	ctx->user_lock_hw = 0;
}

int mtk_vcodec_init_dec_pm(struct mtk_vcodec_dev *mtkdev)
{
	struct platform_device *pdev = mtkdev->plat_dev;
	struct device_node *larb_node;
	struct platform_device *larb_pdev;
	struct mtk_vcodec_pm *pm = &mtkdev->pm;
	unsigned int i;
	int ret;

	pm->mtkdev = mtkdev;
	pm->dev = &pdev->dev;
	atomic_set(&pm->pwr_refcnt, 0);

	larb_node = of_parse_phandle(pdev->dev.of_node, "mediatek,larb", 0);
	if (!larb_node) {
		dev_err(&pdev->dev, "missing mediatek,larb phandle\n");
		return -ENODEV;
	}
	larb_pdev = of_find_device_by_node(larb_node);
	of_node_put(larb_node);
	if (!larb_pdev) {
		dev_info(&pdev->dev, "deferring until larb1 is ready\n");
		return -EPROBE_DEFER;
	}
	pm->larbvdec = &larb_pdev->dev;

	pm->num_clks = ARRAY_SIZE(vdec_clk_names);
	pm->clks = devm_kcalloc(&pdev->dev, pm->num_clks, sizeof(*pm->clks),
				GFP_KERNEL);
	if (!pm->clks) {
		put_device(pm->larbvdec);
		pm->larbvdec = NULL;
		return -ENOMEM;
	}

	for (i = 0; i < pm->num_clks; i++)
		pm->clks[i].id = vdec_clk_names[i];

	ret = devm_clk_bulk_get(&pdev->dev, pm->num_clks, pm->clks);
	if (ret) {
		dev_err(&pdev->dev, "failed to get vdec clocks: %d\n", ret);
		put_device(pm->larbvdec);
		pm->larbvdec = NULL;
		return ret;
	}

	return 0;
}

void mtk_vcodec_release_dec_pm(struct mtk_vcodec_dev *mtkdev)
{
	struct mtk_vcodec_pm *pm = &mtkdev->pm;

	if (pm->larbvdec) {
		put_device(pm->larbvdec);
		pm->larbvdec = NULL;
	}
}

int mtk_vcodec_dec_clock_on(struct mtk_vcodec_pm *pm, int hw_id)
{
	int ret;

	(void)hw_id;
	ret = pm_runtime_resume_and_get(pm->dev);
	if (ret < 0) {
		dev_err(pm->dev, "pm_runtime_resume_and_get failed: %d\n", ret);
		return ret;
	}

	if (pm->larbvdec && pm_runtime_enabled(pm->larbvdec)) {
		ret = pm_runtime_resume_and_get(pm->larbvdec);
		if (ret < 0) {
			dev_err(pm->dev, "larb1 pm_runtime get failed: %d\n", ret);
			pm_runtime_put_sync(pm->dev);
			return ret;
		}
	}

	ret = clk_bulk_prepare_enable(pm->num_clks, pm->clks);
	if (ret) {
		dev_err(pm->dev, "clk_bulk_prepare_enable failed: %d\n", ret);
		if (pm->larbvdec && pm_runtime_enabled(pm->larbvdec))
			pm_runtime_put_sync(pm->larbvdec);
		pm_runtime_put_sync(pm->dev);
		return ret;
	}

	/*
	 * Ensure VDEC_CG_CON bit 4 (MTK_VDEC_HW_ACTIVE) and bit 8 are clear.
	 * Setting bit 4 causes stock libvcodec_utility.so:eHalCmdProc to think
	 * VDEC HW is stuck active and trigger VDEC HW break + SWRST. Clearing
	 * here also handles hot-loading on DTBs whose VDEC PD lists all 4 clks.
	 */
	if (pm->mtkdev && pm->mtkdev->vdecsys)
		regmap_write(pm->mtkdev->vdecsys, 0x4, BIT(4) | BIT(8));

	atomic_inc(&pm->pwr_refcnt);
	return 0;
}

void mtk_vcodec_dec_clock_off(struct mtk_vcodec_pm *pm, int hw_id)
{
	(void)hw_id;
	if (atomic_read(&pm->pwr_refcnt) <= 0)
		return;

	atomic_dec(&pm->pwr_refcnt);
	clk_bulk_disable_unprepare(pm->num_clks, pm->clks);
	if (pm->larbvdec && pm_runtime_enabled(pm->larbvdec))
		pm_runtime_put_sync(pm->larbvdec);
	pm_runtime_put_sync(pm->dev);
}
