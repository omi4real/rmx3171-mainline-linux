// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2016 MediaTek Inc.
 * Adapted for mainline Linux 7.4 on MT6768/MT6769Z:
 * - Uses clk_bulk + runtime PM (no legacy MT_SCP_SYS_* clocks or DVFS/EMI BW).
 */

#include <linux/atomic.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#include "mtk_vcodec_dec_pm.h"
#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_util.h"

static bool vdec_larb1_init = true;
module_param(vdec_larb1_init, bool, 0644);

static bool vdec_smi_comm_init;
module_param(vdec_smi_comm_init, bool, 0644);

static bool logged_raw_larb1;

void mtk_vdec_apply_larb1_conf(struct mtk_vcodec_dev *dev)
{
	static const u32 ostd[9] = { 9, 9, 1, 1, 1, 1, 1, 1, 6 };
	unsigned int i;

	if (!dev)
		return;

	if (!logged_raw_larb1 && dev->dbg_larb1) {
		logged_raw_larb1 = true;
		pr_info("mtk-vcodec-dec: [probe_raw_larb1] stat=0x%08x thrt=0x%08x sw=0x%08x ostd0=0x%08x ostd2=0x%08x ostd8=0x%08x nsec0=0x%08x nsec2=0x%08x nsec8=0x%08x\n",
			readl_relaxed(dev->dbg_larb1 + 0x0),
			readl_relaxed(dev->dbg_larb1 + 0x24),
			readl_relaxed(dev->dbg_larb1 + 0x40),
			readl_relaxed(dev->dbg_larb1 + 0x200),
			readl_relaxed(dev->dbg_larb1 + 0x208),
			readl_relaxed(dev->dbg_larb1 + 0x220),
			readl_relaxed(dev->dbg_larb1 + 0x380),
			readl_relaxed(dev->dbg_larb1 + 0x388),
			readl_relaxed(dev->dbg_larb1 + 0x3a0));
	}

	if (vdec_larb1_init && dev->dbg_larb1) {
		writel_relaxed(0x300223, dev->dbg_larb1 + 0x24);
		writel_relaxed(0x1, dev->dbg_larb1 + 0x40);
		for (i = 0; i < ARRAY_SIZE(ostd); i++)
			writel_relaxed(ostd[i],
				       dev->dbg_larb1 + 0x200 + i * 4);
		(void)readl_relaxed(dev->dbg_larb1 + 0x40);
	}

	if (vdec_smi_comm_init && dev->dbg_smi) {
		writel_relaxed(0xb, dev->dbg_smi + 0x100);
		writel_relaxed(0x4fd, dev->dbg_smi + 0x300);
		writel_relaxed(0x1, dev->dbg_smi + 0x444);
		(void)readl_relaxed(dev->dbg_smi + 0x444);
	}
}

void mtk_vdec_dump_hw_state(struct mtk_vcodec_dev *dev, const char *tag)
{
	unsigned int v0 = 0, v8 = 0, v18 = 0;
	u32 vld84 = 0, vldb4 = 0, vldb8 = 0, vlde8 = 0, vldf4 = 0;
	u32 misc0 = 0, misc04 = 0, misca4 = 0, misccc = 0;
	u32 l_stat = 0, l_thrt = 0, l_sw = 0;
	u32 l_ostd0 = 0, l_ostd2 = 0, l_ostd8 = 0;
	u32 l_nsec0 = 0, l_nsec2 = 0, l_nsec8 = 0;
	u32 spm180 = 0, spm370 = 0, infra250 = 0, mm100 = 0;
	u32 smi100 = 0, smi220 = 0, smi300 = 0, smi3c0 = 0, smi444 = 0;

	if (!dev)
		return;

	if (dev->vdecsys) {
		regmap_read(dev->vdecsys, 0x0, &v0);
		regmap_read(dev->vdecsys, 0x8, &v8);
		regmap_read(dev->vdecsys, 0x18, &v18);
	}
	if (dev->dec_reg_base[VDEC_VLD]) {
		vld84 = readl_relaxed(dev->dec_reg_base[VDEC_VLD] + 0x84);
		vldb4 = readl_relaxed(dev->dec_reg_base[VDEC_VLD] + 0xb4);
		vldb8 = readl_relaxed(dev->dec_reg_base[VDEC_VLD] + 0xb8);
		vlde8 = readl_relaxed(dev->dec_reg_base[VDEC_VLD] + 0xe8);
		vldf4 = readl_relaxed(dev->dec_reg_base[VDEC_VLD] + 0xf4);
	}
	if (dev->dec_reg_base[VDEC_MISC]) {
		misc0 = readl_relaxed(dev->dec_reg_base[VDEC_MISC] + 0x00);
		misc04 = readl_relaxed(dev->dec_reg_base[VDEC_MISC] + 0x04);
		misca4 = readl_relaxed(dev->dec_reg_base[VDEC_MISC] + 0xa4);
		misccc = readl_relaxed(dev->dec_reg_base[VDEC_MISC] + 0xcc);
	}
	if (dev->dbg_larb1) {
		l_stat = readl_relaxed(dev->dbg_larb1 + 0x0);
		l_thrt = readl_relaxed(dev->dbg_larb1 + 0x24);
		l_sw = readl_relaxed(dev->dbg_larb1 + 0x40);
		l_ostd0 = readl_relaxed(dev->dbg_larb1 + 0x200);
		l_ostd2 = readl_relaxed(dev->dbg_larb1 + 0x208);
		l_ostd8 = readl_relaxed(dev->dbg_larb1 + 0x220);
		l_nsec0 = readl_relaxed(dev->dbg_larb1 + 0x380);
		l_nsec2 = readl_relaxed(dev->dbg_larb1 + 0x388);
		l_nsec8 = readl_relaxed(dev->dbg_larb1 + 0x3a0);
	}
	if (dev->dbg_spm) {
		spm180 = readl_relaxed(dev->dbg_spm + 0x180);
		spm370 = readl_relaxed(dev->dbg_spm + 0x370);
	}
	if (dev->dbg_infra)
		infra250 = readl_relaxed(dev->dbg_infra + 0x250);
	if (dev->dbg_smi) {
		smi100 = readl_relaxed(dev->dbg_smi + 0x100);
		smi220 = readl_relaxed(dev->dbg_smi + 0x220);
		smi300 = readl_relaxed(dev->dbg_smi + 0x300);
		smi3c0 = readl_relaxed(dev->dbg_smi + 0x3c0);
		smi444 = readl_relaxed(dev->dbg_smi + 0x444);
	}
	if (dev->dbg_mmsys)
		mm100 = readl_relaxed(dev->dbg_mmsys + 0x100);

	pr_info("mtk-vcodec-dec: [%s] sys=%08x/%08x/%08x vld=%08x/%08x/%08x/%08x/%08x misc=%08x/%08x/%08x/%08x\n",
		tag ?: "hw", v0, v8, v18, vld84, vldb4, vldb8, vlde8, vldf4,
		misc0, misc04, misca4, misccc);
	pr_info("mtk-vcodec-dec: [%s] larb1 stat=%08x thrt=%08x sw=%08x ostd=%x/%x/%x nsec=%08x/%08x/%08x spm=%08x/%08x inf=%08x smi=%08x/%08x/%08x/%08x/%08x mm=%08x\n",
		tag ?: "hw", l_stat, l_thrt, l_sw, l_ostd0, l_ostd2, l_ostd8,
		l_nsec0, l_nsec2, l_nsec8, spm180, spm370, infra250,
		smi100, smi220, smi300, smi3c0, smi444, mm100);
}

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

	if (pm->mtkdev)
		mtk_vdec_apply_larb1_conf(pm->mtkdev);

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
