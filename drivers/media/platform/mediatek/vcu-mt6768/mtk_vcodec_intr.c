// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2016 MediaTek Inc.
 * Adapted for mainline Linux 7.4 on MT6768/MT6769Z:
 * - Reads vdecsys active status via syscon regmap (fast_io, hardirq-safe).
 * - Guards NULL ctx in hardirq handler and requests IRQ with IRQF_NO_AUTOEN.
 * - Captures optional debugfs MMIO snapshots for clean-room Path A RE.
 */

#include <linux/atomic.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/string.h>
#include <linux/wait.h>

#include "mtk_vcodec_dec_pm.h"
#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_intr.h"
#include "mtk_vcodec_util.h"

void mtk_vdec_mmio_snapshot(struct mtk_vcodec_dev *dev, const char *tag)
{
	struct vdec_mmio_snapshot *snap;
	u32 off, val, cnt = 0;

	if (!dev || !READ_ONCE(dev->mmio_trace_en) || !dev->mmio_trace_buf)
		return;
	if (atomic_read(&dev->pm.pwr_refcnt) <= 0)
		return;
	if (!dev->dec_reg_base[VDEC_VLD] || !dev->dec_reg_base[VDEC_MISC])
		return;

	mutex_lock(&dev->mmio_trace_lock);
	snap = &dev->mmio_trace_buf[dev->mmio_trace_idx % VDEC_MMIO_TRACE_SLOTS];
	snap->ts_ns = ktime_get_ns();
	strscpy(snap->tag, tag ?: "snap", sizeof(snap->tag));

	if (dev->vdecsys) {
		unsigned int v0 = 0, v8 = 0, v18 = 0;

		regmap_read(dev->vdecsys, 0x0, &v0);
		regmap_read(dev->vdecsys, 0x8, &v8);
		regmap_read(dev->vdecsys, 0x18, &v18);
		if (cnt < VDEC_MMIO_TRACE_REGS_MAX) {
			snap->regs[cnt].off = 0x6000U;
			snap->regs[cnt].val = v0;
			cnt++;
		}
		if (cnt < VDEC_MMIO_TRACE_REGS_MAX) {
			snap->regs[cnt].off = 0x6008U;
			snap->regs[cnt].val = v8;
			cnt++;
		}
		if (cnt < VDEC_MMIO_TRACE_REGS_MAX) {
			snap->regs[cnt].off = 0x6018U;
			snap->regs[cnt].val = v18;
			cnt++;
		}
	}
	if (cnt < VDEC_MMIO_TRACE_REGS_MAX) {
		snap->regs[cnt].off = 0x50ccU;
		snap->regs[cnt].val = readl_relaxed(dev->dec_reg_base[VDEC_MISC] + 0xcc);
		cnt++;
	}
	if (dev->dbg_larb1 && cnt < VDEC_MMIO_TRACE_REGS_MAX) {
		snap->regs[cnt].off = 0x7000U;
		snap->regs[cnt].val = readl_relaxed(dev->dbg_larb1 + 0x0);
		cnt++;
	}

	for (off = 0; off < 0x1000 && cnt < VDEC_MMIO_TRACE_REGS_MAX; off += 4) {
		val = readl(dev->dec_reg_base[VDEC_VLD] + off);
		if (val) {
			snap->regs[cnt].off = off;
			snap->regs[cnt].val = val;
			cnt++;
		}
	}
	for (off = 0; off < 0x400 && cnt < VDEC_MMIO_TRACE_REGS_MAX; off += 4) {
		val = readl(dev->dec_reg_base[VDEC_MISC] + off);
		if (val) {
			snap->regs[cnt].off = 0x5000U + off;
			snap->regs[cnt].val = val;
			cnt++;
		}
	}

	snap->count = cnt;
	dev->mmio_trace_idx++;
	if (dev->mmio_trace_count < VDEC_MMIO_TRACE_SLOTS)
		dev->mmio_trace_count++;
	mutex_unlock(&dev->mmio_trace_lock);
}

int mtk_vcodec_wait_for_done_ctx(struct mtk_vcodec_ctx *ctx, int core_id,
				 int command, unsigned int timeout_ms)
{
	int status = 0;
	long timeout_jiff, ret;

	(void)core_id;
	timeout_jiff = msecs_to_jiffies(timeout_ms);
	ret = wait_event_interruptible_timeout(ctx->queue[0],
						 ctx->int_cond[0],
						 timeout_jiff);
	if (!ret) {
		status = -1;
		mtk_v4l2_err("[%d] cmd=%d wait timeout=%ums (cond=%d type=%d)",
			     ctx->id, command, timeout_ms,
			     ctx->int_cond[0], ctx->int_type);
	} else if (ret == -ERESTARTSYS) {
		status = -1;
		mtk_v4l2_err("[%d] cmd=%d interrupted by signal",
			     ctx->id, command);
	}

	ctx->int_cond[0] = 0;
	ctx->int_type = 0;
	return status;
}

irqreturn_t mtk_vcodec_dec_irq_handler(int irq, void *priv)
{
	struct mtk_vcodec_dev *dev = priv;
	struct mtk_vcodec_ctx *ctx;
	unsigned int dec_done_status;
	void __iomem *vdec_misc_addr;

	ctx = mtk_vcodec_get_curr_ctx(dev, MTK_VDEC_CORE);
	if (!ctx)
		return IRQ_HANDLED;

	if (atomic_read(&dev->pm.pwr_refcnt) <= 0)
		return IRQ_HANDLED;

	vdec_misc_addr = dev->dec_reg_base[VDEC_MISC] + MTK_VDEC_IRQ_CFG_REG;
	dec_done_status = readl(vdec_misc_addr);
	ctx->irq_status = dec_done_status;
	if ((dec_done_status & MTK_VDEC_IRQ_STATUS_DEC_SUCCESS) !=
	    MTK_VDEC_IRQ_STATUS_DEC_SUCCESS) {
		unsigned int vdecsys0 = 0, vdecsys8 = 0;
		u32 misc04, vld_e8;
		int cnt;

		if (dev->vdecsys) {
			regmap_read(dev->vdecsys, 0x0, &vdecsys0);
			regmap_read(dev->vdecsys, 0x8, &vdecsys8);
		}
		misc04 = readl(dev->dec_reg_base[VDEC_MISC] + 0x04);
		vld_e8 = readl(dev->dec_reg_base[VDEC_VLD] + 0xe8);
		cnt = atomic_inc_return(&dev->unexpected_irq_cnt);
		if (cnt == 1)
			mtk_vdec_dump_hw_state(dev, "unexp_irq1");
		pr_warn_ratelimited("mtk-vcodec-dec: unexpected IRQ #%d vdecsys[0]=0x%08x vdecsys[8]=0x%08x misc[0xa4]=0x%08x misc[0x04]=0x%08x vld[0xe8]=0x%08x\n",
				    cnt, vdecsys0, vdecsys8, dec_done_status,
				    misc04, vld_e8);
		if (cnt == 16) {
			WRITE_ONCE(dev->irq_storm_disabled, true);
			disable_irq_nosync(irq);
			pr_err("mtk-vcodec-dec: storm fuse tripped after %d unexpected IRQs, disabled irq %d\n",
			       cnt, irq);
		}
		return IRQ_HANDLED;
	}

	atomic_set(&dev->unexpected_irq_cnt, 0);

	/* Clear interrupt */
	writel(readl(vdec_misc_addr) | MTK_VDEC_IRQ_CFG, vdec_misc_addr);
	writel(readl(vdec_misc_addr) & ~MTK_VDEC_IRQ_CLR, vdec_misc_addr);

	ctx->int_cond[0] = 1;
	wake_up_interruptible(&ctx->queue[0]);

	mtk_v4l2_debug(4, "wake ctx %d dec_done_status=0x%x",
		       ctx->id, dec_done_status);
	return IRQ_HANDLED;
}

int mtk_vcodec_dec_irq_setup(struct platform_device *pdev,
			     struct mtk_vcodec_dev *dev)
{
	int irq, ret;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	dev->dec_irq[MTK_VDEC_CORE] = irq;
	ret = devm_request_irq(&pdev->dev, irq, mtk_vcodec_dec_irq_handler,
			       IRQF_NO_AUTOEN, pdev->name, dev);
	if (ret) {
		dev_err(&pdev->dev, "failed to request dec irq %d: %d\n",
			irq, ret);
		return ret;
	}
	return 0;
}
