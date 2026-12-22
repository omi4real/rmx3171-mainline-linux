// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2016 MediaTek Inc.
 * MediaTek MT6768/MT6769Z V4L2 Video Decoder driver for mainline Linux 7.4.
 *
 * Uses syscon regmap for vdecsys@16000000, ioremap for vld/misc, runtime PM
 * for MT6768_POWER_DOMAIN_VDEC (powers off to off-0 when idle), Slice 1 HW-ID
 * probe on load, and debugfs MMIO snapshots for Path A reverse-engineering.
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "mtk_vcodec_dec.h"
#include "mtk_vcodec_dec_pm.h"
#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_intr.h"
#include "mtk_vcodec_util.h"
#include "mtk_vcu.h"

module_param(mtk_v4l2_dbg_level, int, 0644);
module_param(mtk_vcodec_dbg, bool, 0644);
module_param(mtk_vcodec_perf, bool, 0644);

static int mmio_dump_show(struct seq_file *s, void *unused)
{
	struct mtk_vcodec_dev *dev = s->private;
	u32 i, j, start;

	if (!dev->mmio_trace_buf)
		return 0;

	mutex_lock(&dev->mmio_trace_lock);
	start = (dev->mmio_trace_count == VDEC_MMIO_TRACE_SLOTS) ?
		(dev->mmio_trace_idx % VDEC_MMIO_TRACE_SLOTS) : 0;
	for (i = 0; i < dev->mmio_trace_count; i++) {
		struct vdec_mmio_snapshot *snap =
			&dev->mmio_trace_buf[(start + i) % VDEC_MMIO_TRACE_SLOTS];

		seq_printf(s, "=== slot %u ts=%llu tag=%s regs=%u ===\n",
			   i, (unsigned long long)snap->ts_ns, snap->tag,
			   snap->count);
		for (j = 0; j < snap->count; j++)
			seq_printf(s, "  +0x%04x = 0x%08x\n",
				   snap->regs[j].off, snap->regs[j].val);
	}
	mutex_unlock(&dev->mmio_trace_lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mmio_dump);

static int fops_vcodec_open(struct file *file)
{
	struct mtk_vcodec_dev *dev = video_drvdata(file);
	struct mtk_vcodec_ctx *ctx;
	struct mtk_video_dec_buf *flush_buf;
	struct vb2_queue *src_vq;
	unsigned int i;
	int ret;

	/* Fail fast before get_supported_format() if vpud is not running yet */
	if (!vcu_is_running(dev->vcu_plat_dev))
		return -EAGAIN;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	flush_buf = kzalloc(sizeof(*flush_buf), GFP_KERNEL);
	if (!flush_buf) {
		kfree(ctx);
		return -ENOMEM;
	}

	mutex_lock(&dev->dev_mutex);
	ctx->dec_flush_buf = flush_buf;
	ctx->id = dev->id_counter++;
	ctx->dev = dev;
	ctx->type = MTK_INST_DECODER;
	INIT_LIST_HEAD(&ctx->list);
	for (i = 0; i < MTK_VDEC_HW_NUM; i++)
		init_waitqueue_head(&ctx->queue[i]);
	mutex_init(&ctx->buf_lock);
	mutex_init(&ctx->worker_lock);

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	v4l2_fh_add(&ctx->fh, file);

	ret = mtk_vcodec_dec_ctrls_setup(ctx);
	if (ret)
		goto err_ctrls;

	ctx->m2m_ctx = v4l2_m2m_ctx_init(dev->m2m_dev_dec, ctx,
					 &mtk_vcodec_dec_queue_init);
	if (IS_ERR(ctx->m2m_ctx)) {
		ret = PTR_ERR(ctx->m2m_ctx);
		goto err_m2m;
	}

	src_vq = v4l2_m2m_get_vq(ctx->m2m_ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	ctx->dec_flush_buf->vb.vb2_buf.vb2_queue = src_vq;
	mtk_vcodec_dec_set_default_params(ctx);

	if (v4l2_fh_is_singular(&ctx->fh)) {
		ret = vcu_load_firmware(dev->vcu_plat_dev);
		if (ret < 0)
			goto err_fw;
		if (vcu_compare_version(dev->vcu_plat_dev,
					MTK_VCU_FW_VERSION) != 0) {
			mtk_v4l2_err("unexpected vpud version (expected %s)",
				     MTK_VCU_FW_VERSION);
			ret = -EPERM;
			goto err_fw;
		}
		dev->dec_capability = vcu_get_vdec_hw_capa(dev->vcu_plat_dev);
	}

	list_add(&ctx->list, &dev->ctx_list);
	dev->dec_cnt++;
	mutex_unlock(&dev->dev_mutex);
	return 0;

err_fw:
	v4l2_m2m_ctx_release(ctx->m2m_ctx);
err_m2m:
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
err_ctrls:
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(flush_buf);
	kfree(ctx);
	mutex_unlock(&dev->dev_mutex);
	return ret;
}

static int fops_vcodec_release(struct file *file)
{
	struct mtk_vcodec_dev *dev = video_drvdata(file);
	struct mtk_vcodec_ctx *ctx = file_to_ctx(file);

	mutex_lock(&dev->dev_mutex);
	mtk_vcodec_dec_empty_queues(file, ctx);
	mutex_lock(&ctx->worker_lock);
	v4l2_m2m_ctx_release(ctx->m2m_ctx);
	mutex_unlock(&ctx->worker_lock);
	mtk_vcodec_dec_release(ctx);

	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	list_del_init(&ctx->list);
	kfree(ctx->dec_flush_buf);
	kfree(ctx);
	if (dev->dec_cnt > 0)
		dev->dec_cnt--;
	mutex_unlock(&dev->dev_mutex);
	return 0;
}

static const struct v4l2_file_operations mtk_vcodec_fops = {
	.owner = THIS_MODULE,
	.open = fops_vcodec_open,
	.release = fops_vcodec_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static int mtk_vcodec_dec_suspend(struct device *pDev)
{
	struct mtk_vcodec_dev *dev = dev_get_drvdata(pDev);

	if (down_trylock(&dev->dec_sem[MTK_VDEC_CORE])) {
		dev_info(pDev, "suspend busy (vdec active)\n");
		return -EBUSY;
	}
	up(&dev->dec_sem[MTK_VDEC_CORE]);
	return 0;
}

static int mtk_vcodec_dec_resume(struct device *pDev)
{
	return 0;
}

static int mtk_vcodec_dec_suspend_notifier(struct notifier_block *nb,
					   unsigned long action, void *data)
{
	struct mtk_vcodec_dev *dev =
		container_of(nb, struct mtk_vcodec_dev, pm_notifier);

	if (action == PM_SUSPEND_PREPARE)
		dev->is_codec_suspending = true;
	else if (action == PM_POST_SUSPEND)
		dev->is_codec_suspending = false;
	return NOTIFY_DONE;
}

static void mtk_vdec_slice1_hwid_probe(struct mtk_vcodec_dev *dev)
{
	unsigned int vdecsys0 = 0, vdecsys8 = 0;
	u32 vld0, vld84, vlde8, misc0, misc04, misc04_rb, misca4, misccc;
	int ret;

	ret = mtk_vcodec_dec_clock_on(&dev->pm, MTK_VDEC_CORE);
	if (ret) {
		dev_err(&dev->plat_dev->dev,
			"Slice 1 HW probe power-on failed: %d\n", ret);
		return;
	}

	mtk_vdec_dump_hw_state(dev, "probe_after_clkon");
	if (dev->vdecsys) {
		regmap_write(dev->vdecsys, 0x18, 1);
		mtk_vdec_dump_hw_state(dev, "probe_dcm1");
		regmap_write(dev->vdecsys, 0x18, 0);
		mtk_vdec_dump_hw_state(dev, "probe_dcm0");
	}

	if (dev->vdecsys) {
		regmap_read(dev->vdecsys, 0x0, &vdecsys0);
		regmap_read(dev->vdecsys, 0x8, &vdecsys8);
	}
	vld0 = readl(dev->dec_reg_base[VDEC_VLD] + 0x0);
	vld84 = readl(dev->dec_reg_base[VDEC_VLD] + 0x84);
	vlde8 = readl(dev->dec_reg_base[VDEC_VLD] + 0xe8);
	misc0 = readl(dev->dec_reg_base[VDEC_MISC] + 0x0);
	misc04 = readl(dev->dec_reg_base[VDEC_MISC] + 0x04);
	writel(0x10, dev->dec_reg_base[VDEC_MISC] + 0x04);
	misc04_rb = readl(dev->dec_reg_base[VDEC_MISC] + 0x04);
	writel(misc04, dev->dec_reg_base[VDEC_MISC] + 0x04);
	misca4 = readl(dev->dec_reg_base[VDEC_MISC] + 0xA4);
	misccc = readl(dev->dec_reg_base[VDEC_MISC] + 0xCC);

	dev_info(&dev->plat_dev->dev,
		 "VDEC HW probe OK: vdecsys[0]=0x%08x vdecsys[8]=0x%08x vld[0]=0x%08x vld[0x84]=0x%08x vld[0xe8]=0x%08x misc[0]=0x%08x misc[0x04]=0x%08x rb=0x%08x misc[0xa4]=0x%08x misc[0xcc]=0x%08x\n",
		 vdecsys0, vdecsys8, vld0, vld84, vlde8,
		 misc0, misc04, misc04_rb, misca4, misccc);

	mtk_vcodec_dec_clock_off(&dev->pm, MTK_VDEC_CORE);
}

static int mtk_vcodec_dec_probe(struct platform_device *pdev)
{
	struct mtk_vcodec_dev *dev;
	struct video_device *vfd_dec;
	unsigned int i;
	int ret;

	dev = devm_kzalloc(&pdev->dev, sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;

	INIT_LIST_HEAD(&dev->ctx_list);
	dev->plat_dev = pdev;

	dev->vcu_plat_dev = vcu_get_plat_device(pdev);
	if (!dev->vcu_plat_dev)
		return -EPROBE_DEFER;

	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	dev->io_domain = iommu_get_domain_for_dev(&pdev->dev);
	if (!dev->io_domain) {
		dev_info(&pdev->dev, "deferring until mtk-iommu domain ready\n");
		return -EPROBE_DEFER;
	}

	ret = mtk_vcodec_init_dec_pm(dev);
	if (ret)
		return ret;

	dev->vdecsys = syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
						       "mediatek,vdecsys");
	if (IS_ERR(dev->vdecsys)) {
		ret = PTR_ERR(dev->vdecsys);
		dev_err(&pdev->dev, "failed to get mediatek,vdecsys: %d\n", ret);
		goto err_pm;
	}

	dev->dec_reg_base[VDEC_VLD] =
		devm_platform_ioremap_resource_byname(pdev, "vld");
	if (IS_ERR(dev->dec_reg_base[VDEC_VLD])) {
		ret = PTR_ERR(dev->dec_reg_base[VDEC_VLD]);
		goto err_pm;
	}

	dev->dec_reg_base[VDEC_MISC] =
		devm_platform_ioremap_resource_byname(pdev, "misc");
	if (IS_ERR(dev->dec_reg_base[VDEC_MISC])) {
		ret = PTR_ERR(dev->dec_reg_base[VDEC_MISC]);
		goto err_pm;
	}

	ret = mtk_vcodec_dec_irq_setup(pdev, dev);
	if (ret)
		goto err_pm;

	ret = devm_pm_runtime_enable(&pdev->dev);
	if (ret)
		goto err_pm;

	for (i = 0; i < MTK_VDEC_HW_NUM; i++)
		sema_init(&dev->dec_sem[i], 1);
	mutex_init(&dev->dev_mutex);
	mutex_init(&dev->mmio_trace_lock);
	spin_lock_init(&dev->irqlock);

	dev->dbg_larb1 = devm_ioremap(&pdev->dev, 0x16010000, 0x1000);
	dev->dbg_spm = devm_ioremap(&pdev->dev, 0x10006000, 0x1000);
	dev->dbg_infra = devm_ioremap(&pdev->dev, 0x10001000, 0x1000);
	dev->dbg_smi = devm_ioremap(&pdev->dev, 0x14002000, 0x1000);
	dev->dbg_mmsys = devm_ioremap(&pdev->dev, 0x14000000, 0x1000);

	/* Slice 1 HW-ID smoke check, immediately releasing PD back to off-0 */
	mtk_vdec_slice1_hwid_probe(dev);

	strscpy(dev->v4l2_dev.name, "[MTK_V4L2_VDEC]", sizeof(dev->v4l2_dev.name));
	ret = v4l2_device_register(&pdev->dev, &dev->v4l2_dev);
	if (ret)
		goto err_pm;

	vfd_dec = video_device_alloc();
	if (!vfd_dec) {
		ret = -ENOMEM;
		goto err_v4l2;
	}
	vfd_dec->fops = &mtk_vcodec_fops;
	vfd_dec->ioctl_ops = &mtk_vdec_ioctl_ops;
	vfd_dec->release = video_device_release;
	vfd_dec->lock = &dev->dev_mutex;
	vfd_dec->v4l2_dev = &dev->v4l2_dev;
	vfd_dec->vfl_dir = VFL_DIR_M2M;
	vfd_dec->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	strscpy(vfd_dec->name, MTK_VCODEC_DEC_NAME, sizeof(vfd_dec->name));
	video_set_drvdata(vfd_dec, dev);
	dev->vfd_dec = vfd_dec;
	platform_set_drvdata(pdev, dev);

	dev->m2m_dev_dec = v4l2_m2m_init(&mtk_vdec_m2m_ops);
	if (IS_ERR(dev->m2m_dev_dec)) {
		ret = PTR_ERR(dev->m2m_dev_dec);
		video_device_release(vfd_dec);
		goto err_v4l2;
	}

	dev->decode_workqueue = alloc_ordered_workqueue(MTK_VCODEC_DEC_NAME,
							WQ_MEM_RECLAIM | WQ_FREEZABLE);
	if (!dev->decode_workqueue) {
		ret = -ENOMEM;
		goto err_m2m;
	}

	ret = video_register_device(vfd_dec, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_wq;

	dev->mmio_trace_buf = devm_kcalloc(&pdev->dev, VDEC_MMIO_TRACE_SLOTS,
					   sizeof(*dev->mmio_trace_buf),
					   GFP_KERNEL);
	dev->dbgfs_dir = debugfs_create_dir("mtk_vdec_mt6768", NULL);
	if (!IS_ERR_OR_NULL(dev->dbgfs_dir)) {
		debugfs_create_bool("mmio_trace", 0644, dev->dbgfs_dir,
				    &dev->mmio_trace_en);
		debugfs_create_file("mmio_dump", 0444, dev->dbgfs_dir, dev,
				    &mmio_dump_fops);
	}

	dev->pm_notifier.notifier_call = mtk_vcodec_dec_suspend_notifier;
	register_pm_notifier(&dev->pm_notifier);

	dev_info(&pdev->dev, "MT6768 VDEC registered as /dev/video%d\n",
		 vfd_dec->num);
	return 0;

err_wq:
	destroy_workqueue(dev->decode_workqueue);
err_m2m:
	v4l2_m2m_release(dev->m2m_dev_dec);
	video_device_release(vfd_dec);
err_v4l2:
	v4l2_device_unregister(&dev->v4l2_dev);
err_pm:
	mtk_vcodec_release_dec_pm(dev);
	return ret;
}

static void mtk_vcodec_dec_remove(struct platform_device *pdev)
{
	struct mtk_vcodec_dev *dev = platform_get_drvdata(pdev);

	unregister_pm_notifier(&dev->pm_notifier);
	debugfs_remove_recursive(dev->dbgfs_dir);
	flush_workqueue(dev->decode_workqueue);
	destroy_workqueue(dev->decode_workqueue);
	if (dev->m2m_dev_dec)
		v4l2_m2m_release(dev->m2m_dev_dec);
	if (dev->vfd_dec)
		video_unregister_device(dev->vfd_dec);
	v4l2_device_unregister(&dev->v4l2_dev);
	mtk_vcodec_release_dec_pm(dev);
}

static const struct of_device_id mtk_vcodec_match[] = {
	{ .compatible = "mediatek,mt6768-vdec" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_vcodec_match);

static const struct dev_pm_ops mtk_vcodec_dec_pm_ops = {
	.suspend = mtk_vcodec_dec_suspend,
	.resume = mtk_vcodec_dec_resume,
};

static struct platform_driver mtk_vcodec_dec_driver = {
	.probe = mtk_vcodec_dec_probe,
	.remove = mtk_vcodec_dec_remove,
	.driver = {
		.name = "mtk-vcodec-dec-mt6768",
		.pm = &mtk_vcodec_dec_pm_ops,
		.of_match_table = mtk_vcodec_match,
	},
};
module_platform_driver(mtk_vcodec_dec_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek MT6768 V4L2 video decoder driver (VCU/vpud bridge)");
