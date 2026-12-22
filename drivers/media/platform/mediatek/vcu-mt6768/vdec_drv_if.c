// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2016 MediaTek Inc.
 * Adapted for mainline Linux 7.4 on MT6768/MT6769Z.
 */

#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/slab.h>

#include "mtk_vcodec_dec.h"
#include "mtk_vcodec_dec_pm.h"
#include "vdec_drv_base.h"
#include "vdec_drv_if.h"
#include "vdec_vcu_if.h"

int vdec_if_init(struct mtk_vcodec_ctx *ctx, unsigned int fourcc)
{
	int ret;

	mtk_dec_init_ctx_pm(ctx);

	switch (fourcc) {
	case V4L2_PIX_FMT_H264:
	case V4L2_PIX_FMT_H265:
	case V4L2_PIX_FMT_HEIF:
	case V4L2_PIX_FMT_MPEG1:
	case V4L2_PIX_FMT_MPEG2:
	case V4L2_PIX_FMT_MPEG4:
	case V4L2_PIX_FMT_H263:
	case V4L2_PIX_FMT_S263:
#ifdef V4L2_PIX_FMT_XVID
	case V4L2_PIX_FMT_XVID:
#endif
	case V4L2_PIX_FMT_VP8:
	case V4L2_PIX_FMT_VP9:
	case V4L2_PIX_FMT_WMV1:
	case V4L2_PIX_FMT_WMV2:
	case V4L2_PIX_FMT_WMV3:
	case V4L2_PIX_FMT_WVC1:
	case V4L2_PIX_FMT_WMVA:
#ifdef V4L2_PIX_FMT_RV30
	case V4L2_PIX_FMT_RV30:
#endif
#ifdef V4L2_PIX_FMT_RV40
	case V4L2_PIX_FMT_RV40:
#endif
#ifdef V4L2_PIX_FMT_AV1
	case V4L2_PIX_FMT_AV1:
#endif
		ctx->dec_if = get_dec_common_if();
		break;
	default:
		return -EINVAL;
	}

	if (!ctx->user_lock_hw) {
		ret = mtk_vdec_lock(ctx, MTK_VDEC_CORE);
		if (ret)
			return ret;
		ret = mtk_vcodec_dec_clock_on(&ctx->dev->pm, MTK_VDEC_CORE);
		if (ret) {
			mtk_vdec_unlock(ctx, MTK_VDEC_CORE);
			return ret;
		}
	}

	ret = ctx->dec_if->init(ctx, &ctx->drv_handle);

	if (!ctx->user_lock_hw) {
		mtk_vcodec_dec_clock_off(&ctx->dev->pm, MTK_VDEC_CORE);
		mtk_vdec_unlock(ctx, MTK_VDEC_CORE);
	}
	return ret;
}

int vdec_if_decode(struct mtk_vcodec_ctx *ctx, struct mtk_vcodec_mem *bs,
		   struct vdec_fb *fb, unsigned int *src_chg)
{
	unsigned int i;
	int ret;

	if (bs && !ctx->dec_params.svp_mode && (bs->dma_addr & 63UL)) {
		mtk_v4l2_err("bs dma_addr not 64-byte aligned: 0x%llx",
			     (unsigned long long)bs->dma_addr);
		return -EINVAL;
	}
	if (fb && !ctx->dec_params.svp_mode) {
		for (i = 0; i < fb->num_planes; i++) {
			if (fb->fb_base[i].dma_addr & 511UL) {
				mtk_v4l2_err("fb[%u] addr not 512-byte aligned: 0x%llx",
					     i, (unsigned long long)fb->fb_base[i].dma_addr);
				return -EINVAL;
			}
		}
	}
	if (!ctx->drv_handle || !ctx->dec_if)
		return -EIO;

	if (!ctx->user_lock_hw)
		vdec_decode_prepare(ctx, MTK_VDEC_CORE);

	ret = ctx->dec_if->decode(ctx->drv_handle, bs, fb, src_chg);

	if (!ctx->user_lock_hw)
		vdec_decode_unprepare(ctx, MTK_VDEC_CORE);
	return ret;
}

int vdec_if_get_param(struct mtk_vcodec_ctx *ctx, enum vdec_get_param_type type,
		      void *out)
{
	struct vdec_inst *inst = NULL;
	int drv_handle_exist = 1;
	int ret;

	if (!ctx->drv_handle) {
		inst = kzalloc(sizeof(*inst), GFP_KERNEL);
		if (!inst)
			return -ENOMEM;
		inst->ctx = ctx;
		ctx->drv_handle = (unsigned long)inst;
		ctx->dec_if = get_dec_common_if();
		drv_handle_exist = 0;
	}

	ret = ctx->dec_if->get_param(ctx->drv_handle, type, out);

	if (!drv_handle_exist) {
		kfree(inst);
		ctx->drv_handle = 0;
		ctx->dec_if = NULL;
	}
	return ret;
}

int vdec_if_set_param(struct mtk_vcodec_ctx *ctx, enum vdec_set_param_type type,
		      void *in)
{
	if (!ctx->drv_handle || !ctx->dec_if)
		return -EIO;
	return ctx->dec_if->set_param(ctx->drv_handle, type, in);
}

void vdec_if_deinit(struct mtk_vcodec_ctx *ctx)
{
	if (!ctx->drv_handle || !ctx->dec_if)
		return;

	if (!ctx->user_lock_hw)
		vdec_decode_prepare(ctx, MTK_VDEC_CORE);

	ctx->dec_if->deinit(ctx->drv_handle);

	if (!ctx->user_lock_hw)
		vdec_decode_unprepare(ctx, MTK_VDEC_CORE);

	ctx->drv_handle = 0;
	ctx->dec_if = NULL;
}

void vdec_decode_prepare(void *ctx_prepare, unsigned int hw_id)
{
	struct mtk_vcodec_ctx *ctx = ctx_prepare;
	int ret;

	if (!ctx || hw_id >= MTK_VDEC_HW_NUM)
		return;

	ret = mtk_vdec_lock(ctx, hw_id);
	if (ret)
		return;

	if (hw_id == MTK_VDEC_CORE) {
		ret = mtk_vcodec_dec_clock_on(&ctx->dev->pm, hw_id);
		if (ret) {
			mtk_vdec_unlock(ctx, hw_id);
			return;
		}
		mtk_vcodec_set_curr_ctx(ctx->dev, ctx, hw_id);
		if (atomic_inc_return(&ctx->dev->prep_log_cnt) <= 3)
			mtk_vdec_dump_hw_state(ctx->dev, "decode_prepare");
		if (ctx->dev->dec_irq[hw_id] > 0) {
			atomic_set(&ctx->dev->unexpected_irq_cnt, 0);
			WRITE_ONCE(ctx->dev->irq_storm_disabled, false);
			enable_irq(ctx->dev->dec_irq[hw_id]);
		}
	}
}

void vdec_decode_unprepare(void *ctx_unprepare, unsigned int hw_id)
{
	struct mtk_vcodec_ctx *ctx = ctx_unprepare;

	if (!ctx || hw_id >= MTK_VDEC_HW_NUM)
		return;

	if (ctx->dev->dec_sem[hw_id].count != 0) {
		mtk_v4l2_err("HW not prepared, dec_sem[%u].count=%d",
			     hw_id, ctx->dev->dec_sem[hw_id].count);
		return;
	}

	if (hw_id == MTK_VDEC_CORE) {
		if (ctx->dev->dec_irq[hw_id] > 0 &&
		    !READ_ONCE(ctx->dev->irq_storm_disabled))
			disable_irq(ctx->dev->dec_irq[hw_id]);
		WRITE_ONCE(ctx->dev->irq_storm_disabled, false);
		mtk_vcodec_set_curr_ctx(ctx->dev, NULL, hw_id);
		mtk_vcodec_dec_clock_off(&ctx->dev->pm, hw_id);
	}

	mtk_vdec_unlock(ctx, hw_id);
}
