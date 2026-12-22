// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2016 MediaTek Inc.
 * Adapted for mainline Linux 7.4 on MT6768/MT6769Z.
 */

#include <linux/module.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "mtk_vcodec_dec.h"
#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_util.h"

bool mtk_vcodec_dbg;
EXPORT_SYMBOL_GPL(mtk_vcodec_dbg);

bool mtk_vcodec_perf;
EXPORT_SYMBOL_GPL(mtk_vcodec_perf);

int mtk_v4l2_dbg_level;
EXPORT_SYMBOL_GPL(mtk_v4l2_dbg_level);

void mtk_vcodec_set_curr_ctx(struct mtk_vcodec_dev *dev,
			     struct mtk_vcodec_ctx *ctx, unsigned int hw_id)
{
	unsigned long flags;

	if (!dev || hw_id >= MTK_VDEC_HW_NUM)
		return;
	spin_lock_irqsave(&dev->irqlock, flags);
	dev->curr_dec_ctx[hw_id] = ctx;
	spin_unlock_irqrestore(&dev->irqlock, flags);
}
EXPORT_SYMBOL_GPL(mtk_vcodec_set_curr_ctx);

struct mtk_vcodec_ctx *mtk_vcodec_get_curr_ctx(struct mtk_vcodec_dev *dev,
					       unsigned int hw_id)
{
	unsigned long flags;
	struct mtk_vcodec_ctx *ctx;

	if (!dev || hw_id >= MTK_VDEC_HW_NUM)
		return NULL;
	spin_lock_irqsave(&dev->irqlock, flags);
	ctx = dev->curr_dec_ctx[hw_id];
	spin_unlock_irqrestore(&dev->irqlock, flags);
	return ctx;
}
EXPORT_SYMBOL_GPL(mtk_vcodec_get_curr_ctx);

struct vdec_fb *mtk_vcodec_get_fb(struct mtk_vcodec_ctx *ctx)
{
	struct vb2_buffer *dst_buf;
	struct vb2_v4l2_buffer *dst_vb2_v4l2;
	struct mtk_video_dec_buf *dst_buf_info;
	struct vdec_fb *pfb;
	unsigned int i;

	if (!ctx) {
		mtk_v4l2_err("Ctx is NULL!");
		return NULL;
	}

	dst_vb2_v4l2 = v4l2_m2m_next_dst_buf(ctx->m2m_ctx);
	if (!dst_vb2_v4l2) {
		mtk_v4l2_debug(4, "[%d] No free framebuffer in v4l2", ctx->id);
		return NULL;
	}

	dst_buf = &dst_vb2_v4l2->vb2_buf;
	dst_buf_info = container_of(dst_vb2_v4l2, struct mtk_video_dec_buf, vb);
	pfb = &dst_buf_info->frame_buffer;
	pfb->num_planes = dst_vb2_v4l2->vb2_buf.num_planes;
	pfb->index = dst_buf->index;

	for (i = 0; i < pfb->num_planes; i++) {
		pfb->fb_base[i].va = vb2_plane_vaddr(dst_buf, i);
		pfb->fb_base[i].dma_addr =
			vb2_dma_contig_plane_dma_addr(dst_buf, i);
		pfb->fb_base[i].size = ctx->picinfo.fb_sz[i];
		pfb->fb_base[i].length = dst_buf->planes[i].length;
		pfb->fb_base[i].dmabuf = dst_buf->planes[i].dbuf ?:
					 dst_buf_info->plane_dmabuf[i];
		pfb->fb_base[i].buf_fd = -1;
	}
	pfb->status = 0;

	mutex_lock(&ctx->buf_lock);
	dst_buf_info->used = true;
	mutex_unlock(&ctx->buf_lock);

	v4l2_m2m_dst_buf_remove(ctx->m2m_ctx);
	return pfb;
}
EXPORT_SYMBOL_GPL(mtk_vcodec_get_fb);

void v4l2_m2m_buf_queue_check(struct v4l2_m2m_ctx *m2m_ctx,
			      struct vb2_v4l2_buffer *vbuf)
{
	struct v4l2_m2m_buffer *b = container_of(vbuf,
						 struct v4l2_m2m_buffer, vb);

	if (WARN_ON(IS_ERR_OR_NULL(m2m_ctx) ||
		    (b->list.next != LIST_POISON1 && b->list.next) ||
		    (b->list.prev != LIST_POISON2 && b->list.prev))) {
		mtk_v4l2_err("b %p already in rdyq (next=%p prev=%p)",
			     b, b->list.next, b->list.prev);
		return;
	}
	v4l2_m2m_buf_queue(m2m_ctx, vbuf);
}
EXPORT_SYMBOL_GPL(v4l2_m2m_buf_queue_check);
