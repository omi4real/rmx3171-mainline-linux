// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2016 MediaTek Inc.
 * Adapted for mainline Linux 7.4 on MT6768/MT6769Z:
 * - Fixes stock bugs: inverted V4L2_FMT_FLAG_COMPRESSED, missing early
 *   -EBUSY return in vidioc_vdec_s_fmt, nal_size_length typo, NULL src_buf
 *   dereference in mtk_vdec_put_fb.
 * - Exports V4L2_MEMORY_MMAP planes via get_dmabuf() and registers them with
 *   mtk_vcu_ion_register_dmabuf() so vpud sees valid dma-buf fds and IOVAs.
 * - Registers only standard V4L2_CID_MIN_BUFFERS_FOR_CAPTURE control.
 */

#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/string.h>
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "mtk_vcodec_dec.h"
#include "mtk_vcodec_dec_pm.h"
#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_intr.h"
#include "mtk_vcodec_util.h"
#include "mtk_vcu.h"
#include "vdec_drv_if.h"

MODULE_IMPORT_NS("DMA_BUF");

#define MTK_VDEC_MIN_W		64U
#define MTK_VDEC_MIN_H		64U
#define DFT_CFG_WIDTH		MTK_VDEC_MIN_W
#define DFT_CFG_HEIGHT		MTK_VDEC_MIN_H

static struct mtk_video_fmt mtk_video_formats[MTK_MAX_DEC_CODECS_SUPPORT];
static struct mtk_codec_framesizes mtk_vdec_framesizes[MTK_MAX_DEC_CODECS_SUPPORT];
static unsigned int default_out_fmt_idx;
static unsigned int default_cap_fmt_idx;
static u32 cached_vpud_gen;

static inline u64 v4l2_buf_ts_ns(const struct v4l2_buffer *buf)
{
	return (u64)buf->timestamp.tv_sec * NSEC_PER_SEC +
	       (u64)buf->timestamp.tv_usec * NSEC_PER_USEC;
}

static void maybe_invalidate_fmt_cache(void)
{
	u32 gen = vcu_get_vpud_gen();

	if (gen != cached_vpud_gen) {
		memset(mtk_video_formats, 0, sizeof(mtk_video_formats));
		memset(mtk_vdec_framesizes, 0, sizeof(mtk_vdec_framesizes));
		default_out_fmt_idx = 0;
		default_cap_fmt_idx = 0;
		cached_vpud_gen = gen;
	}
}

static u32 mtk_vdec_norm_fourcc(u32 fourcc)
{
	if (fourcc == v4l2_fourcc('H', '2', '6', '5'))
		return V4L2_PIX_FMT_HEVC;
	return fourcc;
}

static bool mtk_vdec_is_std_fourcc(u32 fourcc)
{
	switch (fourcc) {
	case V4L2_PIX_FMT_H264:
	case V4L2_PIX_FMT_HEVC:
	case V4L2_PIX_FMT_MPEG1:
	case V4L2_PIX_FMT_MPEG2:
	case V4L2_PIX_FMT_MPEG4:
	case V4L2_PIX_FMT_H263:
	case V4L2_PIX_FMT_XVID:
	case V4L2_PIX_FMT_VP8:
	case V4L2_PIX_FMT_VP9:
	case V4L2_PIX_FMT_NV12:
	case V4L2_PIX_FMT_NV12M:
	case V4L2_PIX_FMT_YUV420:
	case V4L2_PIX_FMT_YVU420:
	case V4L2_PIX_FMT_YUV420M:
	case V4L2_PIX_FMT_YVU420M:
	case V4L2_PIX_FMT_MM21:
	case V4L2_PIX_FMT_MT21C:
	case V4L2_PIX_FMT_MT2110T:
	case V4L2_PIX_FMT_MT2110R:
		return true;
	default:
		return false;
	}
}

static bool mtk_vdec_is_hw_out_fourcc(u32 fourcc)
{
	switch (fourcc) {
	case V4L2_PIX_FMT_H264:
	case V4L2_PIX_FMT_HEVC:
	case V4L2_PIX_FMT_VP9:
	case V4L2_PIX_FMT_MPEG2:
	case V4L2_PIX_FMT_MPEG4:
	case V4L2_PIX_FMT_H263:
	case V4L2_PIX_FMT_XVID:
		return true;
	default:
		return false;
	}
}

static void get_supported_format(struct mtk_vcodec_ctx *ctx)
{
	unsigned int i, j, dst = 0;
	int out_idx = -1, cap_idx = -1;

	maybe_invalidate_fmt_cache();
	if (mtk_video_formats[0].fourcc != 0)
		return;

	if (vdec_if_get_param(ctx, GET_PARAM_CAPABILITY_SUPPORTED_FORMATS,
			      &mtk_video_formats) != 0) {
		mtk_v4l2_err("Cannot get supported formats");
		return;
	}

	for (i = 0; i < MTK_MAX_DEC_CODECS_SUPPORT; i++) {
		struct mtk_video_fmt fmt = mtk_video_formats[i];
		bool dup = false;

		if (fmt.fourcc == 0)
			continue;
		fmt.fourcc = mtk_vdec_norm_fourcc(fmt.fourcc);
		if (fmt.type == MTK_FMT_DEC) {
			if (!mtk_vdec_is_hw_out_fourcc(fmt.fourcc))
				continue;
		} else if (fmt.type == MTK_FMT_FRAME) {
			if (fmt.fourcc != V4L2_PIX_FMT_MM21)
				continue;
			fmt.num_planes = 2;
		} else {
			continue;
		}

		for (j = 0; j < dst; j++) {
			if (mtk_video_formats[j].fourcc == fmt.fourcc &&
			    mtk_video_formats[j].type == fmt.type) {
				dup = true;
				break;
			}
		}
		if (dup)
			continue;

		mtk_video_formats[dst] = fmt;
		if (fmt.type == MTK_FMT_DEC && out_idx < 0)
			out_idx = (int)dst;
		else if (fmt.type == MTK_FMT_FRAME && cap_idx < 0)
			cap_idx = (int)dst;
		mtk_v4l2_debug(1, "fmt[%u] fourcc=0x%x type=%u planes=%u",
			       dst, fmt.fourcc, fmt.type, fmt.num_planes);
		dst++;
	}

	if (cap_idx < 0 && dst < MTK_MAX_DEC_CODECS_SUPPORT) {
		mtk_video_formats[dst].fourcc = V4L2_PIX_FMT_MM21;
		mtk_video_formats[dst].type = MTK_FMT_FRAME;
		mtk_video_formats[dst].num_planes = 2;
		cap_idx = (int)dst;
		dst++;
	}

	if (dst < MTK_MAX_DEC_CODECS_SUPPORT)
		memset(&mtk_video_formats[dst], 0,
		       (MTK_MAX_DEC_CODECS_SUPPORT - dst) *
		       sizeof(mtk_video_formats[0]));

	if (out_idx >= 0)
		default_out_fmt_idx = (unsigned int)out_idx;
	if (cap_idx >= 0)
		default_cap_fmt_idx = (unsigned int)cap_idx;
}

static struct mtk_video_fmt *mtk_vdec_find_format(struct mtk_vcodec_ctx *ctx,
						  struct v4l2_format *f,
						  unsigned int t)
{
	unsigned int k;

	for (k = 0; k < MTK_MAX_DEC_CODECS_SUPPORT &&
	     mtk_video_formats[k].fourcc != 0; k++) {
		if (mtk_video_formats[k].fourcc == f->fmt.pix_mp.pixelformat &&
		    mtk_video_formats[k].type == t)
			return &mtk_video_formats[k];
	}
	return NULL;
}

static struct mtk_video_fmt *mtk_find_fmt_by_pixel(unsigned int pixelformat)
{
	unsigned int k;

	if (!pixelformat)
		return &mtk_video_formats[default_cap_fmt_idx];

	for (k = 0; k < ARRAY_SIZE(mtk_video_formats) &&
	     mtk_video_formats[k].fourcc != 0; k++) {
		if (mtk_video_formats[k].fourcc == pixelformat)
			return &mtk_video_formats[k];
	}
	return &mtk_video_formats[default_cap_fmt_idx];
}

static struct mtk_q_data *mtk_vdec_get_q_data(struct mtk_vcodec_ctx *ctx,
					      enum v4l2_buf_type type)
{
	if (V4L2_TYPE_IS_OUTPUT(type))
		return &ctx->q_data[MTK_Q_DATA_SRC];
	return &ctx->q_data[MTK_Q_DATA_DST];
}

static struct vb2_buffer *get_display_buffer(struct mtk_vcodec_ctx *ctx,
					     bool got_early_eos)
{
	struct vdec_fb *disp_frame_buffer = NULL;
	struct mtk_video_dec_buf *dstbuf;
	unsigned int i, num_planes;

	mutex_lock(&ctx->buf_lock);
	if (vdec_if_get_param(ctx, GET_PARAM_DISP_FRAME_BUFFER,
			      &disp_frame_buffer)) {
		mutex_unlock(&ctx->buf_lock);
		return NULL;
	}
	mutex_unlock(&ctx->buf_lock);

	if (!disp_frame_buffer || !virt_addr_valid(disp_frame_buffer))
		return NULL;

	dstbuf = container_of(disp_frame_buffer, struct mtk_video_dec_buf,
			      frame_buffer);
	num_planes = dstbuf->vb.vb2_buf.num_planes;

	mutex_lock(&ctx->buf_lock);
	if (dstbuf->used) {
		if (dstbuf->staging_copy && dstbuf->vpud_va) {
			void *y_va = vb2_plane_vaddr(&dstbuf->vb.vb2_buf, 0);
			void *c_va = (num_planes > 1) ?
				vb2_plane_vaddr(&dstbuf->vb.vb2_buf, 1) : NULL;
			size_t y_sz = ctx->picinfo.fb_sz[0];
			size_t c_sz = ctx->picinfo.fb_sz[1];

			if (y_va && y_sz &&
			    y_sz <= dstbuf->vb.vb2_buf.planes[0].length &&
			    y_sz <= dstbuf->vpud_size)
				memcpy(y_va, dstbuf->vpud_va, y_sz);
			if (c_va && c_sz &&
			    c_sz <= dstbuf->vb.vb2_buf.planes[1].length &&
			    dstbuf->vpud_y_sz + c_sz <= dstbuf->vpud_size)
				memcpy(c_va,
				       (u8 *)dstbuf->vpud_va + dstbuf->vpud_y_sz,
				       c_sz);
		}
		for (i = 0; i < num_planes; i++)
			vb2_set_plane_payload(&dstbuf->vb.vb2_buf, i,
					      ctx->picinfo.fb_sz[i]);

		dstbuf->ready_to_display = true;
		if (got_early_eos &&
		    dstbuf->vb.vb2_buf.timestamp == ctx->input_max_ts)
			dstbuf->vb.flags |= V4L2_BUF_FLAG_LAST;
		if (ctx->input_driven && disp_frame_buffer->timestamp)
			dstbuf->vb.vb2_buf.timestamp =
				disp_frame_buffer->timestamp;

		v4l2_m2m_buf_done(&dstbuf->vb, VB2_BUF_STATE_DONE);
		ctx->decoded_frame_cnt++;
	}
	mutex_unlock(&ctx->buf_lock);
	return &dstbuf->vb.vb2_buf;
}

static struct vb2_buffer *get_free_buffer(struct mtk_vcodec_ctx *ctx)
{
	struct mtk_video_dec_buf *dstbuf;
	struct vdec_fb *free_frame_buffer = NULL;

	mutex_lock(&ctx->buf_lock);
	if (vdec_if_get_param(ctx, GET_PARAM_FREE_FRAME_BUFFER,
			      &free_frame_buffer)) {
		mutex_unlock(&ctx->buf_lock);
		return NULL;
	}
	mutex_unlock(&ctx->buf_lock);

	if (!free_frame_buffer || !virt_addr_valid(free_frame_buffer))
		return NULL;

	dstbuf = container_of(free_frame_buffer, struct mtk_video_dec_buf,
			      frame_buffer);
	dstbuf->flags |= REF_FREED;

	mutex_lock(&ctx->buf_lock);
	if (dstbuf->used) {
		if (dstbuf->queued_in_vb2 && dstbuf->queued_in_v4l2 &&
		    free_frame_buffer->status == FB_ST_FREE) {
			v4l2_m2m_buf_queue_check(ctx->m2m_ctx, &dstbuf->vb);
		} else if (!dstbuf->queued_in_vb2 && dstbuf->queued_in_v4l2) {
			v4l2_m2m_buf_queue_check(ctx->m2m_ctx, &dstbuf->vb);
			dstbuf->queued_in_vb2 = true;
		}
		dstbuf->used = false;
	}
	mutex_unlock(&ctx->buf_lock);
	return &dstbuf->vb.vb2_buf;
}

static struct vb2_buffer *get_free_bs_buffer(struct mtk_vcodec_ctx *ctx,
					     struct mtk_vcodec_mem *current_bs)
{
	struct mtk_vcodec_mem *free_bs_buffer = NULL;
	struct mtk_video_dec_buf *srcbuf;

	mutex_lock(&ctx->buf_lock);
	if (vdec_if_get_param(ctx, GET_PARAM_FREE_BITSTREAM_BUFFER,
			      &free_bs_buffer)) {
		mutex_unlock(&ctx->buf_lock);
		return NULL;
	}
	mutex_unlock(&ctx->buf_lock);

	if (!free_bs_buffer || current_bs == free_bs_buffer ||
	    !virt_addr_valid(free_bs_buffer))
		return NULL;

	srcbuf = container_of(free_bs_buffer, struct mtk_video_dec_buf,
			      bs_buffer);
	v4l2_m2m_buf_done(&srcbuf->vb, VB2_BUF_STATE_DONE);
	return &srcbuf->vb.vb2_buf;
}

static void clean_free_bs_buffer(struct mtk_vcodec_ctx *ctx,
				 struct mtk_vcodec_mem *current_bs)
{
	while (get_free_bs_buffer(ctx, current_bs))
		;
}

static void clean_display_buffer(struct mtk_vcodec_ctx *ctx, bool got_early_eos)
{
	while (get_display_buffer(ctx, got_early_eos))
		;
}

static void clean_free_fm_buffer(struct mtk_vcodec_ctx *ctx)
{
	while (get_free_buffer(ctx))
		;
}

static void mtk_vdec_queue_res_chg_event(struct mtk_vcodec_ctx *ctx)
{
	static const struct v4l2_event ev_src_ch = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	};

	v4l2_event_queue_fh(&ctx->fh, &ev_src_ch);
	v4l2_m2m_set_dst_buffered(ctx->m2m_ctx, ctx->input_driven);
}

static void mtk_vdec_queue_stop_play_event(struct mtk_vcodec_ctx *ctx)
{
	static const struct v4l2_event ev_eos = {
		.type = V4L2_EVENT_EOS,
	};

	v4l2_event_queue_fh(&ctx->fh, &ev_eos);
}

static void mtk_vdec_queue_noseqheader_event(struct mtk_vcodec_ctx *ctx)
{
	static const struct v4l2_event ev = {
		.type = V4L2_EVENT_MTK_VDEC_NOHEADER,
	};

	v4l2_event_queue_fh(&ctx->fh, &ev);
}

static void mtk_vdec_queue_error_event(struct mtk_vcodec_ctx *ctx)
{
	static const struct v4l2_event ev = {
		.type = V4L2_EVENT_MTK_VDEC_ERROR,
	};

	v4l2_event_queue_fh(&ctx->fh, &ev);
}

static void mtk_vdec_flush_decoder(struct mtk_vcodec_ctx *ctx)
{
	unsigned int src_chg = 0;
	int ret;

	ctx->state = MTK_STATE_FLUSH;
	if (ctx->input_driven)
		wake_up(&ctx->fm_wq);

	ret = vdec_if_decode(ctx, NULL, NULL, &src_chg);
	if (ret) {
		mtk_v4l2_err("DecodeFinal failed: %d", ret);
		return;
	}

	clean_free_bs_buffer(ctx, NULL);
	clean_display_buffer(ctx, false);
	clean_free_fm_buffer(ctx);
}

static void mtk_vdec_pic_info_update(struct mtk_vcodec_ctx *ctx)
{
	struct mtk_color_desc color_desc = { .is_hdr = 0 };
	unsigned int dpbsize = 0;

	if (vdec_if_get_param(ctx, GET_PARAM_PIC_INFO,
			      &ctx->last_decoded_picinfo)) {
		mtk_v4l2_err("[%d] GET_PARAM_PIC_INFO failed", ctx->id);
		return;
	}
	if (!ctx->last_decoded_picinfo.pic_w ||
	    !ctx->last_decoded_picinfo.pic_h ||
	    !ctx->last_decoded_picinfo.buf_w ||
	    !ctx->last_decoded_picinfo.buf_h)
		return;

	vdec_if_get_param(ctx, GET_PARAM_DPB_SIZE, &dpbsize);
	ctx->last_dpb_size = dpbsize;

	if (vdec_if_get_param(ctx, GET_PARAM_COLOR_DESC, &color_desc) == 0)
		ctx->last_is_hdr = color_desc.is_hdr;
}

int mtk_vdec_put_fb(struct mtk_vcodec_ctx *ctx, int type)
{
	struct mtk_video_dec_buf *dst_buf_info, *src_buf_info;
	struct vb2_v4l2_buffer *dst_vb2_v4l2, *src_vb2_v4l2;
	struct vb2_buffer *src_buf, *dst_buf;
	struct vdec_fb *pfb;
	unsigned int i;
	int ret = 0;

	(void)type;
	src_vb2_v4l2 = v4l2_m2m_next_src_buf(ctx->m2m_ctx);
	if (!src_vb2_v4l2)
		return 0;

	src_buf = &src_vb2_v4l2->vb2_buf;
	src_buf_info = container_of(src_vb2_v4l2, struct mtk_video_dec_buf, vb);

	if (src_buf_info->lastframe == EOS) {
		src_buf_info->lastframe = NON_EOS;
		clean_display_buffer(ctx, src_buf->planes[0].bytesused != 0U);
		clean_free_fm_buffer(ctx);

		if (src_buf->planes[0].bytesused == 0U) {
			src_vb2_v4l2->flags |= V4L2_BUF_FLAG_LAST;
			vb2_set_plane_payload(&src_buf_info->vb.vb2_buf, 0, 0);
			if (src_buf_info != ctx->dec_flush_buf)
				v4l2_m2m_buf_done(&src_buf_info->vb,
						  VB2_BUF_STATE_DONE);

			if (ctx->input_driven)
				ret = wait_event_interruptible(
					ctx->fm_wq,
					v4l2_m2m_num_dst_bufs_ready(ctx->m2m_ctx) > 0 ||
					ctx->state == MTK_STATE_FLUSH);

			dst_vb2_v4l2 = v4l2_m2m_dst_buf_remove(ctx->m2m_ctx);
			if (ctx->state == MTK_STATE_FLUSH || ret || !dst_vb2_v4l2)
				return 0;

			dst_buf = &dst_vb2_v4l2->vb2_buf;
			dst_buf_info = container_of(dst_vb2_v4l2,
						    struct mtk_video_dec_buf, vb);
			dst_buf_info->used = false;
			dst_vb2_v4l2->flags |= V4L2_BUF_FLAG_LAST;
			pfb = &dst_buf_info->frame_buffer;
			for (i = 0; i < pfb->num_planes; i++)
				vb2_set_plane_payload(dst_buf, i, 0);
			v4l2_m2m_buf_done(&dst_buf_info->vb, VB2_BUF_STATE_DONE);
		}
		mtk_vdec_queue_stop_play_event(ctx);
	} else {
		if (!ctx->input_driven)
			v4l2_m2m_dst_buf_remove(ctx->m2m_ctx);
		clean_display_buffer(ctx, src_buf_info->lastframe == EOS_WITH_DATA);
		clean_free_fm_buffer(ctx);
	}
	return 0;
}

static void mtk_vdec_worker(struct work_struct *work)
{
	struct mtk_vcodec_ctx *ctx =
		container_of(work, struct mtk_vcodec_ctx, decode_work);
	struct mtk_vcodec_dev *dev = ctx->dev;
	struct vb2_buffer *src_buf, *dst_buf;
	struct mtk_video_dec_buf *dst_buf_info = NULL, *src_buf_info;
	struct vb2_v4l2_buffer *dst_vb2_v4l2, *src_vb2_v4l2;
	struct mtk_vcodec_mem *buf;
	struct vdec_fb *pfb = NULL;
	struct mtk_color_desc color_desc = { .is_hdr = 0 };
	unsigned int src_chg = 0, dpbsize = 0, i, num_planes;
	unsigned int fourcc = ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc;
	bool res_chg, need_more_output, mtk_vcodec_unsupport;
	u64 t0, t1;
	int ret;

	mutex_lock(&ctx->worker_lock);
	if (ctx->state != MTK_STATE_HEADER)
		goto out_finish;

	src_vb2_v4l2 = v4l2_m2m_next_src_buf(ctx->m2m_ctx);
	if (!src_vb2_v4l2)
		goto out_finish;

	dst_vb2_v4l2 = v4l2_m2m_next_dst_buf(ctx->m2m_ctx);
	if (!dst_vb2_v4l2 && !ctx->input_driven)
		goto out_finish;

	src_buf = &src_vb2_v4l2->vb2_buf;
	src_buf_info = container_of(src_vb2_v4l2, struct mtk_video_dec_buf, vb);

	if (!ctx->input_driven) {
		dst_buf = &dst_vb2_v4l2->vb2_buf;
		dst_buf_info = container_of(dst_vb2_v4l2,
					    struct mtk_video_dec_buf, vb);
		if (mtk_vdec_ensure_vpud_buf(ctx, dst_buf_info)) {
			mtk_v4l2_err("[%d] dst_buf %u vpud backing failed",
				     ctx->id, dst_buf->index);
			goto out_finish;
		}
		pfb = &dst_buf_info->frame_buffer;
		num_planes = min_t(unsigned int,
				   dst_vb2_v4l2->vb2_buf.num_planes,
				   VIDEO_MAX_PLANES);
		pfb->num_planes = num_planes;
		pfb->index = dst_buf->index;
		pfb->fb_base[0].va = dst_buf_info->staging_copy ?
				     dst_buf_info->vpud_va :
				     vb2_plane_vaddr(dst_buf, 0);
		pfb->fb_base[0].dma_addr = dst_buf_info->vpud_iova;
		pfb->fb_base[0].size = dst_buf_info->vpud_size;
		pfb->fb_base[0].length = dst_buf_info->vpud_size;
		pfb->fb_base[0].dmabuf = dst_buf_info->vpud_dmabuf;
		pfb->fb_base[0].buf_fd = -1;
		for (i = 1; i < num_planes; i++) {
			pfb->fb_base[i].va = vb2_plane_vaddr(dst_buf, i);
			pfb->fb_base[i].dma_addr =
				dst_buf_info->vpud_iova + dst_buf_info->vpud_y_sz;
			pfb->fb_base[i].size = ctx->picinfo.fb_sz[i];
			pfb->fb_base[i].length = dst_buf->planes[i].length;
			pfb->fb_base[i].dmabuf = NULL;
			pfb->fb_base[i].buf_fd = -1;
		}
		pfb->status = 0;
	}

	if (src_buf_info->lastframe == EOS) {
		vdec_if_decode(ctx, NULL, NULL, &src_chg);
		mtk_vdec_put_fb(ctx, -1);
		v4l2_m2m_src_buf_remove(ctx->m2m_ctx);
		clean_free_bs_buffer(ctx, NULL);
		goto out_finish;
	}

	buf = &src_buf_info->bs_buffer;
	buf->va = vb2_plane_vaddr(src_buf, 0);
	buf->dma_addr = vb2_dma_contig_plane_dma_addr(src_buf, 0);
	buf->size = src_buf->planes[0].bytesused;
	buf->length = src_buf->planes[0].length;
	buf->dmabuf = src_buf->planes[0].dbuf ?: src_buf_info->plane_dmabuf[0];
	buf->flags = src_vb2_v4l2->flags;
	buf->index = src_buf->index;
	buf->buf_fd = -1;

	if (!buf->va && !buf->dmabuf) {
		mtk_v4l2_err("[%d] src_buf %u has NULL va and dmabuf",
			     ctx->id, src_buf->index);
		goto out_finish;
	}

	ctx->dec_params.timestamp = src_buf_info->vb.vb2_buf.timestamp;
	if (!ctx->input_driven && dst_buf_info) {
		dst_buf_info->flags &= ~(CROP_CHANGED | REF_FREED);
		dst_buf_info->vb.vb2_buf.timestamp =
			src_buf_info->vb.vb2_buf.timestamp;
		dst_buf_info->vb.timecode = src_buf_info->vb.timecode;
		mutex_lock(&ctx->buf_lock);
		dst_buf_info->used = true;
		mutex_unlock(&ctx->buf_lock);
	}
	src_buf_info->used = true;

	t0 = ktime_get_ns();
	ret = vdec_if_decode(ctx, buf, pfb, &src_chg);
	t1 = ktime_get_ns();
	if (mtk_vcodec_perf)
		pr_info("[MTK_VDEC_PERF] vpud=%lluus\n",
			(unsigned long long)((t1 - t0) / 1000ULL));

	res_chg = (src_chg & VDEC_RES_CHANGE) != 0U;
	need_more_output = (src_chg & VDEC_NEED_MORE_OUTPUT_BUF) != 0U;
	mtk_vcodec_unsupport = (src_chg & VDEC_HW_NOT_SUPPORT) != 0U;

	if ((src_chg & VDEC_CROP_CHANGED) && !ctx->input_driven && dst_buf_info)
		dst_buf_info->flags |= CROP_CHANGED;

	if (!ctx->input_driven)
		mtk_vdec_put_fb(ctx, -1);

	if (ret < 0 || mtk_vcodec_unsupport) {
		v4l2_m2m_src_buf_remove(ctx->m2m_ctx);
		clean_free_bs_buffer(ctx, &src_buf_info->bs_buffer);
		if (ret == -EIO) {
			ctx->lock_abort = true;
			ctx->state = MTK_STATE_ABORT;
			mtk_vdec_queue_error_event(ctx);
			v4l2_m2m_buf_done(&src_buf_info->vb, VB2_BUF_STATE_ERROR);
		} else if (mtk_vcodec_unsupport) {
			ctx->state = MTK_STATE_FLUSH;
			mtk_vdec_queue_error_event(ctx);
			v4l2_m2m_buf_done(&src_buf_info->vb, VB2_BUF_STATE_DONE);
		} else {
			v4l2_m2m_buf_done(&src_buf_info->vb, VB2_BUF_STATE_ERROR);
		}
	} else if (src_buf_info->lastframe == EOS_WITH_DATA && !need_more_output) {
		v4l2_m2m_src_buf_remove(ctx->m2m_ctx);
		src_vb2_v4l2->flags |= V4L2_BUF_FLAG_LAST;
		clean_free_bs_buffer(ctx, NULL);
		ctx->dec_flush_buf->lastframe = EOS;
		ctx->dec_flush_buf->vb.vb2_buf.planes[0].bytesused = 1;
		v4l2_m2m_buf_queue_check(ctx->m2m_ctx, &ctx->dec_flush_buf->vb);
	} else if (ret == 0 && !res_chg && !need_more_output) {
		v4l2_m2m_src_buf_remove(ctx->m2m_ctx);
		clean_free_bs_buffer(ctx, NULL);
	} else {
		clean_free_bs_buffer(ctx, &src_buf_info->bs_buffer);
	}

	if (ret == 0 && res_chg) {
		(void)fourcc;
		mtk_vdec_pic_info_update(ctx);
		mtk_vdec_flush_decoder(ctx);
		mtk_vdec_queue_res_chg_event(ctx);
	} else if (ret == 0) {
		if (vdec_if_get_param(ctx, GET_PARAM_DPB_SIZE, &dpbsize) == 0 &&
		    dpbsize) {
			ctx->dpb_size = dpbsize;
			ctx->last_dpb_size = dpbsize;
		}
		if (vdec_if_get_param(ctx, GET_PARAM_COLOR_DESC,
				      &color_desc) == 0) {
			ctx->is_hdr = color_desc.is_hdr;
			ctx->last_is_hdr = color_desc.is_hdr;
		}
	}

out_finish:
	v4l2_m2m_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx);
	mutex_unlock(&ctx->worker_lock);
}

static int vidioc_try_decoder_cmd(struct file *file, void *priv,
				  struct v4l2_decoder_cmd *cmd)
{
	switch (cmd->cmd) {
	case V4L2_DEC_CMD_STOP:
		cmd->flags = 0;
		break;
	case V4L2_DEC_CMD_START:
		cmd->flags = 0;
		if (cmd->start.speed < 0)
			cmd->start.speed = 0;
		cmd->start.format = V4L2_DEC_START_FMT_NONE;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int vidioc_decoder_cmd(struct file *file, void *priv,
			      struct v4l2_decoder_cmd *cmd)
{
	struct mtk_vcodec_ctx *ctx = file_to_ctx(file);
	struct vb2_queue *src_vq, *dst_vq;
	int ret;

	ret = vidioc_try_decoder_cmd(file, priv, cmd);
	if (ret)
		return ret;

	dst_vq = v4l2_m2m_get_vq(ctx->m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	switch (cmd->cmd) {
	case V4L2_DEC_CMD_STOP:
		src_vq = v4l2_m2m_get_vq(ctx->m2m_ctx,
					 V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
		if (!vb2_is_streaming(src_vq) || !vb2_is_streaming(dst_vq))
			return 0;
		ctx->dec_flush_buf->lastframe = EOS;
		ctx->dec_flush_buf->vb.vb2_buf.planes[0].bytesused = 0;
		v4l2_m2m_buf_queue_check(ctx->m2m_ctx, &ctx->dec_flush_buf->vb);
		v4l2_m2m_try_schedule(ctx->m2m_ctx);
		break;
	case V4L2_DEC_CMD_START:
		vb2_clear_last_buffer_dequeued(dst_vq);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

void mtk_vdec_unlock(struct mtk_vcodec_ctx *ctx, u32 hw_id)
{
	if (hw_id >= MTK_VDEC_HW_NUM)
		return;
	up(&ctx->dev->dec_sem[hw_id]);
	ctx->hw_locked[hw_id] = 0;
}

int mtk_vdec_lock(struct mtk_vcodec_ctx *ctx, u32 hw_id)
{
	int ret = -1;

	if (hw_id >= MTK_VDEC_HW_NUM)
		return -EINVAL;

	while (ctx->dev->is_codec_suspending)
		usleep_range(10000, 20000);

	while (ret != 0 && !ctx->lock_abort)
		ret = down_interruptible(&ctx->dev->dec_sem[hw_id]);

	ctx->hw_locked[hw_id] = ret ? -1 : 1;
	return ret;
}

void mtk_vcodec_dec_empty_queues(struct file *file, struct mtk_vcodec_ctx *ctx)
{
	struct vb2_v4l2_buffer *src_vb, *dst_vb;
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	unsigned int i;

	v4l2_m2m_streamoff(file, fh->m2m_ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	v4l2_m2m_streamoff(file, fh->m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);

	while ((src_vb = v4l2_m2m_src_buf_remove(ctx->m2m_ctx))) {
		if (src_vb != &ctx->dec_flush_buf->vb)
			v4l2_m2m_buf_done(src_vb, VB2_BUF_STATE_ERROR);
	}
	while ((dst_vb = v4l2_m2m_dst_buf_remove(ctx->m2m_ctx))) {
		for (i = 0; i < dst_vb->vb2_buf.num_planes; i++)
			vb2_set_plane_payload(&dst_vb->vb2_buf, i, 0);
		v4l2_m2m_buf_done(dst_vb, VB2_BUF_STATE_ERROR);
	}
	ctx->state = MTK_STATE_FREE;
}

void mtk_vcodec_dec_release(struct mtk_vcodec_ctx *ctx)
{
	unsigned int i;

	vdec_if_deinit(ctx);
	if (ctx->user_lock_hw) {
		for (i = 0; i < MTK_VDEC_HW_NUM; i++) {
			if (ctx->hw_locked[i] == 1)
				vdec_decode_unprepare(ctx, i);
			else if (ctx->hw_locked[i] == -1 && i == MTK_VDEC_CORE)
				mtk_vcodec_dec_clock_off(&ctx->dev->pm, i);
		}
	}
}

void mtk_vcodec_dec_set_default_params(struct mtk_vcodec_ctx *ctx)
{
	struct mtk_q_data *q_data;

	ctx->m2m_ctx->q_lock = &ctx->dev->dev_mutex;
	ctx->fh.m2m_ctx = ctx->m2m_ctx;
	ctx->fh.ctrl_handler = &ctx->ctrl_hdl;
	INIT_WORK(&ctx->decode_work, mtk_vdec_worker);
	init_waitqueue_head(&ctx->fm_wq);
	ctx->colorspace = V4L2_COLORSPACE_REC709;
	ctx->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	ctx->quantization = V4L2_QUANTIZATION_DEFAULT;
	ctx->xfer_func = V4L2_XFER_FUNC_DEFAULT;

	get_supported_format(ctx);

	q_data = &ctx->q_data[MTK_Q_DATA_SRC];
	memset(q_data, 0, sizeof(*q_data));
	q_data->visible_width = DFT_CFG_WIDTH;
	q_data->visible_height = DFT_CFG_HEIGHT;
	q_data->fmt = &mtk_video_formats[default_out_fmt_idx];
	q_data->field = V4L2_FIELD_NONE;
	q_data->sizeimage[0] = DFT_CFG_WIDTH * DFT_CFG_HEIGHT;

	q_data = &ctx->q_data[MTK_Q_DATA_DST];
	memset(q_data, 0, sizeof(*q_data));
	q_data->visible_width = DFT_CFG_WIDTH;
	q_data->visible_height = DFT_CFG_HEIGHT;
	q_data->coded_width = DFT_CFG_WIDTH;
	q_data->coded_height = DFT_CFG_HEIGHT;
	q_data->fmt = &mtk_video_formats[default_cap_fmt_idx];
	q_data->field = V4L2_FIELD_NONE;

	v4l_bound_align_image(&q_data->coded_width, MTK_VDEC_MIN_W,
			      MTK_VDEC_MAX_W, 4, &q_data->coded_height,
			      MTK_VDEC_MIN_H, MTK_VDEC_MAX_H, 5, 6);

	if (q_data->fmt->num_planes == 1) {
		q_data->sizeimage[0] =
			q_data->coded_width * q_data->coded_height * 3 / 2;
		q_data->bytesperline[0] = q_data->coded_width;
	} else {
		q_data->sizeimage[0] =
			q_data->coded_width * q_data->coded_height;
		q_data->bytesperline[0] = q_data->coded_width;
		q_data->sizeimage[1] = q_data->sizeimage[0] / 2;
		q_data->bytesperline[1] = q_data->coded_width;
	}
}

static int mtk_vdec_set_param(struct mtk_vcodec_ctx *ctx)
{
	unsigned long in[8] = { 0 };

	if (ctx->dec_param_change & MTK_DEC_PARAM_DECODE_MODE) {
		in[0] = ctx->dec_params.decode_mode;
		if (vdec_if_set_param(ctx, SET_PARAM_DECODE_MODE, in))
			return -EINVAL;
		ctx->dec_param_change &= ~MTK_DEC_PARAM_DECODE_MODE;
	}
	if (ctx->dec_param_change & MTK_DEC_PARAM_FRAME_SIZE) {
		in[0] = ctx->dec_params.frame_size_width;
		in[1] = ctx->dec_params.frame_size_height;
		if (in[0] && in[1] &&
		    vdec_if_set_param(ctx, SET_PARAM_FRAME_SIZE, in))
			return -EINVAL;
		ctx->dec_param_change &= ~MTK_DEC_PARAM_FRAME_SIZE;
	}
	if (ctx->dec_param_change & MTK_DEC_PARAM_WAIT_KEY_FRAME) {
		in[0] = ctx->dec_params.wait_key_frame;
		if (vdec_if_set_param(ctx, SET_PARAM_WAIT_KEY_FRAME, in))
			return -EINVAL;
		ctx->dec_param_change &= ~MTK_DEC_PARAM_WAIT_KEY_FRAME;
	}
	/* Fixed stock typo: read nal_size_length instead of wait_key_frame */
	if (ctx->dec_param_change & MTK_DEC_PARAM_NAL_SIZE_LENGTH) {
		in[0] = ctx->dec_params.nal_size_length;
		if (vdec_if_set_param(ctx, SET_PARAM_NAL_SIZE_LENGTH, in))
			return -EINVAL;
		ctx->dec_param_change &= ~MTK_DEC_PARAM_NAL_SIZE_LENGTH;
	}
	if (ctx->dec_param_change & MTK_DEC_PARAM_OPERATING_RATE) {
		in[0] = ctx->dec_params.operating_rate;
		if (vdec_if_set_param(ctx, SET_PARAM_OPERATING_RATE, in))
			return -EINVAL;
		ctx->dec_param_change &= ~MTK_DEC_PARAM_OPERATING_RATE;
	}
	if (vdec_if_get_param(ctx, GET_PARAM_INPUT_DRIVEN, &ctx->input_driven))
		return -EINVAL;
	return 0;
}

static int vidioc_vdec_qbuf(struct file *file, void *priv,
			    struct v4l2_buffer *buf)
{
	struct mtk_vcodec_ctx *ctx = file_to_ctx(file);
	struct vb2_queue *vq;
	struct vb2_buffer *vb;
	struct mtk_video_dec_buf *mtkbuf;
	u64 ts_ns;

	if (ctx->state == MTK_STATE_ABORT)
		return -EIO;

	vq = v4l2_m2m_get_vq(ctx->m2m_ctx, buf->type);
	vb = vb2_get_buffer(vq, buf->index);
	if (!vb)
		return -EINVAL;
	mtkbuf = container_of(to_vb2_v4l2_buffer(vb),
			      struct mtk_video_dec_buf, vb);

	if (buf->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		ts_ns = v4l2_buf_ts_ns(buf);
		if (ts_ns > ctx->input_max_ts)
			ctx->input_max_ts = ts_ns;
		if (buf->m.planes[0].bytesused == 0)
			mtkbuf->lastframe = EOS;
		else if (buf->flags & V4L2_BUF_FLAG_LAST)
			mtkbuf->lastframe = EOS_WITH_DATA;
		else
			mtkbuf->lastframe = NON_EOS;
	} else {
		mtkbuf->general_user_fd = -1;
	}

	return v4l2_m2m_qbuf(file, ctx->m2m_ctx, buf);
}

static int vidioc_vdec_dqbuf(struct file *file, void *priv,
			     struct v4l2_buffer *buf)
{
	struct mtk_vcodec_ctx *ctx = file_to_ctx(file);
	struct vb2_queue *vq;
	struct vb2_buffer *vb;
	struct mtk_video_dec_buf *mtkbuf;
	int ret;

	if (ctx->state == MTK_STATE_ABORT)
		return -EIO;

	ret = v4l2_m2m_dqbuf(file, ctx->m2m_ctx, buf);
	if (ret)
		return ret;

	buf->reserved = ctx->errormap_info[buf->index % VB2_MAX_FRAME];
	if (buf->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
		vq = v4l2_m2m_get_vq(ctx->m2m_ctx, buf->type);
		vb = vb2_get_buffer(vq, buf->index);
		if (!vb)
			return -EINVAL;
		mtkbuf = container_of(to_vb2_v4l2_buffer(vb),
				      struct mtk_video_dec_buf, vb);
		if (mtkbuf->flags & CROP_CHANGED)
			buf->flags |= V4L2_BUF_FLAG_CROP_CHANGED;
		if (mtkbuf->flags & REF_FREED)
			buf->flags |= V4L2_BUF_FLAG_REF_FREED;
		buf->reserved2 = 0;
	}
	return 0;
}

static int vidioc_vdec_querycap(struct file *file, void *priv,
				struct v4l2_capability *cap)
{
	strscpy(cap->driver, MTK_VCODEC_DEC_NAME, sizeof(cap->driver));
	strscpy(cap->bus_info, MTK_PLATFORM_STR, sizeof(cap->bus_info));
	strscpy(cap->card, MTK_PLATFORM_STR, sizeof(cap->card));
	cap->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	cap->capabilities = cap->device_caps | V4L2_CAP_DEVICE_CAPS;
	return 0;
}

static int vidioc_vdec_subscribe_evt(struct v4l2_fh *fh,
				     const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 2, NULL);
	case V4L2_EVENT_SOURCE_CHANGE:
		return v4l2_src_change_event_subscribe(fh, sub);
	case V4L2_EVENT_MTK_VDEC_ERROR:
	case V4L2_EVENT_MTK_VDEC_NOHEADER:
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	default:
		return v4l2_ctrl_subscribe_event(fh, sub);
	}
}

static int vidioc_try_fmt(struct v4l2_format *f, struct mtk_video_fmt *fmt)
{
	struct v4l2_pix_format_mplane *pix_fmt_mp = &f->fmt.pix_mp;
	unsigned int i;

	pix_fmt_mp->field = V4L2_FIELD_NONE;

	if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		pix_fmt_mp->num_planes = 1;
		pix_fmt_mp->plane_fmt[0].bytesperline = 0;
		if (pix_fmt_mp->plane_fmt[0].sizeimage == 0)
			pix_fmt_mp->plane_fmt[0].sizeimage = 1024U * 1024U;
	} else if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
		unsigned int tmp_w, tmp_h;

		pix_fmt_mp->height = clamp(pix_fmt_mp->height,
					   MTK_VDEC_MIN_H, MTK_VDEC_MAX_H);
		pix_fmt_mp->width = clamp(pix_fmt_mp->width,
					  MTK_VDEC_MIN_W, MTK_VDEC_MAX_W);
		tmp_w = pix_fmt_mp->width;
		tmp_h = pix_fmt_mp->height;
		v4l_bound_align_image(&pix_fmt_mp->width, MTK_VDEC_MIN_W,
				      MTK_VDEC_MAX_W, 6, &pix_fmt_mp->height,
				      MTK_VDEC_MIN_H, MTK_VDEC_MAX_H, 6, 9);
		if (pix_fmt_mp->width < tmp_w &&
		    pix_fmt_mp->width + 64 <= MTK_VDEC_MAX_W)
			pix_fmt_mp->width += 64;
		if (pix_fmt_mp->height < tmp_h &&
		    pix_fmt_mp->height + 64 <= MTK_VDEC_MAX_H)
			pix_fmt_mp->height += 64;

		pix_fmt_mp->num_planes = min_t(unsigned int, fmt->num_planes, 2);
		pix_fmt_mp->plane_fmt[0].sizeimage =
			pix_fmt_mp->width * pix_fmt_mp->height;
		pix_fmt_mp->plane_fmt[0].bytesperline = pix_fmt_mp->width;
		if (pix_fmt_mp->num_planes == 2) {
			pix_fmt_mp->plane_fmt[1].sizeimage =
				(pix_fmt_mp->width * pix_fmt_mp->height) / 2;
			pix_fmt_mp->plane_fmt[1].bytesperline = pix_fmt_mp->width;
		} else {
			pix_fmt_mp->plane_fmt[0].sizeimage +=
				(pix_fmt_mp->width * pix_fmt_mp->height) / 2;
		}
	}

	for (i = 0; i < pix_fmt_mp->num_planes; i++)
		memset(pix_fmt_mp->plane_fmt[i].reserved, 0,
		       sizeof(pix_fmt_mp->plane_fmt[i].reserved));
	pix_fmt_mp->flags = 0;
	memset(pix_fmt_mp->reserved, 0, sizeof(pix_fmt_mp->reserved));
	return 0;
}

static int vidioc_try_fmt_vid_cap_mplane(struct file *file, void *priv,
					 struct v4l2_format *f)
{
	struct mtk_vcodec_ctx *ctx = file_to_ctx(file);
	struct mtk_video_fmt *fmt;

	fmt = mtk_vdec_find_format(ctx, f, MTK_FMT_FRAME);
	if (!fmt && mtk_video_formats[default_cap_fmt_idx].fourcc) {
		f->fmt.pix_mp.pixelformat =
			mtk_video_formats[default_cap_fmt_idx].fourcc;
		fmt = &mtk_video_formats[default_cap_fmt_idx];
	}
	if (!fmt)
		return -EINVAL;
	return vidioc_try_fmt(f, fmt);
}

static int vidioc_try_fmt_vid_out_mplane(struct file *file, void *priv,
					 struct v4l2_format *f)
{
	struct mtk_vcodec_ctx *ctx = file_to_ctx(file);
	struct mtk_video_fmt *fmt;

	fmt = mtk_vdec_find_format(ctx, f, MTK_FMT_DEC);
	if (!fmt && mtk_video_formats[default_out_fmt_idx].fourcc) {
		f->fmt.pix_mp.pixelformat =
			mtk_video_formats[default_out_fmt_idx].fourcc;
		fmt = &mtk_video_formats[default_out_fmt_idx];
	}
	if (!fmt)
		return -EINVAL;
	return vidioc_try_fmt(f, fmt);
}

static int vidioc_vdec_g_selection(struct file *file, void *priv,
				   struct v4l2_selection *s)
{
	struct mtk_vcodec_ctx *ctx = file_to_ctx(file);
	struct mtk_q_data *q_data = &ctx->q_data[MTK_Q_DATA_DST];

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;

	if (ctx->state < MTK_STATE_HEADER) {
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = q_data->visible_width;
		s->r.height = q_data->visible_height;
		return 0;
	}

	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = ctx->picinfo.pic_w;
		s->r.height = ctx->picinfo.pic_h;
		break;
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = ctx->picinfo.buf_w;
		s->r.height = ctx->picinfo.buf_h;
		break;
	case V4L2_SEL_TGT_COMPOSE:
	case V4L2_SEL_TGT_CROP:
		if (vdec_if_get_param(ctx, GET_PARAM_CROP_INFO, &s->r)) {
			s->r.left = 0;
			s->r.top = 0;
			s->r.width = ctx->picinfo.pic_w;
			s->r.height = ctx->picinfo.pic_h;
		}
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int vidioc_vdec_s_selection(struct file *file, void *priv,
				   struct v4l2_selection *s)
{
	struct mtk_vcodec_ctx *ctx = file_to_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;

	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE:
	case V4L2_SEL_TGT_CROP:
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = ctx->picinfo.pic_w;
		s->r.height = ctx->picinfo.pic_h;
		return 0;
	default:
		return -EINVAL;
	}
}

static int vidioc_vdec_s_fmt(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	struct mtk_vcodec_ctx *ctx = file_to_ctx(file);
	struct v4l2_pix_format_mplane *pix_mp = &f->fmt.pix_mp;
	struct mtk_q_data *q_data;
	struct mtk_video_fmt *fmt;
	unsigned long size[2];
	int ret;

	q_data = mtk_vdec_get_q_data(ctx, f->type);
	if (!q_data)
		return -EINVAL;

	/* Fixed stock bug: return -EBUSY immediately when queue is busy */
	if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
	    vb2_is_busy(&ctx->m2m_ctx->out_q_ctx.q))
		return -EBUSY;
	if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE &&
	    vb2_is_busy(&ctx->m2m_ctx->cap_q_ctx.q))
		return -EBUSY;

	fmt = mtk_vdec_find_format(ctx, f,
				   V4L2_TYPE_IS_OUTPUT(f->type) ?
				   MTK_FMT_DEC : MTK_FMT_FRAME);
	if (!fmt) {
		unsigned int idx = V4L2_TYPE_IS_OUTPUT(f->type) ?
				   default_out_fmt_idx : default_cap_fmt_idx;
		if (mtk_video_formats[idx].fourcc) {
			f->fmt.pix_mp.pixelformat = mtk_video_formats[idx].fourcc;
			fmt = &mtk_video_formats[idx];
		}
	}
	if (!fmt)
		return -EINVAL;

	q_data->fmt = fmt;
	vidioc_try_fmt(f, q_data->fmt);

	if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		q_data->sizeimage[0] = pix_mp->plane_fmt[0].sizeimage;
		q_data->coded_width = pix_mp->width;
		q_data->coded_height = pix_mp->height;
		size[0] = pix_mp->width;
		size[1] = pix_mp->height;

		ctx->colorspace = pix_mp->colorspace;
		ctx->ycbcr_enc = pix_mp->ycbcr_enc;
		ctx->quantization = pix_mp->quantization;
		ctx->xfer_func = pix_mp->xfer_func;

		if (ctx->state == MTK_STATE_FREE) {
			ret = vdec_if_init(ctx, q_data->fmt->fourcc);
			v4l2_m2m_set_dst_buffered(ctx->m2m_ctx, ctx->input_driven);
			if (ret) {
				ctx->state = MTK_STATE_ABORT;
				return -EINVAL;
			}
			vdec_if_set_param(ctx, SET_PARAM_FRAME_SIZE, size);
			{
				unsigned int num_planes =
					ctx->q_data[MTK_Q_DATA_DST].fmt ?
					ctx->q_data[MTK_Q_DATA_DST].fmt->num_planes : 1U;
				vdec_if_set_param(ctx, SET_PARAM_FB_NUM_PLANES,
						  &num_planes);
			}
			ctx->state = MTK_STATE_INIT;
		}
	} else {
		unsigned int num_planes = q_data->fmt->num_planes;

		q_data->coded_width = pix_mp->width;
		q_data->coded_height = pix_mp->height;
		q_data->sizeimage[0] = pix_mp->plane_fmt[0].sizeimage;
		q_data->bytesperline[0] = pix_mp->plane_fmt[0].bytesperline;
		if (num_planes > 1) {
			q_data->sizeimage[1] = pix_mp->plane_fmt[1].sizeimage;
			q_data->bytesperline[1] = pix_mp->plane_fmt[1].bytesperline;
		}
		if (ctx->drv_handle)
			vdec_if_set_param(ctx, SET_PARAM_FB_NUM_PLANES,
					  &num_planes);
	}
	return 0;
}

static int vidioc_enum_framesizes(struct file *file, void *priv,
				  struct v4l2_frmsizeenum *fsize)
{
	struct mtk_vcodec_ctx *ctx = file_to_ctx(file);
	unsigned int i;

	if (fsize->index != 0)
		return -EINVAL;

	maybe_invalidate_fmt_cache();
	if (mtk_vdec_framesizes[0].fourcc == 0) {
		if (vdec_if_get_param(ctx, GET_PARAM_CAPABILITY_FRAME_SIZES,
				      &mtk_vdec_framesizes))
			return -EINVAL;
		for (i = 0; i < MTK_MAX_DEC_CODECS_SUPPORT; i++) {
			if (mtk_vdec_framesizes[i].fourcc != 0)
				mtk_vdec_framesizes[i].fourcc =
					mtk_vdec_norm_fourcc(
						mtk_vdec_framesizes[i].fourcc);
		}
	}

	for (i = 0; i < MTK_MAX_DEC_CODECS_SUPPORT &&
	     mtk_vdec_framesizes[i].fourcc != 0; i++) {
		if (fsize->pixel_format != mtk_vdec_framesizes[i].fourcc)
			continue;

		fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
		fsize->reserved[0] = mtk_vdec_framesizes[i].profile;
		fsize->reserved[1] = mtk_vdec_framesizes[i].level;
		fsize->stepwise = mtk_vdec_framesizes[i].stepwise;
		fsize->stepwise.step_width = 1;
		fsize->stepwise.step_height = 1;
		if (ctx->dev->dec_capability & VCODEC_CAPABILITY_4K_DISABLED) {
			fsize->stepwise.max_width = fsize->stepwise.max_width ?
				min_t(u32, fsize->stepwise.max_width,
				      MTK_VDEC_MAX_W) : MTK_VDEC_MAX_W;
			fsize->stepwise.max_height = fsize->stepwise.max_height ?
				min_t(u32, fsize->stepwise.max_height,
				      MTK_VDEC_MAX_H) : MTK_VDEC_MAX_H;
		} else {
			fsize->stepwise.max_width = VCODEC_DEC_4K_CODED_WIDTH;
			fsize->stepwise.max_height = VCODEC_DEC_4K_CODED_HEIGHT;
		}
		return 0;
	}
	return -EINVAL;
}

static int vidioc_enum_fmt(struct mtk_vcodec_ctx *ctx, struct v4l2_fmtdesc *f,
			   bool output_queue)
{
	unsigned int i, j = 0;

	for (i = 0; i < MTK_MAX_DEC_CODECS_SUPPORT &&
	     mtk_video_formats[i].fourcc != 0; i++) {
		if (output_queue && mtk_video_formats[i].type != MTK_FMT_DEC)
			continue;
		if (!output_queue && mtk_video_formats[i].type != MTK_FMT_FRAME)
			continue;
		if (j == f->index)
			break;
		j++;
	}

	if (i == MTK_MAX_DEC_CODECS_SUPPORT || !mtk_video_formats[i].fourcc)
		return -EINVAL;

	f->pixelformat = mtk_video_formats[i].fourcc;
	if (!mtk_vdec_is_std_fourcc(f->pixelformat))
		snprintf(f->description, sizeof(f->description),
			 "MediaTek %.4s", (const char *)&f->pixelformat);
	f->flags = 0;
	memset(f->reserved, 0, sizeof(f->reserved));

	/* Fixed stock bug: compressed flag belongs on DEC (OUTPUT) formats */
	if (mtk_video_formats[i].type == MTK_FMT_DEC)
		f->flags |= V4L2_FMT_FLAG_COMPRESSED;
	return 0;
}

static int vidioc_vdec_enum_fmt_vid_cap_mplane(struct file *file, void *priv,
					       struct v4l2_fmtdesc *f)
{
	return vidioc_enum_fmt(file_to_ctx(file), f, false);
}

static int vidioc_vdec_enum_fmt_vid_out_mplane(struct file *file, void *priv,
					       struct v4l2_fmtdesc *f)
{
	return vidioc_enum_fmt(file_to_ctx(file), f, true);
}

static int vidioc_vdec_g_fmt(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	struct mtk_vcodec_ctx *ctx = file_to_ctx(file);
	struct v4l2_pix_format_mplane *pix_mp = &f->fmt.pix_mp;
	struct mtk_q_data *q_data = mtk_vdec_get_q_data(ctx, f->type);
	unsigned int i;

	if (!q_data || !q_data->fmt)
		return -EINVAL;

	pix_mp->field = V4L2_FIELD_NONE;
	pix_mp->colorspace = ctx->colorspace;
	pix_mp->ycbcr_enc = ctx->ycbcr_enc;
	pix_mp->quantization = ctx->quantization;
	pix_mp->xfer_func = ctx->xfer_func;

	if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE &&
	    ctx->state >= MTK_STATE_HEADER) {
		q_data->fmt = mtk_find_fmt_by_pixel(ctx->picinfo.fourcc);
		q_data->coded_width = ctx->picinfo.buf_w;
		q_data->coded_height = ctx->picinfo.buf_h;
		pix_mp->width = q_data->coded_width;
		pix_mp->height = q_data->coded_height;
		pix_mp->num_planes = q_data->fmt->num_planes;
		pix_mp->pixelformat = q_data->fmt->fourcc;
		for (i = 0; i < pix_mp->num_planes; i++) {
			unsigned int sz = ctx->picinfo.fb_sz[i];

			if (!sz) {
				sz = q_data->coded_width * q_data->coded_height;
				if (pix_mp->num_planes == 1)
					sz = sz * 3 / 2;
				else if (i == 1)
					sz /= 2;
			}
			q_data->sizeimage[i] = sz;
			q_data->bytesperline[i] = ctx->picinfo.buf_w;
			pix_mp->plane_fmt[i].bytesperline = q_data->bytesperline[i];
			pix_mp->plane_fmt[i].sizeimage = q_data->sizeimage[i];
		}
	} else if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		pix_mp->width = q_data->visible_width;
		pix_mp->height = q_data->visible_height;
		pix_mp->plane_fmt[0].bytesperline = q_data->bytesperline[0];
		pix_mp->plane_fmt[0].sizeimage = q_data->sizeimage[0];
		pix_mp->pixelformat = q_data->fmt->fourcc;
		pix_mp->num_planes = q_data->fmt->num_planes;
	} else {
		pix_mp->width = q_data->coded_width;
		pix_mp->height = q_data->coded_height;
		pix_mp->num_planes = q_data->fmt->num_planes;
		pix_mp->pixelformat = q_data->fmt->fourcc;
		for (i = 0; i < pix_mp->num_planes; i++) {
			pix_mp->plane_fmt[i].bytesperline = q_data->bytesperline[i];
			pix_mp->plane_fmt[i].sizeimage = q_data->sizeimage[i];
		}
	}
	return 0;
}

static int vb2ops_vdec_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
				   unsigned int *nplanes, unsigned int sizes[],
				   struct device *alloc_devs[])
{
	struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(vq);
	struct mtk_q_data *q_data = mtk_vdec_get_q_data(ctx, vq->type);
	unsigned int i;

	if (!q_data || !q_data->fmt)
		return -EINVAL;

	if (*nplanes) {
		for (i = 0; i < *nplanes; i++) {
			if (sizes[i] < q_data->sizeimage[i])
				return -EINVAL;
		}
	} else {
		*nplanes = (vq->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) ?
			   q_data->fmt->num_planes : 1;
		for (i = 0; i < *nplanes; i++)
			sizes[i] = q_data->sizeimage[i];
	}
	return 0;
}

static void mtk_vdec_release_vpud_buf(struct mtk_video_dec_buf *buf)
{
	if (buf->vpud_dmabuf) {
		mtk_vcu_ion_unregister_dmabuf(buf->vpud_dmabuf);
		dma_buf_put(buf->vpud_dmabuf);
	}
	buf->vpud_dmabuf = NULL;
	buf->vpud_iova = 0;
	buf->vpud_size = 0;
	buf->vpud_y_sz = 0;
	buf->vpud_va = NULL;
	buf->staging_copy = false;
}

int mtk_vdec_ensure_vpud_buf(struct mtk_vcodec_ctx *ctx,
			     struct mtk_video_dec_buf *buf)
{
	struct vb2_buffer *vb = &buf->vb.vb2_buf;
	struct dma_buf *dbuf = NULL;
	dma_addr_t iova = 0;
	size_t y_sz, c_sz, need_sz, total_sz = 0;
	void *va = NULL;
	bool staging = false;

	y_sz = ctx->picinfo.fb_sz[0] ?: vb->planes[0].length;
	c_sz = ctx->picinfo.fb_sz[1] ?:
	       (vb->num_planes > 1 ? vb->planes[1].length : 0);
	need_sz = y_sz + c_sz;
	if (!y_sz || need_sz < y_sz)
		return -EINVAL;

	if (buf->vpud_dmabuf && buf->vpud_y_sz == y_sz &&
	    buf->vpud_size >= need_sz)
		return 0;

	mtk_vdec_release_vpud_buf(buf);

	dbuf = mtk_vdec_cap_export_vpud_dmabuf(vb, y_sz, need_sz,
					       &iova, &total_sz);
	if (!dbuf && vb->memory == VB2_MEMORY_DMABUF && vb->num_planes == 2 &&
	    vb->planes[0].dbuf && vb->planes[0].dbuf_mapped &&
	    vb->planes[1].dbuf_mapped && vb->planes[0].dbuf->size >= need_sz) {
		dma_addr_t y_dma = vb2_dma_contig_plane_dma_addr(vb, 0);
		dma_addr_t c_dma = vb2_dma_contig_plane_dma_addr(vb, 1);

		if (c_dma == y_dma + y_sz) {
			get_dma_buf(vb->planes[0].dbuf);
			dbuf = vb->planes[0].dbuf;
			iova = y_dma;
			total_sz = dbuf->size;
		}
	}
	if (!dbuf) {
		dbuf = mtk_vdec_cap_alloc_staging_dmabuf(
			&ctx->dev->plat_dev->dev, need_sz,
			&iova, &total_sz, &va);
		if (!dbuf)
			return -ENOMEM;
		staging = true;
	}

	if (mtk_vcu_ion_register_dmabuf(dbuf, iova, total_sz)) {
		dma_buf_put(dbuf);
		return -ENOMEM;
	}

	buf->vpud_dmabuf = dbuf;
	buf->vpud_iova = iova;
	buf->vpud_size = total_sz;
	buf->vpud_y_sz = y_sz;
	buf->vpud_va = va;
	buf->staging_copy = staging;
	return 0;
}

static int vb2ops_vdec_buf_init(struct vb2_buffer *vb)
{
	struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vb2_v4l2 = to_vb2_v4l2_buffer(vb);
	struct mtk_video_dec_buf *buf =
		container_of(vb2_v4l2, struct mtk_video_dec_buf, vb);
	unsigned int i;

	if (vb->vb2_queue->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
		if (!buf->used) {
			buf->ready_to_display = false;
			buf->queued_in_v4l2 = false;
		}
		for (i = 0; i < VIDEO_MAX_PLANES; i++) {
			buf->frame_buffer.fb_base[i].buf_fd = -1;
			buf->plane_dmabuf[i] = NULL;
			buf->reg_dmabuf[i] = NULL;
		}
		if (vb->memory == VB2_MEMORY_MMAP)
			return mtk_vdec_ensure_vpud_buf(ctx, buf);
		return 0;
	}

	/*
	 * V4L2_MEMORY_MMAP leaves vb->planes[i].dbuf == NULL. Export a dma_buf
	 * via get_dmabuf() and register (dbuf, iova, len) so vpud always gets
	 * valid dma-buf fds and IOVAs via /dev/ion compat.
	 */
	for (i = 0; i < vb->num_planes; i++) {
		struct dma_buf *dbuf = vb->planes[i].dbuf;

		buf->plane_dmabuf[i] = NULL;
		buf->reg_dmabuf[i] = NULL;
		if (!dbuf && vb->vb2_queue->mem_ops->get_dmabuf) {
			dbuf = vb->vb2_queue->mem_ops->get_dmabuf(
				vb, vb->planes[i].mem_priv, O_RDWR);
			if (IS_ERR_OR_NULL(dbuf)) {
				mtk_v4l2_err("get_dmabuf plane %u failed", i);
				return dbuf ? PTR_ERR(dbuf) : -EINVAL;
			}
			buf->plane_dmabuf[i] = dbuf;
		}
		if (dbuf) {
			dma_addr_t iova = vb2_dma_contig_plane_dma_addr(vb, i);

			mtk_vcu_ion_register_dmabuf(dbuf, iova,
						    vb2_plane_size(vb, i));
			buf->reg_dmabuf[i] = dbuf;
		}
	}
	return 0;
}

static void vb2ops_vdec_buf_cleanup(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vb2_v4l2 = to_vb2_v4l2_buffer(vb);
	struct mtk_video_dec_buf *buf =
		container_of(vb2_v4l2, struct mtk_video_dec_buf, vb);
	unsigned int i;

	mtk_vdec_release_vpud_buf(buf);
	for (i = 0; i < VIDEO_MAX_PLANES; i++) {
		if (buf->reg_dmabuf[i]) {
			mtk_vcu_ion_unregister_dmabuf(buf->reg_dmabuf[i]);
			buf->reg_dmabuf[i] = NULL;
		}
		if (buf->plane_dmabuf[i]) {
			dma_buf_put(buf->plane_dmabuf[i]);
			buf->plane_dmabuf[i] = NULL;
		}
	}
}

static int vb2ops_vdec_buf_prepare(struct vb2_buffer *vb)
{
	struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_video_dec_buf *mtkbuf =
		container_of(to_vb2_v4l2_buffer(vb), struct mtk_video_dec_buf, vb);
	struct mtk_q_data *q_data = mtk_vdec_get_q_data(ctx, vb->vb2_queue->type);
	unsigned int i;

	for (i = 0; i < q_data->fmt->num_planes; i++) {
		if (vb2_plane_size(vb, i) < q_data->sizeimage[i])
			mtk_v4l2_debug(1, "plane %u size %lu < %u",
				       i, vb2_plane_size(vb, i),
				       q_data->sizeimage[i]);
	}

	if (vb->vb2_queue->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
		if (mtkbuf->general_user_fd > -1) {
			struct dma_buf_attachment *att;
			struct sg_table *sgt;

			mtkbuf->frame_buffer.dma_general_buf =
				dma_buf_get(mtkbuf->general_user_fd);
			if (IS_ERR(mtkbuf->frame_buffer.dma_general_buf)) {
				mtkbuf->frame_buffer.dma_general_buf = NULL;
				mtk_vdec_queue_error_event(ctx);
				return -EINVAL;
			}
			att = dma_buf_attach(mtkbuf->frame_buffer.dma_general_buf,
					     &ctx->dev->plat_dev->dev);
			if (!IS_ERR(att)) {
				sgt = dma_buf_map_sgt_unlocked(att,
							       DMA_TO_DEVICE);
				if (!IS_ERR(sgt)) {
					mtkbuf->frame_buffer.dma_general_addr =
						sg_dma_address(sgt->sgl);
					dma_buf_unmap_sgt_unlocked(att, sgt,
								   DMA_TO_DEVICE);
				}
				dma_buf_detach(mtkbuf->frame_buffer.dma_general_buf,
					       att);
			}
		} else {
			mtkbuf->frame_buffer.dma_general_buf = NULL;
		}
	}
	return 0;
}

static void vb2ops_vdec_buf_queue(struct vb2_buffer *vb)
{
	struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vb2_v4l2 = to_vb2_v4l2_buffer(vb);
	struct mtk_video_dec_buf *buf =
		container_of(vb2_v4l2, struct mtk_video_dec_buf, vb);
	struct mtk_color_desc color_desc = { .is_hdr = 0 };
	struct vb2_buffer *src_buf;
	struct vb2_v4l2_buffer *src_vb;
	struct vb2_queue *dst_vq;
	struct mtk_vcodec_mem *src_mem;
	struct mtk_q_data *dst_q_data;
	unsigned long frame_size[2];
	unsigned int src_chg = 0, dpbsize = 1, i;
	bool res_chg, mtk_vcodec_unsupport, need_seq_header;
	int ret;

	if (vb->vb2_queue->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		mutex_lock(&ctx->buf_lock);
		if (!buf->used) {
			v4l2_m2m_buf_queue_check(ctx->m2m_ctx, vb2_v4l2);
			buf->queued_in_vb2 = true;
		} else {
			buf->queued_in_vb2 = false;
		}
		buf->queued_in_v4l2 = true;
		buf->ready_to_display = false;
		mutex_unlock(&ctx->buf_lock);
		if (ctx->input_driven)
			wake_up(&ctx->fm_wq);
		return;
	}

	v4l2_m2m_buf_queue_check(ctx->m2m_ctx, vb2_v4l2);
	if (ctx->state != MTK_STATE_INIT)
		return;

	src_vb = v4l2_m2m_next_src_buf(ctx->m2m_ctx);
	if (!src_vb || src_vb == &ctx->dec_flush_buf->vb)
		return;
	src_buf = &src_vb->vb2_buf;

	src_mem = &buf->bs_buffer;
	src_mem->va = vb2_plane_vaddr(src_buf, 0);
	src_mem->dma_addr = vb2_dma_contig_plane_dma_addr(src_buf, 0);
	src_mem->size = src_buf->planes[0].bytesused;
	src_mem->length = src_buf->planes[0].length;
	src_mem->dmabuf = src_buf->planes[0].dbuf ?: buf->plane_dmabuf[0];
	src_mem->flags = vb2_v4l2->flags;
	src_mem->index = vb->index;
	src_mem->buf_fd = -1;

	frame_size[0] = ctx->dec_params.frame_size_width;
	frame_size[1] = ctx->dec_params.frame_size_height;
	vdec_if_set_param(ctx, SET_PARAM_FRAME_SIZE, frame_size);

	ret = vdec_if_decode(ctx, src_mem, NULL, &src_chg);
	mtk_vdec_set_param(ctx);

	res_chg = (src_chg & VDEC_RES_CHANGE) != 0U;
	mtk_vcodec_unsupport = (src_chg & VDEC_HW_NOT_SUPPORT) != 0U;
	need_seq_header = (src_chg & VDEC_NEED_SEQ_HEADER) != 0U;

	if (ret || !res_chg || mtk_vcodec_unsupport || need_seq_header) {
		int last_frame_type = buf->lastframe;

		src_vb = v4l2_m2m_src_buf_remove(ctx->m2m_ctx);
		if (src_vb)
			v4l2_m2m_buf_done(src_vb, VB2_BUF_STATE_DONE);
		if (need_seq_header)
			mtk_vdec_queue_noseqheader_event(ctx);
		else if (mtk_vcodec_unsupport || last_frame_type != NON_EOS)
			mtk_vdec_queue_error_event(ctx);
		return;
	}

	if (vdec_if_get_param(ctx, GET_PARAM_PIC_INFO,
			      &ctx->last_decoded_picinfo)) {
		src_vb = v4l2_m2m_src_buf_remove(ctx->m2m_ctx);
		if (src_vb)
			v4l2_m2m_buf_done(src_vb, VB2_BUF_STATE_ERROR);
		mtk_vdec_queue_error_event(ctx);
		return;
	}
	if (ctx->last_decoded_picinfo.fourcc != V4L2_PIX_FMT_MM21) {
		mtk_v4l2_err("[%d] unsupported capture format %.4s (expected MM21)",
			     ctx->id,
			     (const char *)&ctx->last_decoded_picinfo.fourcc);
		src_vb = v4l2_m2m_src_buf_remove(ctx->m2m_ctx);
		if (src_vb)
			v4l2_m2m_buf_done(src_vb, VB2_BUF_STATE_ERROR);
		mtk_vdec_queue_error_event(ctx);
		return;
	}

	dst_q_data = &ctx->q_data[MTK_Q_DATA_DST];
	dst_q_data->fmt = mtk_find_fmt_by_pixel(ctx->last_decoded_picinfo.fourcc);
	{
		unsigned int num_planes = dst_q_data->fmt->num_planes;

		vdec_if_set_param(ctx, SET_PARAM_FB_NUM_PLANES, &num_planes);
	}
	for (i = 0; i < dst_q_data->fmt->num_planes; i++) {
		unsigned int sz = ctx->last_decoded_picinfo.fb_sz[i];

		if (!sz) {
			sz = ctx->last_decoded_picinfo.buf_w *
			     ctx->last_decoded_picinfo.buf_h;
			if (dst_q_data->fmt->num_planes == 1)
				sz = sz * 3 / 2;
			else if (i == 1)
				sz /= 2;
		}
		dst_q_data->sizeimage[i] = sz;
		dst_q_data->bytesperline[i] = ctx->last_decoded_picinfo.buf_w;
	}

	vdec_if_get_param(ctx, GET_PARAM_DPB_SIZE, &dpbsize);
	ctx->last_dpb_size = dpbsize;

	if (vdec_if_get_param(ctx, GET_PARAM_COLOR_DESC, &color_desc) == 0)
		ctx->last_is_hdr = color_desc.is_hdr;

	dst_vq = v4l2_m2m_get_vq(ctx->m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	if (!vb2_is_streaming(dst_vq)) {
		ctx->picinfo = ctx->last_decoded_picinfo;
		ctx->dpb_size = dpbsize;
		ctx->is_hdr = color_desc.is_hdr;
	}
	ctx->state = MTK_STATE_HEADER;

	if (res_chg) {
		struct vb2_v4l2_buffer *dst_vb;

		mtk_vdec_queue_res_chg_event(ctx);
		while ((dst_vb = v4l2_m2m_dst_buf_remove(ctx->m2m_ctx))) {
			for (i = 0; i < dst_vb->vb2_buf.num_planes; i++)
				vb2_set_plane_payload(&dst_vb->vb2_buf, i, 0);
			v4l2_m2m_buf_done(dst_vb, VB2_BUF_STATE_ERROR);
		}
	}
}

static void vb2ops_vdec_buf_finish(struct vb2_buffer *vb)
{
	struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_video_dec_buf *buf =
		container_of(to_vb2_v4l2_buffer(vb), struct mtk_video_dec_buf, vb);

	if (vb->vb2_queue->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
		return;

	mutex_lock(&ctx->buf_lock);
	buf->queued_in_v4l2 = false;
	buf->queued_in_vb2 = false;
	mutex_unlock(&ctx->buf_lock);

	if (buf->frame_buffer.dma_general_buf) {
		dma_buf_put(buf->frame_buffer.dma_general_buf);
		buf->frame_buffer.dma_general_buf = NULL;
	}
}

static int vb2ops_vdec_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(q);
	unsigned long total_frame_bufq_count;

	(void)count;
	if (ctx->state == MTK_STATE_FLUSH)
		ctx->state = MTK_STATE_HEADER;

	if (q->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE && ctx->drv_handle) {
		total_frame_bufq_count = vb2_get_num_buffers(q);
		vdec_if_set_param(ctx, SET_PARAM_TOTAL_FRAME_BUFQ_COUNT,
				  &total_frame_bufq_count);
	}
	if (ctx->drv_handle)
		mtk_vdec_set_param(ctx);
	return 0;
}

static void vb2ops_vdec_stop_streaming(struct vb2_queue *q)
{
	struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *src_vb, *dst_vb;
	struct mtk_video_dec_buf *buf_info;
	struct vb2_buffer *vb;
	bool need_flush;
	unsigned int i, j, num_bufs;

	/*
	 * Transition to FLUSH and wake fm_wq before taking worker_lock so an
	 * active GET_FRAME_BUFFER (0xC001) wait inside vpud unwinds promptly.
	 */
	need_flush = (ctx->state >= MTK_STATE_HEADER &&
		      ctx->state != MTK_STATE_ABORT);
	if (need_flush) {
		ctx->state = MTK_STATE_FLUSH;
		if (ctx->input_driven)
			wake_up(&ctx->fm_wq);
	}

	mutex_lock(&ctx->worker_lock);
	num_bufs = vb2_get_num_buffers(q);

	if (q->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		if (need_flush)
			mtk_vdec_flush_decoder(ctx);
		while ((src_vb = v4l2_m2m_src_buf_remove(ctx->m2m_ctx))) {
			buf_info = container_of(src_vb,
						struct mtk_video_dec_buf, vb);
			buf_info->used = false;
			buf_info->lastframe = NON_EOS;
			if (src_vb != &ctx->dec_flush_buf->vb)
				v4l2_m2m_buf_done(src_vb, VB2_BUF_STATE_ERROR);
		}
		for (i = 0; i < num_bufs; i++) {
			vb = vb2_get_buffer(q, i);
			if (!vb || vb->state != VB2_BUF_STATE_ACTIVE)
				continue;
			buf_info = container_of(to_vb2_v4l2_buffer(vb),
						struct mtk_video_dec_buf, vb);
			buf_info->used = false;
			buf_info->lastframe = NON_EOS;
			vb2_buffer_done(vb, VB2_BUF_STATE_ERROR);
		}
		mutex_unlock(&ctx->worker_lock);
		return;
	}

	if (need_flush) {
		ctx->picinfo = ctx->last_decoded_picinfo;
		ctx->dpb_size = ctx->last_dpb_size;
		ctx->is_hdr = ctx->last_is_hdr;
		mtk_vdec_flush_decoder(ctx);
	}

	while ((dst_vb = v4l2_m2m_dst_buf_remove(ctx->m2m_ctx))) {
		buf_info = container_of(dst_vb, struct mtk_video_dec_buf, vb);
		mutex_lock(&ctx->buf_lock);
		buf_info->used = false;
		buf_info->ready_to_display = false;
		buf_info->queued_in_vb2 = false;
		buf_info->queued_in_v4l2 = false;
		mutex_unlock(&ctx->buf_lock);
		for (j = 0; j < dst_vb->vb2_buf.num_planes; j++)
			vb2_set_plane_payload(&dst_vb->vb2_buf, j, 0);
		v4l2_m2m_buf_done(dst_vb, VB2_BUF_STATE_ERROR);
	}
	for (i = 0; i < num_bufs; i++) {
		vb = vb2_get_buffer(q, i);
		if (!vb || vb->state != VB2_BUF_STATE_ACTIVE)
			continue;
		buf_info = container_of(to_vb2_v4l2_buffer(vb),
					struct mtk_video_dec_buf, vb);
		mutex_lock(&ctx->buf_lock);
		buf_info->used = false;
		buf_info->ready_to_display = false;
		buf_info->queued_in_vb2 = false;
		buf_info->queued_in_v4l2 = false;
		mutex_unlock(&ctx->buf_lock);
		for (j = 0; j < vb->num_planes; j++)
			vb2_set_plane_payload(vb, j, 0);
		vb2_buffer_done(vb, VB2_BUF_STATE_ERROR);
	}
	mutex_unlock(&ctx->worker_lock);
}

static void m2mops_vdec_device_run(void *priv)
{
	struct mtk_vcodec_ctx *ctx = priv;

	queue_work(ctx->dev->decode_workqueue, &ctx->decode_work);
}

static int m2mops_vdec_job_ready(void *m2m_priv)
{
	struct mtk_vcodec_ctx *ctx = m2m_priv;

	if (ctx->state != MTK_STATE_HEADER)
		return 0;
	if (ctx->last_decoded_picinfo.pic_w != ctx->picinfo.pic_w ||
	    ctx->last_decoded_picinfo.pic_h != ctx->picinfo.pic_h ||
	    ctx->last_dpb_size != ctx->dpb_size ||
	    ctx->last_is_hdr != ctx->is_hdr)
		return 0;
	return 1;
}

static void m2mops_vdec_job_abort(void *priv)
{
	struct mtk_vcodec_ctx *ctx = priv;

	ctx->state = MTK_STATE_ABORT;
}

static int mtk_vdec_g_v_ctrl(struct v4l2_ctrl *ctrl)
{
	struct mtk_vcodec_ctx *ctx = ctrl_to_ctx(ctrl);

	switch (ctrl->id) {
	case V4L2_CID_MIN_BUFFERS_FOR_CAPTURE:
		ctrl->val = (ctx->state >= MTK_STATE_HEADER) ? ctx->dpb_size : 0;
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct v4l2_ctrl_ops mtk_vcodec_dec_ctrl_ops = {
	.g_volatile_ctrl = mtk_vdec_g_v_ctrl,
};

int mtk_vcodec_dec_ctrls_setup(struct mtk_vcodec_ctx *ctx)
{
	struct v4l2_ctrl *ctrl;

	v4l2_ctrl_handler_init(&ctx->ctrl_hdl, MTK_MAX_CTRLS_HINT);
	ctrl = v4l2_ctrl_new_std(&ctx->ctrl_hdl, &mtk_vcodec_dec_ctrl_ops,
				 V4L2_CID_MIN_BUFFERS_FOR_CAPTURE,
				 0, 32, 1, 1);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_VOLATILE;

	if (ctx->ctrl_hdl.error)
		return ctx->ctrl_hdl.error;

	v4l2_ctrl_handler_setup(&ctx->ctrl_hdl);
	return 0;
}

const struct v4l2_m2m_ops mtk_vdec_m2m_ops = {
	.device_run = m2mops_vdec_device_run,
	.job_ready = m2mops_vdec_job_ready,
	.job_abort = m2mops_vdec_job_abort,
};

static const struct vb2_ops mtk_vdec_vb2_ops = {
	.queue_setup = vb2ops_vdec_queue_setup,
	.buf_init = vb2ops_vdec_buf_init,
	.buf_cleanup = vb2ops_vdec_buf_cleanup,
	.buf_prepare = vb2ops_vdec_buf_prepare,
	.buf_queue = vb2ops_vdec_buf_queue,
	.buf_finish = vb2ops_vdec_buf_finish,
	.start_streaming = vb2ops_vdec_start_streaming,
	.stop_streaming = vb2ops_vdec_stop_streaming,
};

const struct v4l2_ioctl_ops mtk_vdec_ioctl_ops = {
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,

	.vidioc_qbuf = vidioc_vdec_qbuf,
	.vidioc_dqbuf = vidioc_vdec_dqbuf,

	.vidioc_try_fmt_vid_cap_mplane = vidioc_try_fmt_vid_cap_mplane,
	.vidioc_try_fmt_vid_out_mplane = vidioc_try_fmt_vid_out_mplane,
	.vidioc_s_fmt_vid_cap_mplane = vidioc_vdec_s_fmt,
	.vidioc_s_fmt_vid_out_mplane = vidioc_vdec_s_fmt,
	.vidioc_g_fmt_vid_cap_mplane = vidioc_vdec_g_fmt,
	.vidioc_g_fmt_vid_out_mplane = vidioc_vdec_g_fmt,
	.vidioc_enum_fmt_vid_cap = vidioc_vdec_enum_fmt_vid_cap_mplane,
	.vidioc_enum_fmt_vid_out = vidioc_vdec_enum_fmt_vid_out_mplane,
	.vidioc_enum_framesizes = vidioc_enum_framesizes,

	.vidioc_querycap = vidioc_vdec_querycap,
	.vidioc_subscribe_event = vidioc_vdec_subscribe_evt,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
	.vidioc_g_selection = vidioc_vdec_g_selection,
	.vidioc_s_selection = vidioc_vdec_s_selection,

	.vidioc_decoder_cmd = vidioc_decoder_cmd,
	.vidioc_try_decoder_cmd = vidioc_try_decoder_cmd,
};

int mtk_vcodec_dec_queue_init(void *priv, struct vb2_queue *src_vq,
			      struct vb2_queue *dst_vq)
{
	struct mtk_vcodec_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_DMABUF | VB2_MMAP;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct mtk_video_dec_buf);
	src_vq->ops = &mtk_vdec_vb2_ops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->dev->dev_mutex;
	src_vq->dev = &ctx->dev->plat_dev->dev;
	src_vq->allow_zero_bytesused = 1;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_DMABUF | VB2_MMAP;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct mtk_video_dec_buf);
	dst_vq->ops = &mtk_vdec_vb2_ops;
	dst_vq->mem_ops = &mtk_vdec_cap_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->dev->dev_mutex;
	dst_vq->dev = &ctx->dev->plat_dev->dev;
	dst_vq->allow_zero_bytesused = 1;

	ret = vb2_queue_init(dst_vq);
	if (ret)
		vb2_queue_release(src_vq);
	return ret;
}
