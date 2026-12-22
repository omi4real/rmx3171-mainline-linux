// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2016 MediaTek Inc.
 * Adapted for mainline Linux 7.4 on MT6768/MT6769Z:
 * - Stages dma-buf fds into vcu_ipi_send_with_fds() and closes via
 *   vcu_queue_close_fd_in_vpud() so vpud's files_struct is never touched
 *   from another task.
 * - Replaces removed struct v4l2_crop with struct v4l2_rect.
 */

#include <linux/module.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "mtk_vcodec_dec.h"
#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_intr.h"
#include "vdec_drv_base.h"
#include "vdec_drv_if.h"
#include "vdec_vcu_if.h"

static void put_fb_to_free(struct vdec_inst *inst, struct vdec_fb *fb)
{
	struct ring_fb_list *list;

	if (!fb || !inst->vsi)
		return;

	list = &inst->vsi->list_free;
	if (list->count == DEC_MAX_FB_NUM) {
		mtk_vcodec_err(inst, "[FB] put fb free_list full");
		return;
	}

	list->fb_list[list->write_idx].vdec_fb_va = (u64)(uintptr_t)fb;
	list->write_idx = (list->write_idx == DEC_MAX_FB_NUM - 1U) ?
			  0U : list->write_idx + 1U;
	list->count++;
}

static void get_pic_info(struct vdec_inst *inst, struct vdec_pic_info *pic)
{
	if (!inst || !inst->vsi)
		return;
	memcpy(pic, &inst->vsi->pic, sizeof(*pic));
}

static void get_crop_info(struct vdec_inst *inst, struct v4l2_rect *r)
{
	if (!inst || !inst->vsi)
		return;
	*r = inst->vsi->crop;
}

static void get_dpb_size(struct vdec_inst *inst, unsigned int *dpb_sz)
{
	if (!inst || !inst->vsi)
		return;
	*dpb_sz = inst->vsi->dec.dpb_sz + 1U;
}

static int vdec_init(struct mtk_vcodec_ctx *ctx, unsigned long *h_vdec)
{
	struct vdec_inst *inst;
	int err = -EINVAL;

	if (!ctx)
		return -EINVAL;

	inst = kzalloc(sizeof(*inst), GFP_KERNEL);
	if (!inst)
		return -ENOMEM;

	inst->ctx = ctx;

	switch (ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc) {
	case V4L2_PIX_FMT_H264:
		inst->vcu.id = IPI_VDEC_H264;
		break;
	case V4L2_PIX_FMT_H265:
		inst->vcu.id = IPI_VDEC_H265;
		break;
	case V4L2_PIX_FMT_HEIF:
		inst->vcu.id = IPI_VDEC_HEIF;
		break;
	case V4L2_PIX_FMT_VP8:
		inst->vcu.id = IPI_VDEC_VP8;
		break;
	case V4L2_PIX_FMT_VP9:
		inst->vcu.id = IPI_VDEC_VP9;
		break;
	case V4L2_PIX_FMT_MPEG4:
		inst->vcu.id = IPI_VDEC_MPEG4;
		break;
	case V4L2_PIX_FMT_H263:
		inst->vcu.id = IPI_VDEC_H263;
		break;
	case V4L2_PIX_FMT_S263:
		inst->vcu.id = IPI_VDEC_S263;
		break;
#ifdef V4L2_PIX_FMT_XVID
	case V4L2_PIX_FMT_XVID:
		inst->vcu.id = IPI_VDEC_XVID;
		break;
#endif
	case V4L2_PIX_FMT_MPEG1:
	case V4L2_PIX_FMT_MPEG2:
		inst->vcu.id = IPI_VDEC_MPEG12;
		break;
	case V4L2_PIX_FMT_WMV1:
	case V4L2_PIX_FMT_WMV2:
	case V4L2_PIX_FMT_WMV3:
	case V4L2_PIX_FMT_WMVA:
	case V4L2_PIX_FMT_WVC1:
		inst->vcu.id = IPI_VDEC_WMV;
		break;
#ifdef V4L2_PIX_FMT_RV30
	case V4L2_PIX_FMT_RV30:
		inst->vcu.id = IPI_VDEC_RV30;
		break;
#endif
#ifdef V4L2_PIX_FMT_RV40
	case V4L2_PIX_FMT_RV40:
		inst->vcu.id = IPI_VDEC_RV40;
		break;
#endif
#ifdef V4L2_PIX_FMT_AV1
	case V4L2_PIX_FMT_AV1:
		inst->vcu.id = IPI_VDEC_AV1;
		break;
#endif
	default:
		mtk_vcodec_err(inst, "unsupported fourcc 0x%x",
			       ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc);
		goto err_free;
	}

	inst->vcu.dev = vcu_get_plat_device(ctx->dev->plat_dev);
	if (!inst->vcu.dev) {
		err = -EPROBE_DEFER;
		goto err_free;
	}

	inst->vcu.ctx = ctx;
	inst->vcu.handler = vcu_dec_ipi_handler;

	err = vcu_dec_init(&inst->vcu);
	if (err) {
		mtk_vcodec_err(inst, "vcu_dec_init failed: %d", err);
		goto err_free;
	}

	inst->vsi = inst->vcu.vsi;
	if (!inst->vsi) {
		err = -EIO;
		goto err_free;
	}
	ctx->input_driven = inst->vsi->input_driven;
	*h_vdec = (unsigned long)inst;
	return 0;

err_free:
	kfree(inst);
	*h_vdec = 0;
	return err;
}

static void vdec_deinit(unsigned long h_vdec)
{
	struct vdec_inst *inst = (struct vdec_inst *)h_vdec;

	if (!inst)
		return;
	vcu_dec_deinit(&inst->vcu);
	kfree(inst);
}

static int vdec_decode(unsigned long h_vdec, struct mtk_vcodec_mem *bs,
		       struct vdec_fb *fb, unsigned int *src_chg)
{
	struct vdec_inst *inst = (struct vdec_inst *)h_vdec;
	struct vdec_vcu_inst *vcu = &inst->vcu;
	struct vcu_pending_fd fds[VCU_MAX_PENDING_FDS];
	unsigned int num_fds = 0;
	unsigned int data[3];
	unsigned int num_planes, i;
	unsigned int *errormap_info;
	int ret;

	if (!inst->vsi)
		return -EIO;

	/* bs NULL means flush decoder */
	if (!bs)
		return vcu_dec_reset(vcu);

	num_planes = fb ? min_t(unsigned int, inst->vsi->dec.fb_num_planes,
				VIDEO_MAX_PLANES) : 0U;

	inst->vsi->dec.vdec_bs_va = (u64)(uintptr_t)bs;
	inst->vsi->dec.bs_dma = (u64)bs->dma_addr;
	inst->vsi->dec.bs_fd = 0;
	bs->buf_fd = -1;

	if (bs->dmabuf && num_fds < VCU_MAX_PENDING_FDS) {
		fds[num_fds].dmabuf = bs->dmabuf;
		fds[num_fds].dma_addr = bs->dma_addr;
		fds[num_fds].size = bs->length;
		fds[num_fds].target_fd_slot = &inst->vsi->dec.bs_fd;
		fds[num_fds].target_fd_s32 = NULL;
		fds[num_fds].save_buf_fd = &bs->buf_fd;
		fds[num_fds].save_buf_fd_s32 = NULL;
		num_fds++;
	}

	inst->vsi->dec.vdec_fb_va = 0;
	if (fb) {
		inst->vsi->dec.vdec_fb_va = (u64)(uintptr_t)fb;
		inst->vsi->dec.index = fb->index;
		for (i = 0; i < num_planes; i++) {
			inst->vsi->dec.fb_dma[i] = (u64)fb->fb_base[i].dma_addr;
			inst->vsi->dec.fb_fd[i] = 0;
			fb->fb_base[i].buf_fd = -1;
			if (fb->fb_base[i].dmabuf &&
			    num_fds < VCU_MAX_PENDING_FDS) {
				fds[num_fds].dmabuf = fb->fb_base[i].dmabuf;
				fds[num_fds].dma_addr = fb->fb_base[i].dma_addr;
				fds[num_fds].size = fb->fb_base[i].length;
				fds[num_fds].target_fd_slot = &inst->vsi->dec.fb_fd[i];
				fds[num_fds].target_fd_s32 = NULL;
				fds[num_fds].save_buf_fd = &fb->fb_base[i].buf_fd;
				fds[num_fds].save_buf_fd_s32 = NULL;
				num_fds++;
			}
		}
		if (fb->dma_general_buf && num_fds < VCU_MAX_PENDING_FDS) {
			fb->general_buf_fd = -1;
			inst->vsi->general_buf_fd = -1;
			inst->vsi->general_buf_size = fb->dma_general_buf->size;
			inst->vsi->general_buf_dma = fb->dma_general_addr;
			fds[num_fds].dmabuf = fb->dma_general_buf;
			fds[num_fds].dma_addr = fb->dma_general_addr;
			fds[num_fds].size = fb->dma_general_buf->size;
			fds[num_fds].target_fd_slot = NULL;
			fds[num_fds].target_fd_s32 = &inst->vsi->general_buf_fd;
			fds[num_fds].save_buf_fd = NULL;
			fds[num_fds].save_buf_fd_s32 = &fb->general_buf_fd;
			num_fds++;
		} else {
			fb->general_buf_fd = -1;
			inst->vsi->general_buf_fd = -1;
			inst->vsi->general_buf_size = 0;
		}
	} else if (!inst->ctx->input_driven) {
		inst->vsi->dec.index = 0xFF;
	}

	inst->vsi->dec.queued_frame_buf_count =
		inst->ctx->dec_params.queued_frame_buf_count;
	inst->vsi->dec.timestamp = inst->ctx->dec_params.timestamp;

	data[0] = (unsigned int)bs->size;
	data[1] = (unsigned int)bs->length;
	data[2] = (unsigned int)bs->flags;
	ret = vcu_dec_start(vcu, data, 3, bs, fb, fds, num_fds);

	/* Queue fd teardown strictly in vpud's own context and reset trackers */
	if (bs->buf_fd >= 0) {
		vcu_queue_close_fd_in_vpud((int)bs->buf_fd);
		bs->buf_fd = -1;
	}
	if (fb) {
		for (i = 0; i < num_planes; i++) {
			if (fb->fb_base[i].buf_fd >= 0) {
				vcu_queue_close_fd_in_vpud((int)fb->fb_base[i].buf_fd);
				fb->fb_base[i].buf_fd = -1;
			}
		}
		if (fb->general_buf_fd >= 0) {
			vcu_queue_close_fd_in_vpud(fb->general_buf_fd);
			fb->general_buf_fd = -1;
		}
	}

	*src_chg = inst->vsi->dec.vdec_changed_info;
	errormap_info = &inst->ctx->errormap_info[0];
	errormap_info[bs->index % VB2_MAX_FRAME] = inst->vsi->dec.error_map;

	if (ret == -EIO)
		*src_chg |= VDEC_HW_NOT_SUPPORT;

	if (ret < 0 || (*src_chg & VDEC_HW_NOT_SUPPORT) ||
	    (*src_chg & VDEC_NEED_SEQ_HEADER)) {
		put_fb_to_free(inst, fb);
		mtk_vcodec_err(inst, "NALU[%u] err=%d src_chg=0x%x",
			       inst->num_nalu, ret, *src_chg);
		return ret;
	}

	inst->ctx->input_driven = inst->vsi->input_driven;
	inst->num_nalu++;
	return ret;
}

static void vdec_get_bs(struct vdec_inst *inst, struct ring_bs_list *list,
			struct mtk_vcodec_mem **out_bs)
{
	if (!list->count) {
		*out_bs = NULL;
		return;
	}
	*out_bs = (struct mtk_vcodec_mem *)(uintptr_t)
		  list->vdec_bs_va_list[list->read_idx];
	list->read_idx = (list->read_idx == DEC_MAX_BS_NUM - 1) ?
			 0 : list->read_idx + 1;
	list->count--;
}

static void vdec_get_fb(struct vdec_inst *inst, struct ring_fb_list *list,
			bool disp_list, struct vdec_fb **out_fb)
{
	struct vdec_fb *fb;

	if (!list->count) {
		*out_fb = NULL;
		return;
	}
	fb = (struct vdec_fb *)(uintptr_t)list->fb_list[list->read_idx].vdec_fb_va;
	if (!fb) {
		*out_fb = NULL;
		list->read_idx = (list->read_idx == DEC_MAX_FB_NUM - 1U) ?
				 0U : list->read_idx + 1U;
		list->count--;
		return;
	}

	fb->timestamp = list->fb_list[list->read_idx].timestamp;
	fb->status |= disp_list ? FB_ST_DISPLAY : FB_ST_FREE;
	*out_fb = fb;

	list->read_idx = (list->read_idx == DEC_MAX_FB_NUM - 1U) ?
			 0U : list->read_idx + 1U;
	list->count--;
}

static int get_supported_format(struct vdec_inst *inst,
				struct mtk_video_fmt *video_fmt)
{
	inst->vcu.ctx = inst->ctx;
	return vcu_dec_query_cap(&inst->vcu,
				 GET_PARAM_CAPABILITY_SUPPORTED_FORMATS,
				 video_fmt);
}

static int get_frame_sizes(struct vdec_inst *inst,
			   struct mtk_codec_framesizes *codec_framesizes)
{
	inst->vcu.ctx = inst->ctx;
	return vcu_dec_query_cap(&inst->vcu,
				 GET_PARAM_CAPABILITY_FRAME_SIZES,
				 codec_framesizes);
}

static int vdec_get_param(unsigned long h_vdec, enum vdec_get_param_type type,
			  void *out)
{
	struct vdec_inst *inst = (struct vdec_inst *)h_vdec;
	int ret = 0;

	if (!inst)
		return -EINVAL;

	switch (type) {
	case GET_PARAM_FREE_BITSTREAM_BUFFER:
		if (!inst->vsi)
			return -EINVAL;
		vdec_get_bs(inst, &inst->vsi->list_free_bs, out);
		break;
	case GET_PARAM_DISP_FRAME_BUFFER: {
		struct vdec_fb *pfb;

		if (!inst->vsi)
			return -EINVAL;
		vdec_get_fb(inst, &inst->vsi->list_disp, true, out);
		pfb = *(struct vdec_fb **)out;
		if (pfb && pfb->general_buf_fd >= 0) {
			vcu_queue_close_fd_in_vpud(pfb->general_buf_fd);
			pfb->general_buf_fd = -1;
		}
		break;
	}
	case GET_PARAM_FREE_FRAME_BUFFER: {
		struct vdec_fb *pfb;
		unsigned int i;

		if (!inst->vsi)
			return -EINVAL;
		vdec_get_fb(inst, &inst->vsi->list_free, false, out);
		pfb = *(struct vdec_fb **)out;
		if (pfb) {
			for (i = 0; i < pfb->num_planes; i++) {
				if (pfb->fb_base[i].buf_fd >= 0) {
					vcu_queue_close_fd_in_vpud(
						(int)pfb->fb_base[i].buf_fd);
					pfb->fb_base[i].buf_fd = -1;
				}
			}
			if (pfb->general_buf_fd >= 0) {
				vcu_queue_close_fd_in_vpud(pfb->general_buf_fd);
				pfb->general_buf_fd = -1;
			}
		}
		break;
	}
	case GET_PARAM_PIC_INFO:
		get_pic_info(inst, out);
		break;
	case GET_PARAM_DPB_SIZE:
		get_dpb_size(inst, out);
		break;
	case GET_PARAM_CROP_INFO:
		get_crop_info(inst, out);
		break;
	case GET_PARAM_CAPABILITY_SUPPORTED_FORMATS:
		ret = get_supported_format(inst, out);
		break;
	case GET_PARAM_CAPABILITY_FRAME_SIZES:
		ret = get_frame_sizes(inst, out);
		break;
	case GET_PARAM_COLOR_DESC:
		if (!inst->vsi)
			return -EINVAL;
		memcpy(out, &inst->vsi->color_desc,
		       sizeof(struct mtk_color_desc));
		break;
	case GET_PARAM_ASPECT_RATIO:
		if (inst->vsi)
			*(unsigned int *)out = inst->vsi->aspect_ratio;
		break;
	case GET_PARAM_PLATFORM_SUPPORTED_FIX_BUFFERS:
		if (inst->vsi)
			*(unsigned int *)out = inst->vsi->fix_buffers;
		break;
	case GET_PARAM_PLATFORM_SUPPORTED_FIX_BUFFERS_SVP:
		if (inst->vsi)
			*(unsigned int *)out = inst->vsi->fix_buffers_svp;
		break;
	case GET_PARAM_INTERLACING:
		if (inst->vsi)
			*(unsigned int *)out = inst->vsi->interlacing;
		break;
	case GET_PARAM_CODEC_TYPE:
		if (inst->vsi)
			*(unsigned int *)out = inst->vsi->codec_type;
		break;
	case GET_PARAM_INPUT_DRIVEN:
		if (inst->vsi)
			*(unsigned int *)out = inst->vsi->input_driven;
		break;
	default:
		mtk_vcodec_err(inst, "invalid get_param type=%d", type);
		ret = -EINVAL;
		break;
	}

	return ret;
}

static int vdec_set_param(unsigned long h_vdec, enum vdec_set_param_type type,
			  void *in)
{
	struct vdec_inst *inst = (struct vdec_inst *)h_vdec;

	if (!inst)
		return -EINVAL;

	switch (type) {
	case SET_PARAM_FRAME_SIZE:
	case SET_PARAM_SET_FIXED_MAX_OUTPUT_BUFFER:
		return vcu_dec_set_param(&inst->vcu, (unsigned int)type, in, 2U);
	case SET_PARAM_DECODE_MODE:
	case SET_PARAM_NAL_SIZE_LENGTH:
	case SET_PARAM_WAIT_KEY_FRAME:
	case SET_PARAM_OPERATING_RATE:
	case SET_PARAM_TOTAL_FRAME_BUFQ_COUNT:
		return vcu_dec_set_param(&inst->vcu, (unsigned int)type, in, 1U);
	case SET_PARAM_UFO_MODE:
		return 0;
	case SET_PARAM_CRC_PATH:
		if (!inst->vsi)
			return -EINVAL;
		strscpy((char *)inst->vsi->crc_path, (char *)(*(uintptr_t *)in),
			sizeof(inst->vsi->crc_path));
		return 0;
	case SET_PARAM_GOLDEN_PATH:
		if (!inst->vsi)
			return -EINVAL;
		strscpy((char *)inst->vsi->golden_path, (char *)(*(uintptr_t *)in),
			sizeof(inst->vsi->golden_path));
		return 0;
	case SET_PARAM_FB_NUM_PLANES:
		if (!inst->vsi)
			return -EINVAL;
		inst->vsi->dec.fb_num_planes = *(unsigned int *)in;
		return 0;
	default:
		mtk_vcodec_err(inst, "invalid set_param type=%d", type);
		return -EINVAL;
	}
}

static const struct vdec_common_if vdec_if = {
	.init = vdec_init,
	.decode = vdec_decode,
	.get_param = vdec_get_param,
	.set_param = vdec_set_param,
	.deinit = vdec_deinit,
};

const struct vdec_common_if *get_dec_common_if(void)
{
	return &vdec_if;
}
