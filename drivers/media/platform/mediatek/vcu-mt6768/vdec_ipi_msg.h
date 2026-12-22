/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2016 MediaTek Inc.
 * ABI-matched to stock MT6768 vpud 0.2.14.
 */

#ifndef _VDEC_IPI_MSG_H_
#define _VDEC_IPI_MSG_H_

#include <linux/build_bug.h>
#include <linux/stddef.h>
#include "vcodec_ipi_msg.h"

#define MTK_MAX_DEC_CODECS_SUPPORT	128
#define DEC_MAX_FB_NUM			32
#define DEC_MAX_BS_NUM			32

enum vdec_src_chg_type {
	VDEC_NO_CHANGE			= (0 << 0),
	VDEC_RES_CHANGE			= (1 << 0),
	VDEC_REALLOC_MV_BUF		= (1 << 1),
	VDEC_HW_NOT_SUPPORT		= (1 << 2),
	VDEC_NEED_SEQ_HEADER		= (1 << 3),
	VDEC_NEED_MORE_OUTPUT_BUF	= (1 << 4),
	VDEC_CROP_CHANGED		= (1 << 5),
};

enum vdec_ipi_msg_status {
	VDEC_IPI_MSG_STATUS_OK		= 0,
	VDEC_IPI_MSG_STATUS_FAIL	= -1,
	VDEC_IPI_MSG_STATUS_MAX_INST	= -2,
	VDEC_IPI_MSG_STATUS_ILSEQ	= -3,
	VDEC_IPI_MSG_STATUS_INVALID_ID	= -4,
	VDEC_IPI_MSG_STATUS_DMA_FAIL	= -5,
};

enum vdec_ipi_msgid {
	AP_IPIMSG_DEC_INIT		= 0xA000,
	AP_IPIMSG_DEC_START		= 0xA001,
	AP_IPIMSG_DEC_END		= 0xA002,
	AP_IPIMSG_DEC_DEINIT		= 0xA003,
	AP_IPIMSG_DEC_RESET		= 0xA004,
	AP_IPIMSG_DEC_SET_PARAM		= 0xA005,
	AP_IPIMSG_DEC_QUERY_CAP		= 0xA006,

	VCU_IPIMSG_DEC_INIT_ACK		= 0xB000,
	VCU_IPIMSG_DEC_START_ACK	= 0xB001,
	VCU_IPIMSG_DEC_END_ACK		= 0xB002,
	VCU_IPIMSG_DEC_DEINIT_ACK	= 0xB003,
	VCU_IPIMSG_DEC_RESET_ACK	= 0xB004,
	VCU_IPIMSG_DEC_SET_PARAM_ACK	= 0xB005,
	VCU_IPIMSG_DEC_QUERY_CAP_ACK	= 0xB006,

	VCU_IPIMSG_DEC_WAITISR		= 0xC000,
	VCU_IPIMSG_DEC_GET_FRAME_BUFFER	= 0xC001,
	VCU_IPIMSG_DEC_PUT_FRAME_BUFFER	= 0xC002,
	VCU_IPIMSG_DEC_LOCK_CORE	= 0xC003,
	VCU_IPIMSG_DEC_UNLOCK_CORE	= 0xC004,
	VCU_IPIMSG_DEC_LOCK_LAT		= 0xC005,
	VCU_IPIMSG_DEC_UNLOCK_LAT	= 0xC006,
};

enum vdec_get_param_type {
	GET_PARAM_DISP_FRAME_BUFFER,
	GET_PARAM_FREE_FRAME_BUFFER,
	GET_PARAM_FREE_BITSTREAM_BUFFER,
	GET_PARAM_PIC_INFO,
	GET_PARAM_CROP_INFO,
	GET_PARAM_DPB_SIZE,
	GET_PARAM_FRAME_INTERVAL,
	GET_PARAM_ERRORMB_MAP,
	GET_PARAM_CAPABILITY_SUPPORTED_FORMATS,
	GET_PARAM_CAPABILITY_FRAME_SIZES,
	GET_PARAM_COLOR_DESC,
	GET_PARAM_ASPECT_RATIO,
	GET_PARAM_PLATFORM_SUPPORTED_FIX_BUFFERS,
	GET_PARAM_PLATFORM_SUPPORTED_FIX_BUFFERS_SVP,
	GET_PARAM_INTERLACING,
	GET_PARAM_CODEC_TYPE,
	GET_PARAM_INPUT_DRIVEN,
};

enum vdec_set_param_type {
	SET_PARAM_DECODE_MODE,
	SET_PARAM_FRAME_SIZE,
	SET_PARAM_SET_FIXED_MAX_OUTPUT_BUFFER,
	SET_PARAM_UFO_MODE,
	SET_PARAM_CRC_PATH,
	SET_PARAM_GOLDEN_PATH,
	SET_PARAM_FB_NUM_PLANES,
	SET_PARAM_WAIT_KEY_FRAME,
	SET_PARAM_NAL_SIZE_LENGTH,
	SET_PARAM_OPERATING_RATE,
	SET_PARAM_TOTAL_FRAME_BUFQ_COUNT,
};

struct vdec_ap_ipi_cmd {
	__u32 msg_id;
	__u32 vcu_inst_addr;
};

struct vdec_vcu_ipi_ack {
	__u32 msg_id;
	__s32 status;
	__u64 ap_inst_addr;
};

struct vdec_ap_ipi_init {
	__u32 msg_id;
	__u32 reserved;
	__u64 ap_inst_addr;
};

struct vdec_vcu_ipi_init_ack {
	__u32 msg_id;
	__s32 status;
	__u64 ap_inst_addr;
	__u32 vcu_inst_addr;
};

struct vdec_ap_ipi_dec_start {
	__u32 msg_id;
	__u32 vcu_inst_addr;
	__u32 data[3];
	__u32 reserved;
};

struct vdec_ap_ipi_set_param {
	__u32 msg_id;
	__u32 vcu_inst_addr;
	__u32 id;
	__u32 data[8];
};

struct vdec_ap_ipi_query_cap {
	__u32 msg_id;
	__u32 id;
	__u64 ap_inst_addr;
	__u64 ap_data_addr;
};

struct vdec_vcu_ipi_query_cap_ack {
	__u32 msg_id;
	__s32 status;
	__u64 ap_inst_addr;
	__u32 id;
	__u64 ap_data_addr;
	__u32 vcu_data_addr;
};

struct vdec_ipi_fb {
	__u64 vdec_fb_va;
	__u64 y_fb_dma;
	__u64 c_fb_dma;
	__s32 poc;
	__u32 reserved;
};

struct ring_bs_list {
	__u64 vdec_bs_va_list[DEC_MAX_BS_NUM];
	__u32 read_idx;
	__u32 write_idx;
	__u32 count;
	__u32 reserved;
};

struct ring_fb_list {
	struct vdec_ipi_fb fb_list[DEC_MAX_FB_NUM];
	__u32 read_idx;
	__u32 write_idx;
	__u32 count;
	__u32 reserved;
};

struct vdec_vsi {
	struct ring_bs_list list_free_bs;
	struct ring_fb_list list_free;
	struct ring_fb_list list_disp;
	struct vdec_dec_info dec;
	struct vdec_pic_info pic;
	struct mtk_color_desc color_desc;
	struct v4l2_rect crop;
	struct mtk_video_fmt video_formats[MTK_MAX_DEC_CODECS_SUPPORT];
	struct mtk_codec_framesizes vdec_framesizes[MTK_MAX_DEC_CODECS_SUPPORT];
	__u32 aspect_ratio;
	__u32 fix_buffers;
	__u32 fix_buffers_svp;
	__u32 interlacing;
	__u32 codec_type;
	__u8 crc_path[256];
	__u8 golden_path[256];
	__u8 input_driven;
};

static_assert(sizeof(struct vdec_ipi_fb) == 32);
static_assert(sizeof(struct vdec_dec_info) == 192);
static_assert(offsetof(struct vdec_vsi, list_free) == 0x0110);
static_assert(offsetof(struct vdec_vsi, list_disp) == 0x0520);
static_assert(offsetof(struct vdec_vsi, dec) == 0x0930);
static_assert(offsetof(struct vdec_vsi, pic) == 0x09f0);
static_assert(offsetof(struct vdec_vsi, color_desc) == 0x0a2c);
static_assert(offsetof(struct vdec_vsi, crop) == 0x0a70);
static_assert(offsetof(struct vdec_vsi, video_formats) == 0x0a80);
static_assert(offsetof(struct vdec_vsi, vdec_framesizes) == 0x1080);
static_assert(offsetof(struct vdec_vsi, aspect_ratio) == 0x2280);
static_assert(offsetof(struct vdec_vsi, codec_type) == 0x2290);
static_assert(offsetof(struct vdec_vsi, crc_path) == 0x2294);
static_assert(offsetof(struct vdec_vsi, golden_path) == 0x2394);
static_assert(offsetof(struct vdec_vsi, input_driven) == 0x2494);
static_assert(sizeof(struct vdec_vsi) == 0x2498);
static_assert(sizeof(struct vdec_vcu_ipi_query_cap_ack) == 40);
static_assert(sizeof(struct vdec_vcu_ipi_query_cap_ack) <= 64);

#endif /* _VDEC_IPI_MSG_H_ */
