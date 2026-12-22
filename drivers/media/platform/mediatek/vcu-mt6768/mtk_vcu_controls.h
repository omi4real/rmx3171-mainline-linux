/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MediaTek MT6768 VCU UAPI Controls (ABI-matched to stock vpud 0.2.14)
 * Copyright (c) 2017 MediaTek Inc.
 */

#ifndef _MTK_VCU_CONTROLS_H_
#define _MTK_VCU_CONTROLS_H_

#include <linux/types.h>
#include <linux/ioctl.h>
#include <linux/compat.h>

#define SHARE_BUF_SIZE			64
#define LOG_INFO_SIZE			1024
#define VCODEC_CMDQ_CMD_MAX		2048

struct mem_obj {
	__u64 iova;
	__u32 len;
	__u64 pa;
	__u64 va;
};

struct map_obj {
	__u32 map_buf;
	__u32 map_type;
	__u64 reserved;
};

struct gce_cmds {
	__u8  cmd[VCODEC_CMDQ_CMD_MAX];
	__u64 addr[VCODEC_CMDQ_CMD_MAX];
	__u64 data[VCODEC_CMDQ_CMD_MAX];
	__u32 mask[VCODEC_CMDQ_CMD_MAX];
	__u32 dma_offset[VCODEC_CMDQ_CMD_MAX];
	__u32 dma_size[VCODEC_CMDQ_CMD_MAX];
	__u32 cmd_cnt;
};

struct gce_cmdq_obj {
	__u64 cmds_user_ptr;
	__u64 gce_handle;
	__u32 flush_order;
	__u32 codec_type;
	__u32 core_id;
	__u32 secure;
};

struct gce_obj {
	__u64 gce_handle;
	__u32 flush_order;
	__u32 codec_type;
};

struct share_obj {
	__s32 id;
	__u32 len;
	unsigned char share_buf[SHARE_BUF_SIZE];
};

struct log_test_nofuse {
	char log_info[LOG_INFO_SIZE];
};

#define VCU_SET_OBJECT			_IOW('v', 0, struct share_obj)
#define VCU_MVA_ALLOCATION		_IOWR('v', 1, struct mem_obj)
#define VCU_MVA_FREE			_IOWR('v', 2, struct mem_obj)
#define VCU_CACHE_FLUSH_ALL		_IOWR('v', 3, struct mem_obj)
#define VCU_CACHE_FLUSH_BUFF		_IOWR('v', 4, struct mem_obj)
#define VCU_CACHE_INVALIDATE_BUFF	_IOWR('v', 5, struct mem_obj)
#define VCU_PA_ALLOCATION		_IOWR('v', 6, struct mem_obj)
#define VCU_PA_FREE			_IOWR('v', 7, struct mem_obj)
#define VCU_GCE_SET_CMD_FLUSH		_IOW('v', 8, struct gce_cmdq_obj)
#define VCU_GCE_WAIT_CALLBACK		_IOW('v', 9, struct gce_obj)
#define VCU_GET_OBJECT			_IOWR('v', 10, struct share_obj)
#define VCU_GET_LOG_OBJECT		_IOW('v', 11, struct log_test_nofuse)
#define VCU_SET_MMAP_TYPE		_IOW('v', 13, struct map_obj)

#if IS_ENABLED(CONFIG_COMPAT)
struct compat_mem_obj {
	compat_ulong_t iova;
	__u32 len;
	compat_u64 pa;
	compat_u64 va;
};

#define COMPAT_VCU_SET_OBJECT			_IOW('v', 0, struct share_obj)
#define COMPAT_VCU_MVA_ALLOCATION		_IOWR('v', 1, struct compat_mem_obj)
#define COMPAT_VCU_MVA_FREE			_IOWR('v', 2, struct compat_mem_obj)
#define COMPAT_VCU_CACHE_FLUSH_ALL		_IOWR('v', 3, struct compat_mem_obj)
#define COMPAT_VCU_CACHE_FLUSH_BUFF		_IOWR('v', 4, struct compat_mem_obj)
#define COMPAT_VCU_CACHE_INVALIDATE_BUFF	_IOWR('v', 5, struct compat_mem_obj)
#define COMPAT_VCU_PA_ALLOCATION		_IOWR('v', 6, struct compat_mem_obj)
#define COMPAT_VCU_PA_FREE			_IOWR('v', 7, struct compat_mem_obj)
#define COMPAT_VCU_SET_MMAP_TYPE		_IOW('v', 13, struct map_obj)
#endif

#endif /* _MTK_VCU_CONTROLS_H_ */
