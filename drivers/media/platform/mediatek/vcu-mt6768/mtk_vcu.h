/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2016 MediaTek Inc.
 * Adapted for mainline Linux 7.4 on MT6768/MT6769Z.
 */

#ifndef _MTK_VCU_MT6768_H_
#define _MTK_VCU_MT6768_H_

#include <linux/dma-buf.h>
#include <linux/platform_device.h>
#include <linux/types.h>
#include <linux/videodev2.h>

struct files_struct;
struct mutex;
struct task_struct;
struct vb2_buffer;

typedef int (*ipi_handler_t)(void *data, unsigned int len, void *priv);

enum ipi_id {
	IPI_VCU_INIT = 0,
	IPI_VDEC_COMMON,
	IPI_VDEC_H264,
	IPI_VDEC_H265,
	IPI_VDEC_HEIF,
	IPI_VDEC_VP8,
	IPI_VDEC_VP9,
	IPI_VDEC_MPEG4,
	IPI_VDEC_H263,
	IPI_VDEC_S263,
	IPI_VDEC_XVID,
	IPI_VDEC_MPEG12,
	IPI_VDEC_WMV,
	IPI_VDEC_RV30,
	IPI_VDEC_RV40,
	IPI_VDEC_AV1,
	IPI_VENC_COMMON = 19,
	IPI_VENC_H264,
	IPI_VENC_H265,
	IPI_VENC_HEIF,
	IPI_VENC_VP8,
	IPI_VENC_MPEG4,
	IPI_VENC_HYBRID_H264,
	IPI_VENC_H263,
	IPI_MDP,
	IPI_MDP_1,
	IPI_MDP_2,
	IPI_MDP_3,
	IPI_CAMERA,
	IPI_MAX = 50,
};

enum vcu_codec_type {
	VCU_VDEC = 0,
	VCU_VENC,
	VCU_CODEC_MAX
};

#define VCU_MAX_PENDING_FDS	(1 + VIDEO_MAX_PLANES + 1)

struct vcu_pending_fd {
	struct dma_buf *dmabuf;
	dma_addr_t dma_addr;
	size_t size;
	__u64 *target_fd_slot; /* points into vdec_vsi (kernel VA) */
	__s32 *target_fd_s32;  /* optional s32 copy (general_buf_fd) */
	__s64 *save_buf_fd;    /* optional record for deferred close */
	__s32 *save_buf_fd_s32;
};

struct platform_device *vcu_get_plat_device(struct platform_device *pdev);
int vcu_load_firmware(struct platform_device *pdev);
bool vcu_is_running(struct platform_device *pdev);
int vcu_compare_version(struct platform_device *pdev, const char *expected_version);
unsigned int vcu_get_vdec_hw_capa(struct platform_device *pdev);
unsigned int vcu_get_venc_hw_capa(struct platform_device *pdev);
void *vcu_mapping_dm_addr(struct platform_device *pdev, uintptr_t dtcm_dmem_addr);

int vcu_ipi_register(struct platform_device *pdev, enum ipi_id id,
		     ipi_handler_t handler, const char *name, void *priv);
int vcu_ipi_send(struct platform_device *pdev, enum ipi_id id, void *buf,
		 unsigned int len, void *priv);
int vcu_ipi_send_with_fds(struct platform_device *pdev, enum ipi_id id,
			  void *buf, unsigned int len, void *priv,
			  struct vcu_pending_fd *fds, unsigned int num_fds);

void vcu_get_task(struct task_struct **task, struct files_struct **f, int reset);
void vcu_get_file_lock(void);
void vcu_put_file_lock(void);
int vcu_get_sig_lock(unsigned long *flags);
void vcu_put_sig_lock(unsigned long flags);
int vcu_check_vpud_alive(void);
int vcu_get_ctx_ipi_binding_lock(struct platform_device *pdev,
				 struct mutex **mutex, unsigned long type);
int vcu_set_codec_ctx(struct platform_device *pdev, void *codec_ctx,
		      struct vb2_buffer *src_vb, struct vb2_buffer *dst_vb,
		      unsigned long type);
int vcu_clear_codec_ctx(struct platform_device *pdev, void *codec_ctx,
			unsigned long type);

/* Safe fd lifecycle helpers (always act on vpud's own task context) */
int vcu_install_fd_in_vpud(struct dma_buf *dmabuf, dma_addr_t dma_addr, size_t size);
void vcu_queue_close_fd_in_vpud(int fd);
u32 vcu_get_vpud_gen(void);

/* /dev/ion compat shim API shared with mtk-vcodec-dec-mt6768 */
int mtk_vcu_ion_compat_init(struct device *vcu_dev);
void mtk_vcu_ion_compat_exit(void);
int mtk_vcu_ion_register_dmabuf(struct dma_buf *dmabuf, dma_addr_t iova, size_t size);
void mtk_vcu_ion_unregister_dmabuf(struct dma_buf *dmabuf);

#endif /* _MTK_VCU_MT6768_H_ */
