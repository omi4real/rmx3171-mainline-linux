/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_VCODEC_DEC_H_
#define _MTK_VCODEC_DEC_H_

#include <media/videobuf2-core.h>
#include <media/videobuf2-v4l2.h>

#include "mtk_vcodec_util.h"

struct file;
struct mtk_vcodec_ctx;

#define VCODEC_CAPABILITY_4K_DISABLED	0x10
#define VCODEC_DEC_4K_CODED_WIDTH	4096U
#define VCODEC_DEC_4K_CODED_HEIGHT	2304U
#define MTK_VDEC_MAX_W			2560U
#define MTK_VDEC_MAX_H			1440U

struct vdec_fb {
	struct mtk_vcodec_mem fb_base[VIDEO_MAX_PLANES];
	unsigned int status;
	unsigned int num_planes;
	long long timestamp;
	unsigned int index;
	int general_buf_fd;
	struct dma_buf *dma_general_buf;
	dma_addr_t dma_general_addr;
};

enum eos_types {
	NON_EOS = 0,
	EOS_WITH_DATA,
	EOS,
};

struct mtk_video_dec_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;

	bool used;
	bool ready_to_display;
	bool queued_in_vb2;
	bool queued_in_v4l2;
	enum eos_types lastframe;
	struct mtk_vcodec_mem bs_buffer;
	struct vdec_fb frame_buffer;
	struct dma_buf *plane_dmabuf[VIDEO_MAX_PLANES];
	struct dma_buf *reg_dmabuf[VIDEO_MAX_PLANES];
	struct dma_buf *vpud_dmabuf;
	dma_addr_t vpud_iova;
	size_t vpud_size;
	size_t vpud_y_sz;
	void *vpud_va;
	bool staging_copy;
	int flags;
	int general_user_fd;
};

extern const struct v4l2_ioctl_ops mtk_vdec_ioctl_ops;
extern const struct v4l2_m2m_ops mtk_vdec_m2m_ops;
extern const struct vb2_mem_ops mtk_vdec_cap_memops;

struct dma_buf *mtk_vdec_cap_export_vpud_dmabuf(struct vb2_buffer *vb,
						size_t y_sz, size_t need_sz,
						dma_addr_t *iova,
						size_t *out_size);
struct dma_buf *mtk_vdec_cap_alloc_staging_dmabuf(struct device *dev,
						  size_t need_sz,
						  dma_addr_t *iova,
						  size_t *out_size,
						  void **out_vaddr);
int mtk_vdec_ensure_vpud_buf(struct mtk_vcodec_ctx *ctx,
			     struct mtk_video_dec_buf *buf);

void mtk_vdec_unlock(struct mtk_vcodec_ctx *ctx, u32 hw_id);
int mtk_vdec_lock(struct mtk_vcodec_ctx *ctx, u32 hw_id);
int mtk_vcodec_dec_queue_init(void *priv, struct vb2_queue *src_vq,
			      struct vb2_queue *dst_vq);
void mtk_vcodec_dec_set_default_params(struct mtk_vcodec_ctx *ctx);
void mtk_vcodec_dec_empty_queues(struct file *file, struct mtk_vcodec_ctx *ctx);
void mtk_vcodec_dec_release(struct mtk_vcodec_ctx *ctx);
int mtk_vcodec_dec_ctrls_setup(struct mtk_vcodec_ctx *ctx);

#endif /* _MTK_VCODEC_DEC_H_ */
