/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _VDEC_VCU_IF_H_
#define _VDEC_VCU_IF_H_

#include <linux/dma-buf.h>
#include "mtk_vcu.h"

struct mtk_vcodec_ctx;
struct mtk_vcodec_mem;
struct mutex;
struct vdec_fb;
struct vdec_vsi;

struct vdec_vcu_inst {
	wait_queue_head_t wq;
	int signaled;
	int failure;
	int inst_addr;
	unsigned int id;
	struct platform_device *dev;
	struct mtk_vcodec_ctx *ctx;
	void *vsi;
	ipi_handler_t handler;
	pid_t daemon_pid;
	struct mutex *ctx_ipi_binding;
	int abort;
};

struct vdec_inst {
	unsigned int num_nalu;
	struct vdec_vsi *vsi;
	struct vdec_vcu_inst vcu;
	struct mtk_vcodec_ctx *ctx;
};

int vcu_dec_init(struct vdec_vcu_inst *vcu);
int vcu_dec_start(struct vdec_vcu_inst *vcu, unsigned int *data,
		  unsigned int len, struct mtk_vcodec_mem *bs,
		  struct vdec_fb *fb, struct vcu_pending_fd *fds,
		  unsigned int num_fds);
int vcu_dec_end(struct vdec_vcu_inst *vcu);
int vcu_dec_deinit(struct vdec_vcu_inst *vcu);
int vcu_dec_reset(struct vdec_vcu_inst *vcu);
int vcu_dec_set_param(struct vdec_vcu_inst *vcu, unsigned int id,
		      void *param, unsigned int size);
int vcu_dec_query_cap(struct vdec_vcu_inst *vcu, unsigned int id, void *out);
int vcu_dec_ipi_handler(void *data, unsigned int len, void *priv);

#endif /* _VDEC_VCU_IF_H_ */
