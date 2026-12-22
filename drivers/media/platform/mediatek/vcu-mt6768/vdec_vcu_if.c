// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2016 MediaTek Inc.
 * Adapted for mainline Linux 7.4 on MT6768/MT6769Z:
 * - Installs dma-buf fds strictly inside vpud's own task context.
 * - Uses ktime_get_ns() and captures pre_waitisr MMIO snapshots.
 */

#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <media/v4l2-mem2mem.h>

#include "mtk_vcodec_dec.h"
#include "mtk_vcodec_dec_pm.h"
#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_intr.h"
#include "mtk_vcodec_util.h"
#include "mtk_vcu_controls.h"
#include "vdec_drv_if.h"
#include "vdec_ipi_msg.h"
#include "vdec_vcu_if.h"

static void handle_init_ack_msg(struct vdec_vcu_ipi_init_ack *msg)
{
	struct vdec_vcu_inst *vcu =
		(struct vdec_vcu_inst *)(uintptr_t)msg->ap_inst_addr;

	if (!vcu)
		return;
	vcu->vsi = vcu_mapping_dm_addr(vcu->dev, msg->vcu_inst_addr);
	vcu->inst_addr = msg->vcu_inst_addr;
	mtk_vcodec_debug(vcu, "init_ack vcu_inst_addr=0x%x vsi=%p",
			 vcu->inst_addr, vcu->vsi);
}

static void handle_query_cap_ack_msg(struct vdec_vcu_ipi_query_cap_ack *msg)
{
	struct vdec_vcu_inst *vcu =
		(struct vdec_vcu_inst *)(uintptr_t)msg->ap_inst_addr;
	void *data;

	if (!vcu)
		return;
	data = vcu_mapping_dm_addr(vcu->dev, msg->vcu_data_addr);
	if (!data || !msg->ap_data_addr)
		return;

	switch (msg->id) {
	case GET_PARAM_CAPABILITY_SUPPORTED_FORMATS:
		memcpy((void *)(uintptr_t)msg->ap_data_addr, data,
		       sizeof(struct mtk_video_fmt) * MTK_MAX_DEC_CODECS_SUPPORT);
		break;
	case GET_PARAM_CAPABILITY_FRAME_SIZES:
		memcpy((void *)(uintptr_t)msg->ap_data_addr, data,
		       sizeof(struct mtk_codec_framesizes) * MTK_MAX_DEC_CODECS_SUPPORT);
		break;
	default:
		break;
	}
}

int vcu_dec_ipi_handler(void *data, unsigned int len, void *priv)
{
	struct vdec_vcu_ipi_ack *msg = data;
	struct vdec_vcu_inst *vcu;
	struct vdec_fb *pfb;
	struct vdec_vsi *vsi;
	struct task_struct *task = NULL;
	struct files_struct *f = NULL;
	u64 t_s, t_e;
	long timeout_jiff;
	int ret = 0;
	unsigned int i;

	BUILD_BUG_ON(sizeof(struct vdec_ap_ipi_cmd) > SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct vdec_ap_ipi_init) > SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct vdec_ap_ipi_dec_start) > SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct vdec_ap_ipi_set_param) > SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct vdec_ap_ipi_query_cap) > SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct vdec_vcu_ipi_ack) > SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct vdec_vcu_ipi_init_ack) > SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct vdec_vcu_ipi_query_cap_ack) > SHARE_BUF_SIZE);

	if (!msg || len < sizeof(*msg))
		return -EINVAL;

	vcu_get_file_lock();
	vcu_get_task(&task, &f, 0);
	vcu_put_file_lock();
	if (!task || task->tgid != current->tgid || !msg->ap_inst_addr)
		return -EINVAL;

	vcu = (struct vdec_vcu_inst *)(uintptr_t)msg->ap_inst_addr;
	if (vcu != priv && msg->msg_id < VCU_IPIMSG_DEC_WAITISR) {
		pr_info("%s: vcu=%p != priv=%p\n", __func__, vcu, priv);
		return 1;
	}
	if (vcu->abort)
		return -EINVAL;

	vsi = vcu->vsi;
	mtk_vcodec_debug(vcu, "+ id=0x%x status=%d", msg->msg_id, msg->status);

	if (msg->msg_id == VCU_IPIMSG_DEC_WAITISR) {
		mtk_vdec_mmio_snapshot(vcu->ctx->dev, "pre_waitisr");
		t_s = ktime_get_ns();
		ret = mtk_vcodec_wait_for_done_ctx(vcu->ctx, msg->status,
						   MTK_INST_IRQ_RECEIVED,
						   WAIT_INTR_TIMEOUT_MS);
		t_e = ktime_get_ns();
		if (mtk_vcodec_perf)
			pr_info("[MTK_VDEC_PERF] irq=%lluus\n",
				(unsigned long long)((t_e - t_s) / 1000ULL));
		msg->status = ret;
		ret = 1;
	} else if (msg->status == VDEC_IPI_MSG_STATUS_OK) {
		switch (msg->msg_id) {
		case VCU_IPIMSG_DEC_INIT_ACK:
			handle_init_ack_msg(data);
			break;
		case VCU_IPIMSG_DEC_QUERY_CAP_ACK:
			handle_query_cap_ack_msg(data);
			break;
		case VCU_IPIMSG_DEC_START_ACK:
		case VCU_IPIMSG_DEC_END_ACK:
		case VCU_IPIMSG_DEC_DEINIT_ACK:
		case VCU_IPIMSG_DEC_RESET_ACK:
		case VCU_IPIMSG_DEC_SET_PARAM_ACK:
			break;
		case VCU_IPIMSG_DEC_LOCK_LAT:
			vdec_decode_prepare(vcu->ctx, MTK_VDEC_LAT);
			ret = 1;
			break;
		case VCU_IPIMSG_DEC_UNLOCK_LAT:
			vdec_decode_unprepare(vcu->ctx, MTK_VDEC_LAT);
			ret = 1;
			break;
		case VCU_IPIMSG_DEC_LOCK_CORE:
			vdec_decode_prepare(vcu->ctx, MTK_VDEC_CORE);
			ret = 1;
			break;
		case VCU_IPIMSG_DEC_UNLOCK_CORE:
			vdec_decode_unprepare(vcu->ctx, MTK_VDEC_CORE);
			ret = 1;
			break;
		case VCU_IPIMSG_DEC_GET_FRAME_BUFFER:
			if (!vsi) {
				ret = 1;
				break;
			}
			pfb = mtk_vcodec_get_fb(vcu->ctx);
			timeout_jiff = msecs_to_jiffies(1000);
			while (!pfb) {
				long wret;

				wret = wait_event_interruptible_timeout(
					vcu->ctx->fm_wq,
					v4l2_m2m_num_dst_bufs_ready(vcu->ctx->m2m_ctx) > 0 ||
					vcu->ctx->state == MTK_STATE_FLUSH,
					timeout_jiff);
				pfb = mtk_vcodec_get_fb(vcu->ctx);
				if (vcu->ctx->state == MTK_STATE_FLUSH || wret != 0)
					break;
			}

			vsi->dec.vdec_fb_va = (u64)(uintptr_t)pfb;
			if (pfb) {
				vsi->dec.index = pfb->index;
				for (i = 0; i < pfb->num_planes; i++) {
					int fd;

					vsi->dec.fb_dma[i] =
						(u64)pfb->fb_base[i].dma_addr;
					/* Runs inside vpud's own syscall context */
					fd = vcu_install_fd_in_vpud(
						pfb->fb_base[i].dmabuf,
						pfb->fb_base[i].dma_addr,
						pfb->fb_base[i].length);
					vsi->dec.fb_fd[i] = (fd >= 0) ? (u64)fd : 0;
					pfb->fb_base[i].buf_fd = fd;
				}
				if (pfb->dma_general_buf) {
					int gfd;

					vsi->general_buf_dma = pfb->dma_general_addr;
					gfd = vcu_install_fd_in_vpud(
						pfb->dma_general_buf,
						pfb->dma_general_addr,
						pfb->dma_general_buf->size);
					pfb->general_buf_fd = gfd;
					vsi->general_buf_fd = gfd;
					vsi->general_buf_size =
						pfb->dma_general_buf->size;
				} else {
					pfb->general_buf_fd = -1;
					vsi->general_buf_fd = -1;
					vsi->general_buf_size = 0;
				}
			} else {
				vsi->dec.index = 0xFF;
			}
			ret = 1;
			break;
		case VCU_IPIMSG_DEC_PUT_FRAME_BUFFER:
			mtk_vdec_put_fb(vcu->ctx, msg->msg_id);
			ret = 1;
			break;
		default:
			mtk_vcodec_err(vcu, "invalid msg=0x%x", msg->msg_id);
			ret = 1;
			break;
		}
	}

	if (msg->msg_id != VCU_IPIMSG_DEC_DEINIT_ACK) {
		vcu->signaled = 1;
		vcu->failure = msg->status;
	}
	return ret;
}

static int vcodec_vcu_send_msg_fds(struct vdec_vcu_inst *vcu, void *msg,
				   int len, struct vcu_pending_fd *fds,
				   unsigned int num_fds)
{
	struct task_struct *task = NULL;
	struct files_struct *f = NULL;
	int err;

	if (vcu->abort)
		return -EIO;

	vcu_get_file_lock();
	vcu_get_task(&task, &f, 0);
	vcu_put_file_lock();
	if (!task || vcu->daemon_pid != task->tgid) {
		if (task)
			mtk_vcodec_err(vcu, "vpud pid changed: inst=%d curr=%d",
				       vcu->daemon_pid, task->tgid);
		vcu->abort = 1;
		return -EIO;
	}

	vcu->failure = 0;
	vcu->signaled = 0;

	err = vcu_ipi_send_with_fds(vcu->dev, vcu->id, msg, len, vcu,
				    fds, num_fds);
	if (err) {
		mtk_vcodec_err(vcu, "send fail id=%d msg=0x%x err=%d",
			       vcu->id, *(u32 *)msg, err);
		if (err == -EIO)
			vcu->abort = 1;
		return err;
	}
	return vcu->failure;
}

static int vcodec_send_ap_ipi(struct vdec_vcu_inst *vcu, unsigned int msg_id)
{
	struct vdec_ap_ipi_cmd msg = {
		.msg_id = msg_id,
		.vcu_inst_addr = vcu->inst_addr,
	};

	return vcodec_vcu_send_msg_fds(vcu, &msg, sizeof(msg), NULL, 0);
}

static void vcu_dec_set_pid(struct vdec_vcu_inst *vcu)
{
	struct task_struct *task = NULL;
	struct files_struct *f = NULL;

	vcu_get_file_lock();
	vcu_get_task(&task, &f, 0);
	vcu_put_file_lock();
	vcu->daemon_pid = task ? task->tgid : -1;
}

int vcu_dec_init(struct vdec_vcu_inst *vcu)
{
	struct vdec_ap_ipi_init msg;
	int err;

	init_waitqueue_head(&vcu->wq);
	vcu->signaled = 0;
	vcu->failure = 0;
	vcu_get_ctx_ipi_binding_lock(vcu->dev, &vcu->ctx_ipi_binding, VCU_VDEC);

	err = vcu_ipi_register(vcu->dev, vcu->id, vcu->handler, NULL, vcu);
	if (err)
		return err;

	memset(&msg, 0, sizeof(msg));
	msg.msg_id = AP_IPIMSG_DEC_INIT;
	msg.ap_inst_addr = (uintptr_t)vcu;
	msg.reserved = vcu->ctx->dec_params.svp_mode;

	vcu_dec_set_pid(vcu);
	return vcodec_vcu_send_msg_fds(vcu, &msg, sizeof(msg), NULL, 0);
}

int vcu_dec_start(struct vdec_vcu_inst *vcu, unsigned int *data,
		  unsigned int len, struct mtk_vcodec_mem *bs,
		  struct vdec_fb *fb, struct vcu_pending_fd *fds,
		  unsigned int num_fds)
{
	struct vdec_ap_ipi_dec_start msg;
	unsigned int i;
	int err;

	memset(&msg, 0, sizeof(msg));
	msg.msg_id = AP_IPIMSG_DEC_START;
	msg.vcu_inst_addr = vcu->inst_addr;
	for (i = 0; i < len && i < ARRAY_SIZE(msg.data); i++)
		msg.data[i] = data[i];

	mutex_lock(vcu->ctx_ipi_binding);
	err = vcodec_vcu_send_msg_fds(vcu, &msg, sizeof(msg), fds, num_fds);
	mutex_unlock(vcu->ctx_ipi_binding);
	return err;
}

int vcu_dec_end(struct vdec_vcu_inst *vcu)
{
	return vcodec_send_ap_ipi(vcu, AP_IPIMSG_DEC_END);
}

int vcu_dec_deinit(struct vdec_vcu_inst *vcu)
{
	int err;

	mutex_lock(vcu->ctx_ipi_binding);
	err = vcodec_send_ap_ipi(vcu, AP_IPIMSG_DEC_DEINIT);
	mutex_unlock(vcu->ctx_ipi_binding);
	return err;
}

int vcu_dec_reset(struct vdec_vcu_inst *vcu)
{
	return vcodec_send_ap_ipi(vcu, AP_IPIMSG_DEC_RESET);
}

int vcu_dec_query_cap(struct vdec_vcu_inst *vcu, unsigned int id, void *out)
{
	struct vdec_ap_ipi_query_cap msg;
	int err;

	vcu->dev = vcu_get_plat_device(vcu->ctx->dev->plat_dev);
	if (!vcu->dev)
		return -EPROBE_DEFER;

	vcu->id = (vcu->id == IPI_VCU_INIT) ? IPI_VDEC_COMMON : vcu->id;
	vcu->handler = vcu_dec_ipi_handler;

	err = vcu_ipi_register(vcu->dev, vcu->id, vcu->handler, NULL, vcu);
	if (err)
		return err;

	memset(&msg, 0, sizeof(msg));
	msg.msg_id = AP_IPIMSG_DEC_QUERY_CAP;
	msg.id = id;
	msg.ap_inst_addr = (uintptr_t)vcu;
	msg.ap_data_addr = (uintptr_t)out;

	vcu_dec_set_pid(vcu);
	return vcodec_vcu_send_msg_fds(vcu, &msg, sizeof(msg), NULL, 0);
}

int vcu_dec_set_param(struct vdec_vcu_inst *vcu, unsigned int id, void *param,
		      unsigned int size)
{
	struct vdec_ap_ipi_set_param msg;
	unsigned long *param_ptr = param;
	unsigned int i;

	memset(&msg, 0, sizeof(msg));
	msg.msg_id = AP_IPIMSG_DEC_SET_PARAM;
	msg.id = id;
	msg.vcu_inst_addr = vcu->inst_addr;
	for (i = 0; i < size && i < ARRAY_SIZE(msg.data); i++)
		msg.data[i] = (__u32)param_ptr[i];

	return vcodec_vcu_send_msg_fds(vcu, &msg, sizeof(msg), NULL, 0);
}
