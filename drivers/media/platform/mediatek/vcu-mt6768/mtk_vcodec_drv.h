/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_VCODEC_DRV_H_
#define _MTK_VCODEC_DRV_H_

#include <linux/atomic.h>
#include <linux/debugfs.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/semaphore.h>
#include <linux/videodev2.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-core.h>

#include "mtk_vcodec_pm.h"
#include "mtk_vcodec_util.h"
#include "vcodec_ipi_msg.h"

#define MTK_VCODEC_DEC_NAME		"mtk-vcodec-dec"
#define MTK_VCU_FW_VERSION		"0.2.14"

#define MTK_VCODEC_MAX_PLANES		3
#define WAIT_INTR_TIMEOUT_MS		500
#define MTK_MAX_CTRLS_HINT		16

/* Downstream MTK fourcc aliases used by stock libvpud_vcodec.so */
#ifndef V4L2_PIX_FMT_H265
#define V4L2_PIX_FMT_H265		V4L2_PIX_FMT_HEVC
#endif
#ifndef V4L2_PIX_FMT_HEIF
#define V4L2_PIX_FMT_HEIF		v4l2_fourcc('H', 'E', 'I', 'F')
#endif
#ifndef V4L2_PIX_FMT_S263
#define V4L2_PIX_FMT_S263		v4l2_fourcc('S', '2', '6', '3')
#endif
#ifndef V4L2_PIX_FMT_WMV1
#define V4L2_PIX_FMT_WMV1		v4l2_fourcc('W', 'M', 'V', '1')
#endif
#ifndef V4L2_PIX_FMT_WMV2
#define V4L2_PIX_FMT_WMV2		v4l2_fourcc('W', 'M', 'V', '2')
#endif
#ifndef V4L2_PIX_FMT_WMV3
#define V4L2_PIX_FMT_WMV3		v4l2_fourcc('W', 'M', 'V', '3')
#endif
#ifndef V4L2_PIX_FMT_WMVA
#define V4L2_PIX_FMT_WMVA		v4l2_fourcc('W', 'M', 'V', 'A')
#endif
#ifndef V4L2_PIX_FMT_WVC1
#define V4L2_PIX_FMT_WVC1		v4l2_fourcc('W', 'V', 'C', '1')
#endif

/* Private V4L2 events (do not collide with mainline standard events) */
#define V4L2_EVENT_MTK_VDEC_ERROR	(V4L2_EVENT_PRIVATE_START + 0x100)
#define V4L2_EVENT_MTK_VDEC_NOHEADER	(V4L2_EVENT_PRIVATE_START + 0x101)

/* Optional downstream V4L2 buffer flags (no-op if unused by mainline userspace) */
#ifndef V4L2_BUF_FLAG_CROP_CHANGED
#define V4L2_BUF_FLAG_CROP_CHANGED	0x00800000
#endif
#ifndef V4L2_BUF_FLAG_REF_FREED
#define V4L2_BUF_FLAG_REF_FREED		0x01000000
#endif

enum mtk_instance_type {
	MTK_INST_DECODER = 0,
	MTK_INST_ENCODER = 1,
};

enum mtk_instance_state {
	MTK_STATE_FREE = 0,
	MTK_STATE_INIT = 1,
	MTK_STATE_HEADER = 2,
	MTK_STATE_FLUSH = 3,
	MTK_STATE_ABORT = 4,
};

enum mtk_q_type {
	MTK_Q_DATA_SRC = 0,
	MTK_Q_DATA_DST = 1,
};

struct mtk_q_data {
	unsigned int visible_width;
	unsigned int visible_height;
	unsigned int coded_width;
	unsigned int coded_height;
	enum v4l2_field field;
	unsigned int bytesperline[MTK_VCODEC_MAX_PLANES];
	unsigned int sizeimage[MTK_VCODEC_MAX_PLANES];
	struct mtk_video_fmt *fmt;
};

enum mtk_dec_param {
	MTK_DEC_PARAM_NONE = 0,
	MTK_DEC_PARAM_DECODE_MODE = (1 << 0),
	MTK_DEC_PARAM_FRAME_SIZE = (1 << 1),
	MTK_DEC_PARAM_FIXED_MAX_FRAME_SIZE = (1 << 2),
	MTK_DEC_PARAM_CRC_PATH = (1 << 3),
	MTK_DEC_PARAM_GOLDEN_PATH = (1 << 4),
	MTK_DEC_PARAM_WAIT_KEY_FRAME = (1 << 5),
	MTK_DEC_PARAM_NAL_SIZE_LENGTH = (1 << 6),
	MTK_DEC_PARAM_FIXED_MAX_OUTPUT_BUFFER = (1 << 7),
	MTK_DEC_PARAM_SEC_DECODE = (1 << 8),
	MTK_DEC_PARAM_OPERATING_RATE = (1 << 9),
};

struct mtk_dec_params {
	unsigned int decode_mode;
	unsigned int frame_size_width;
	unsigned int frame_size_height;
	unsigned int fixed_max_frame_size_width;
	unsigned int fixed_max_frame_size_height;
	char *crc_path;
	char *golden_path;
	unsigned int fb_num_planes;
	unsigned int wait_key_frame;
	unsigned int nal_size_length;
	unsigned int svp_mode;
	unsigned int operating_rate;
	u64 timestamp;
	unsigned int total_frame_bufq_count;
	unsigned int queued_frame_buf_count;
};

struct mtk_vcodec_ctx {
	enum mtk_instance_type type;
	struct mtk_vcodec_dev *dev;
	struct list_head list;

	struct v4l2_fh fh;
	struct v4l2_m2m_ctx *m2m_ctx;
	struct mtk_q_data q_data[2];
	int id;
	enum mtk_instance_state state;
	enum mtk_dec_param dec_param_change;
	struct mtk_dec_params dec_params;

	const struct vdec_common_if *dec_if;
	unsigned long drv_handle;

	struct vdec_pic_info picinfo;
	int dpb_size;
	int last_dpb_size;
	int is_hdr;
	int last_is_hdr;
	unsigned int errormap_info[VB2_MAX_FRAME];
	u64 input_max_ts;

	int int_cond[MTK_VDEC_HW_NUM];
	int int_type;
	wait_queue_head_t queue[MTK_VDEC_HW_NUM];
	unsigned int irq_status;

	struct v4l2_ctrl_handler ctrl_hdl;
	struct work_struct decode_work;
	struct vdec_pic_info last_decoded_picinfo;
	struct mtk_video_dec_buf *dec_flush_buf;
	wait_queue_head_t fm_wq;
	int input_driven;
	int user_lock_hw;
	int hw_locked[MTK_VDEC_HW_NUM];
	int lock_abort;

	enum v4l2_colorspace colorspace;
	enum v4l2_ycbcr_encoding ycbcr_enc;
	enum v4l2_quantization quantization;
	enum v4l2_xfer_func xfer_func;

	int decoded_frame_cnt;
	struct mutex buf_lock;
	struct mutex worker_lock;
};

#define VDEC_MMIO_TRACE_SLOTS		8
#define VDEC_MMIO_TRACE_REGS_MAX	256

struct vdec_mmio_entry {
	u32 off;
	u32 val;
};

struct vdec_mmio_snapshot {
	u64 ts_ns;
	char tag[16];
	u32 count;
	struct vdec_mmio_entry regs[VDEC_MMIO_TRACE_REGS_MAX];
};

struct mtk_vcodec_dev {
	struct v4l2_device v4l2_dev;
	struct video_device *vfd_dec;
	struct iommu_domain *io_domain;

	struct v4l2_m2m_dev *m2m_dev_dec;
	struct platform_device *plat_dev;
	struct platform_device *vcu_plat_dev;
	struct list_head ctx_list;
	spinlock_t irqlock;
	struct mtk_vcodec_ctx *curr_dec_ctx[MTK_VDEC_HW_NUM];
	void __iomem *dec_reg_base[NUM_MAX_VDEC_REG_BASE];
	struct regmap *vdecsys;

	unsigned long id_counter;
	struct workqueue_struct *decode_workqueue;
	struct mutex dev_mutex;
	int dec_irq[MTK_VDEC_HW_NUM];
	atomic_t unexpected_irq_cnt;
	atomic_t prep_log_cnt;
	atomic_t dec_log_cnt;
	bool irq_storm_disabled;
	struct semaphore dec_sem[MTK_VDEC_HW_NUM];

	/* Temporary v6 diagnostic MMIO mappings (devm_ioremap, unreserved) */
	void __iomem *dbg_larb1;
	void __iomem *dbg_spm;
	void __iomem *dbg_infra;
	void __iomem *dbg_smi;
	void __iomem *dbg_mmsys;

	struct mtk_vcodec_pm pm;
	unsigned int dec_capability;
	struct notifier_block pm_notifier;
	bool is_codec_suspending;
	int dec_cnt;

	/* Debugfs MMIO snapshot trace for Path A reverse-engineering */
	struct dentry *dbgfs_dir;
	bool mmio_trace_en;
	struct mutex mmio_trace_lock;
	u32 mmio_trace_idx;
	u32 mmio_trace_count;
	struct vdec_mmio_snapshot *mmio_trace_buf;
};

static inline struct mtk_vcodec_ctx *fh_to_ctx(struct v4l2_fh *fh)
{
	return container_of(fh, struct mtk_vcodec_ctx, fh);
}

static inline struct mtk_vcodec_ctx *file_to_ctx(struct file *filp)
{
	return fh_to_ctx(file_to_v4l2_fh(filp));
}

static inline struct mtk_vcodec_ctx *ctrl_to_ctx(struct v4l2_ctrl *ctrl)
{
	return container_of(ctrl->handler, struct mtk_vcodec_ctx, ctrl_hdl);
}

#endif /* _MTK_VCODEC_DRV_H_ */
