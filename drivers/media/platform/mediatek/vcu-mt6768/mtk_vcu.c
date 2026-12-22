// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6768/MT6769Z Video Communication Unit (VCU) bridge for Linux 7.4.
 *
 * Adapted from stock realme MT6768 drivers/media/platform/mtk-vcu/mtk_vcu.c:
 * - Drops GCE/CMDQ dependency (MT6768 VDEC uses direct MMIO + GIC_SPI 246).
 * - Uses mainline dma_alloc_coherent + mtk-iommu 32-bit IOVA domain.
 * - Installs/closes dma-buf fds strictly inside vpud's own task context.
 * - Provides direct kernel-stack compat_ioctl (no compat_alloc_user_space).
 */

#include <linux/atomic.h>
#include <linux/build_bug.h>
#include <linux/cdev.h>
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/fdtable.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/iommu.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/sched/signal.h>
#include <linux/semaphore.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/suspend.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>

#include "mtk_vcu.h"
#include "mtk_vcu_controls.h"

MODULE_IMPORT_NS("DMA_BUF");

#define VCU_DEVNAME			"vcu"
#define VCU_FW_VER_LEN			16
#define VCU_SHMEM_SIZE			0x200000UL
#define IPI_TIMEOUT_MS			5000U
#define VCU_MAX_MVA_BUFS		128
#define VCU_MAX_CLOSE_FDS		128

#define MAP_PA_BASE_1GB			0x40000000UL
#define MAP_SHMEM_ALLOC_BASE		0x80000000UL
#define MAP_SHMEM_ALLOC_END		(MAP_SHMEM_ALLOC_BASE + VCU_SHMEM_SIZE)
#define MAP_SHMEM_COMMIT_BASE		0x88000000UL
#define MAP_SHMEM_COMMIT_END		(MAP_SHMEM_COMMIT_BASE + VCU_SHMEM_SIZE)
#define MAP_SHMEM_MM_BASE		0x200000000ULL
#define MAP_SHMEM_MM_CACHEABLE_BASE	0x400000000ULL
#define MAP_SHMEM_PA_BASE		0x800000000ULL
#define CODEC_MSK(addr)			(((addr) >> PAGE_SHIFT) & 0xFFFFUL)

struct vcu_run {
	__u32 signaled;
	char fw_ver[VCU_FW_VER_LEN];
	unsigned int dec_capability;
	unsigned int enc_capability;
};

struct vcu_ipi_desc {
	ipi_handler_t handler;
	const char *name;
	void *priv;
};

struct vcu_mva_buf {
	bool used;
	void *vaddr;
	dma_addr_t iova;
	size_t size;
	atomic_t ref_cnt;
};

struct mtk_vcu {
	struct device *dev;
	struct iommu_domain *io_domain;
	u64 vdec_reg_base;
	u64 vdec_reg_len;

	void *shmem_va;
	uintptr_t shmem_user_vma;
	size_t shmem_len;

	struct vcu_run run;
	struct vcu_ipi_desc ipi_desc[IPI_MAX];
	struct mutex vcu_mutex[VCU_CODEC_MAX];
	struct mutex ctx_ipi_binding[VCU_CODEC_MAX];
	struct mutex vcu_share;
	struct mutex vpud_file_mutex;
	struct mutex mva_lock;

	wait_queue_head_t ack_wq[VCU_CODEC_MAX];
	bool ipi_id_ack[IPI_MAX];
	wait_queue_head_t get_wq[VCU_CODEC_MAX];
	atomic_t ipi_got[VCU_CODEC_MAX];
	atomic_t ipi_done[VCU_CODEC_MAX];
	struct share_obj user_obj[VCU_CODEC_MAX];

	/* Pending fds to install into vpud's own context during vcu_ipi_get */
	struct vcu_pending_fd pending_fds[VCU_MAX_PENDING_FDS];
	unsigned int num_pending_fds;
	spinlock_t fd_queue_lock;
	int close_fds[VCU_MAX_CLOSE_FDS];
	unsigned int close_fd_cnt;

	struct vcu_mva_buf mva_bufs[VCU_MAX_MVA_BUFS];

	struct log_test_nofuse *vdec_log_info;
	wait_queue_head_t vdec_log_get_wq;
	atomic_t vdec_log_got;

	dev_t vcu_devno;
	struct cdev vcu_cdev;
	struct class *vcu_class;
	struct device *vcu_device;
	const char *vcuname;
	int vcuid;

	struct task_struct *vcud_task;
	struct files_struct *vcud_files;
	u32 vpud_gen;
	int open_cnt;
	bool abort;
	bool is_entering_suspend;
	struct semaphore vpud_killed;
	spinlock_t vpud_sig_lock;
	int vpud_is_going_down;
	struct notifier_block pm_nb;
};

static struct mtk_vcu *g_vcu;

static inline unsigned int ipi_id_to_inst_id(int id)
{
	if (id >= IPI_VCU_INIT && id < IPI_VENC_COMMON)
		return VCU_VDEC;
	return VCU_VENC;
}

static bool vcu_running(const struct mtk_vcu *vcu)
{
	return vcu && vcu->run.signaled != 0;
}

static void vcu_drain_close_fds_current(struct mtk_vcu *vcu)
{
	int to_close[VCU_MAX_CLOSE_FDS];
	unsigned int cnt, i;
	unsigned long flags;

	spin_lock_irqsave(&vcu->fd_queue_lock, flags);
	cnt = vcu->close_fd_cnt;
	if (cnt) {
		memcpy(to_close, vcu->close_fds, cnt * sizeof(int));
		vcu->close_fd_cnt = 0;
	}
	spin_unlock_irqrestore(&vcu->fd_queue_lock, flags);

	for (i = 0; i < cnt; i++) {
		if (to_close[i] >= 0)
			close_fd(to_close[i]);
	}
}

void vcu_queue_close_fd_in_vpud(int fd)
{
	unsigned long flags;

	if (!g_vcu || fd < 0)
		return;

	spin_lock_irqsave(&g_vcu->fd_queue_lock, flags);
	if (g_vcu->vcud_task && g_vcu->close_fd_cnt < VCU_MAX_CLOSE_FDS)
		g_vcu->close_fds[g_vcu->close_fd_cnt++] = fd;
	spin_unlock_irqrestore(&g_vcu->fd_queue_lock, flags);
}
EXPORT_SYMBOL_GPL(vcu_queue_close_fd_in_vpud);

int vcu_install_fd_in_vpud(struct dma_buf *dmabuf, dma_addr_t dma_addr,
			   size_t size)
{
	int fd;

	if (!dmabuf)
		return -1;

	mtk_vcu_ion_register_dmabuf(dmabuf, dma_addr, size);
	get_dma_buf(dmabuf);
	fd = dma_buf_fd(dmabuf, O_CLOEXEC);
	if (fd < 0) {
		dma_buf_put(dmabuf);
		pr_err("[VCU] dma_buf_fd failed: %d\n", fd);
		return fd;
	}
	return fd;
}
EXPORT_SYMBOL_GPL(vcu_install_fd_in_vpud);

u32 vcu_get_vpud_gen(void)
{
	return g_vcu ? READ_ONCE(g_vcu->vpud_gen) : 0;
}
EXPORT_SYMBOL_GPL(vcu_get_vpud_gen);

static void vcu_install_pending_fds_current(struct mtk_vcu *vcu)
{
	struct vcu_pending_fd local[VCU_MAX_PENDING_FDS];
	unsigned int cnt, i;
	unsigned long flags;

	spin_lock_irqsave(&vcu->fd_queue_lock, flags);
	cnt = vcu->num_pending_fds;
	if (cnt) {
		memcpy(local, vcu->pending_fds, cnt * sizeof(local[0]));
		vcu->num_pending_fds = 0;
	}
	spin_unlock_irqrestore(&vcu->fd_queue_lock, flags);

	for (i = 0; i < cnt; i++) {
		int fd = vcu_install_fd_in_vpud(local[i].dmabuf,
						local[i].dma_addr,
						local[i].size);
		if (local[i].target_fd_slot)
			*local[i].target_fd_slot = (fd >= 0) ? (__u64)fd : 0;
		if (local[i].target_fd_s32)
			*local[i].target_fd_s32 = fd;
		if (local[i].save_buf_fd)
			*local[i].save_buf_fd = fd;
		if (local[i].save_buf_fd_s32)
			*local[i].save_buf_fd_s32 = fd;
	}
}

static int vcu_init_ipi_handler(void *data, unsigned int len, void *priv)
{
	struct mtk_vcu *vcu = priv;
	struct vcu_run *run = data;
	int i;

	if (len < sizeof(*run))
		return -EINVAL;

	if (vcu->run.signaled == 1U && run->signaled == 0U) {
		vcu->abort = true;
		for (i = 0; i < IPI_MAX; i++)
			vcu->ipi_id_ack[i] = true;
		for (i = 0; i < VCU_CODEC_MAX; i++) {
			atomic_set(&vcu->ipi_got[i], 1);
			atomic_set(&vcu->ipi_done[i], 0);
			memset(&vcu->user_obj[i], 0, sizeof(vcu->user_obj[i]));
			wake_up(&vcu->get_wq[i]);
			wake_up(&vcu->ack_wq[i]);
		}
		atomic_set(&vcu->vdec_log_got, 1);
		wake_up(&vcu->vdec_log_get_wq);
		vcu->run.signaled = 0;
		dev_info(vcu->dev, "[VCU] vpud stopped cleanly\n");
		return 0;
	}

	if (!vcu->vcud_task) {
		vcu->vcud_task = current;
		vcu->vcud_files = current->files;
	}

	vcu->run.signaled = run->signaled;
	strscpy(vcu->run.fw_ver, run->fw_ver, sizeof(vcu->run.fw_ver));
	vcu->run.dec_capability = run->dec_capability;
	vcu->run.enc_capability = run->enc_capability;

	dev_info(vcu->dev, "[VCU] vpud ready: ver=%s dec_cap=0x%x enc_cap=0x%x\n",
		 vcu->run.fw_ver, vcu->run.dec_capability,
		 vcu->run.enc_capability);
	return 0;
}

int vcu_ipi_register(struct platform_device *pdev, enum ipi_id id,
		     ipi_handler_t handler, const char *name, void *priv)
{
	struct mtk_vcu *vcu;
	unsigned int i;

	if (!pdev)
		return -EPROBE_DEFER;
	vcu = platform_get_drvdata(pdev);
	if (!vcu)
		return -EPROBE_DEFER;
	if (id < IPI_VCU_INIT || id >= IPI_MAX || !handler)
		return -EINVAL;

	i = ipi_id_to_inst_id(id);
	mutex_lock(&vcu->vcu_mutex[i]);
	vcu->ipi_desc[id].name = name;
	vcu->ipi_desc[id].handler = handler;
	vcu->ipi_desc[id].priv = priv;
	mutex_unlock(&vcu->vcu_mutex[i]);
	return 0;
}
EXPORT_SYMBOL_GPL(vcu_ipi_register);

int vcu_ipi_send_with_fds(struct platform_device *pdev, enum ipi_id id,
			  void *buf, unsigned int len, void *priv,
			  struct vcu_pending_fd *fds, unsigned int num_fds)
{
	struct mtk_vcu *vcu;
	unsigned int i;
	unsigned long flags;
	int ret;

	if (!pdev)
		return -ENODEV;
	vcu = platform_get_drvdata(pdev);
	if (!vcu)
		return -ENODEV;
	if (id <= IPI_VCU_INIT || id >= IPI_MAX || !buf || len > SHARE_BUF_SIZE)
		return -EINVAL;
	if (!vcu_running(vcu)) {
		dev_err(&pdev->dev, "[VCU] vpud is not running\n");
		return -EAGAIN;
	}

	i = ipi_id_to_inst_id(id);
	mutex_lock(&vcu->vcu_mutex[i]);
	if (vcu->abort) {
		mutex_unlock(&vcu->vcu_mutex[i]);
		return -EIO;
	}

	vcu->ipi_id_ack[id] = false;
	vcu->ipi_desc[id].priv = priv;

	spin_lock_irqsave(&vcu->fd_queue_lock, flags);
	if (fds && num_fds) {
		unsigned int n = min_t(unsigned int, num_fds, VCU_MAX_PENDING_FDS);

		memcpy(vcu->pending_fds, fds, n * sizeof(*fds));
		vcu->num_pending_fds = n;
	} else {
		vcu->num_pending_fds = 0;
	}
	spin_unlock_irqrestore(&vcu->fd_queue_lock, flags);

	memcpy(vcu->user_obj[i].share_buf, buf, len);
	vcu->user_obj[i].len = len;
	vcu->user_obj[i].id = id;
	atomic_set(&vcu->ipi_got[i], 1);
	atomic_set(&vcu->ipi_done[i], 0);
	wake_up(&vcu->get_wq[i]);

	ret = wait_event_timeout(vcu->ack_wq[i], vcu->ipi_id_ack[id],
				 msecs_to_jiffies(IPI_TIMEOUT_MS));
	vcu->ipi_id_ack[id] = false;

	if (vcu->abort || ret == 0) {
		dev_err(&pdev->dev, "[VCU] ipi %d ack timeout (ret=%d abort=%d)\n",
			id, ret, vcu->abort);
		spin_lock_irqsave(&vcu->fd_queue_lock, flags);
		vcu->num_pending_fds = 0;
		spin_unlock_irqrestore(&vcu->fd_queue_lock, flags);
		mutex_unlock(&vcu->vcu_mutex[i]);
		return -EIO;
	}

	mutex_unlock(&vcu->vcu_mutex[i]);

	while (!vcu->abort && atomic_read(&vcu->ipi_done[i]) == 0)
		cond_resched();

	return 0;
}
EXPORT_SYMBOL_GPL(vcu_ipi_send_with_fds);

int vcu_ipi_send(struct platform_device *pdev, enum ipi_id id, void *buf,
		 unsigned int len, void *priv)
{
	return vcu_ipi_send_with_fds(pdev, id, buf, len, priv, NULL, 0);
}
EXPORT_SYMBOL_GPL(vcu_ipi_send);

static int vcu_ipi_handler(struct mtk_vcu *vcu, struct share_obj *rcv_obj)
{
	struct vcu_ipi_desc *ipi_desc = vcu->ipi_desc;
	unsigned int i = ipi_id_to_inst_id(rcv_obj->id);
	int non_ack;

	if (rcv_obj->id < 0 || rcv_obj->id >= IPI_MAX ||
	    !ipi_desc[rcv_obj->id].handler) {
		dev_err(vcu->dev, "[VCU] no handler for ipi id=%d\n", rcv_obj->id);
		return -EINVAL;
	}

	non_ack = ipi_desc[rcv_obj->id].handler(rcv_obj->share_buf, rcv_obj->len,
						ipi_desc[rcv_obj->id].priv);
	if (rcv_obj->id > IPI_VCU_INIT && non_ack == 0) {
		vcu->ipi_id_ack[rcv_obj->id] = true;
		wake_up(&vcu->ack_wq[i]);
	}
	return 0;
}

static int vcu_ipi_get(struct mtk_vcu *vcu, void __user *uarg)
{
	struct share_obj s;
	unsigned int i;
	int ret;

	if (copy_from_user(&s, uarg, sizeof(s)))
		return -EFAULT;

	i = ipi_id_to_inst_id(s.id);
	vcu_drain_close_fds_current(vcu);

	atomic_set(&vcu->ipi_done[i], 1);
	ret = wait_event_freezable(vcu->get_wq[i],
				   atomic_read(&vcu->ipi_got[i]) != 0);
	if (ret)
		return ret;

	if (i == VCU_VDEC)
		vcu_install_pending_fds_current(vcu);

	if (copy_to_user(uarg, &vcu->user_obj[i], sizeof(s)))
		ret = -EFAULT;
	atomic_set(&vcu->ipi_got[i], 0);
	return ret;
}

static int vcu_log_get(struct mtk_vcu *vcu, void __user *uarg)
{
	int ret;

	ret = wait_event_freezable(vcu->vdec_log_get_wq,
				   atomic_read(&vcu->vdec_log_got) != 0);
	if (ret)
		return ret;

	if (copy_to_user(uarg, vcu->vdec_log_info, sizeof(*vcu->vdec_log_info)))
		ret = -EFAULT;
	atomic_set(&vcu->vdec_log_got, 0);
	return ret;
}

static int vcu_mva_alloc(struct mtk_vcu *vcu, struct mem_obj *m)
{
	int idx;
	size_t aligned;

	if (!m->len || m->len > (128UL << 20))
		return -EINVAL;
	aligned = PAGE_ALIGN(m->len);

	mutex_lock(&vcu->mva_lock);
	for (idx = 0; idx < VCU_MAX_MVA_BUFS; idx++) {
		if (!vcu->mva_bufs[idx].used)
			break;
	}
	if (idx == VCU_MAX_MVA_BUFS) {
		mutex_unlock(&vcu->mva_lock);
		return -ENOMEM;
	}

	vcu->mva_bufs[idx].vaddr = dma_alloc_coherent(vcu->dev, aligned,
						      &vcu->mva_bufs[idx].iova,
						      GFP_KERNEL | __GFP_ZERO);
	if (!vcu->mva_bufs[idx].vaddr) {
		mutex_unlock(&vcu->mva_lock);
		return -ENOMEM;
	}
	vcu->mva_bufs[idx].used = true;
	vcu->mva_bufs[idx].size = aligned;
	atomic_set(&vcu->mva_bufs[idx].ref_cnt, 1);

	m->iova = vcu->mva_bufs[idx].iova;
	m->va = CODEC_MSK((uintptr_t)vcu->mva_bufs[idx].vaddr);
	m->pa = 0;
	mutex_unlock(&vcu->mva_lock);
	pr_info_ratelimited("[VCU] mva_alloc iova=0x%llx len=%zu\n",
			    (unsigned long long)m->iova, aligned);
	return 0;
}

static int vcu_mva_free(struct mtk_vcu *vcu, struct mem_obj *m)
{
	int idx;

	mutex_lock(&vcu->mva_lock);
	for (idx = 0; idx < VCU_MAX_MVA_BUFS; idx++) {
		if (!vcu->mva_bufs[idx].used)
			continue;
		if (vcu->mva_bufs[idx].iova == (dma_addr_t)m->iova) {
			dma_free_coherent(vcu->dev, vcu->mva_bufs[idx].size,
					  vcu->mva_bufs[idx].vaddr,
					  vcu->mva_bufs[idx].iova);
			memset(&vcu->mva_bufs[idx], 0,
			       sizeof(vcu->mva_bufs[idx]));
			mutex_unlock(&vcu->mva_lock);
			return 0;
		}
	}
	mutex_unlock(&vcu->mva_lock);
	return -EINVAL;
}

static int mtk_vcu_open(struct inode *inode, struct file *file)
{
	struct mtk_vcu *vcu = g_vcu;
	unsigned long flags;

	if (!vcu)
		return -ENODEV;

	mutex_lock(&vcu->vpud_file_mutex);
	if (strcmp(current->comm, "vpud") == 0) {
		vcu->vcud_task = current;
		vcu->vcud_files = current->files;
		vcu->vpud_gen++;
	}
	vcu->open_cnt++;
	vcu->abort = false;
	spin_lock_irqsave(&vcu->vpud_sig_lock, flags);
	vcu->vpud_is_going_down = 0;
	spin_unlock_irqrestore(&vcu->vpud_sig_lock, flags);
	mutex_unlock(&vcu->vpud_file_mutex);

	file->private_data = vcu;
	dev_info(vcu->dev, "[VCU] open by %s (pid=%d, open_cnt=%d)\n",
		 current->comm, current->tgid, vcu->open_cnt);
	return 0;
}

static int mtk_vcu_release(struct inode *inode, struct file *file)
{
	struct mtk_vcu *vcu = file->private_data;
	unsigned long flags;
	int i;

	if (!vcu)
		return 0;

	mutex_lock(&vcu->vpud_file_mutex);
	if (vcu->open_cnt > 0)
		vcu->open_cnt--;
	dev_info(vcu->dev, "[VCU] release by %s (open_cnt=%d)\n",
		 current->comm, vcu->open_cnt);
	if (vcu->open_cnt == 0) {
		vcu->abort = true;
		vcu->run.signaled = 0;
		vcu->vcud_task = NULL;
		vcu->vcud_files = NULL;
		spin_lock_irqsave(&vcu->fd_queue_lock, flags);
		vcu->close_fd_cnt = 0;
		vcu->num_pending_fds = 0;
		spin_unlock_irqrestore(&vcu->fd_queue_lock, flags);
		for (i = 0; i < IPI_MAX; i++)
			vcu->ipi_id_ack[i] = true;
		for (i = 0; i < VCU_CODEC_MAX; i++)
			wake_up(&vcu->ack_wq[i]);
	}
	mutex_unlock(&vcu->vpud_file_mutex);
	return 0;
}

static int mtk_vcu_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct mtk_vcu *vcu = file->private_data;
	unsigned long length = vma->vm_end - vma->vm_start;
	u64 pa_start = (u64)vma->vm_pgoff << PAGE_SHIFT;
	u64 pa_end = pa_start + length;

	if (!vcu)
		return -ENODEV;

	/* Direct VDEC MMIO register mapping (0x16000000..0x16040000) */
	if (pa_start < MAP_PA_BASE_1GB) {
		if (pa_start >= vcu->vdec_reg_base &&
		    pa_end <= vcu->vdec_reg_base + vcu->vdec_reg_len) {
			vma->vm_page_prot = pgprot_device(vma->vm_page_prot);
			return io_remap_pfn_range(vma, vma->vm_start,
						  pa_start >> PAGE_SHIFT,
						  length, vma->vm_page_prot);
		}
		dev_err(vcu->dev, "[VCU] rejected MMIO mmap 0x%llx len 0x%lx\n",
			pa_start, length);
		return -EINVAL;
	}

	if (pa_start >= MAP_SHMEM_ALLOC_BASE && pa_end <= MAP_SHMEM_ALLOC_END) {
		return remap_vmalloc_range(vma, vcu->shmem_va,
					   (pa_start - MAP_SHMEM_ALLOC_BASE) >>
					   PAGE_SHIFT);
	}

	if (pa_start >= MAP_SHMEM_COMMIT_BASE && pa_end <= MAP_SHMEM_COMMIT_END) {
		vcu->shmem_user_vma = vma->vm_start;
		return remap_vmalloc_range(vma, vcu->shmem_va,
					   (pa_start - MAP_SHMEM_COMMIT_BASE) >>
					   PAGE_SHIFT);
	}

	if (pa_start >= MAP_SHMEM_MM_BASE && pa_start < MAP_SHMEM_PA_BASE) {
		u64 iova_base = (pa_start >= MAP_SHMEM_MM_CACHEABLE_BASE) ?
				(pa_start - MAP_SHMEM_MM_CACHEABLE_BASE) :
				(pa_start - MAP_SHMEM_MM_BASE);
		unsigned long start = vma->vm_start;
		unsigned long pos = 0;

		if (!vcu->io_domain)
			return -ENODEV;
		if (pa_start < MAP_SHMEM_MM_CACHEABLE_BASE)
			vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);

		while (pos < length) {
			phys_addr_t pa = iommu_iova_to_phys(vcu->io_domain,
							    iova_base + pos);
			if (!pa) {
				dev_err(vcu->dev, "[VCU] iova_to_phys fail iova=0x%llx\n",
					iova_base + pos);
				return -EINVAL;
			}
			if (remap_pfn_range(vma, start + pos, pa >> PAGE_SHIFT,
					    PAGE_SIZE, vma->vm_page_prot))
				return -EAGAIN;
			pos += PAGE_SIZE;
		}
		return 0;
	}

	dev_err(vcu->dev, "[VCU] unsupported mmap offset=0x%llx len=0x%lx\n",
		pa_start, length);
	return -EINVAL;
}

static long mtk_vcu_unlocked_ioctl(struct file *file, unsigned int cmd,
				   unsigned long arg)
{
	struct mtk_vcu *vcu = file->private_data;
	void __user *uarg = (void __user *)arg;

	if (!vcu)
		return -ENODEV;

	switch (cmd) {
	case VCU_SET_OBJECT: {
		struct share_obj s;
		int ret;

		vcu_drain_close_fds_current(vcu);
		if (copy_from_user(&s, uarg, sizeof(s)))
			return -EFAULT;
		if (s.len > SHARE_BUF_SIZE || s.id >= IPI_MAX || s.id < IPI_VCU_INIT)
			return -EINVAL;
		ret = vcu_ipi_handler(vcu, &s);
		if (copy_to_user(uarg, &s, sizeof(s)))
			return -EFAULT;
		return ret;
	}
	case VCU_GET_OBJECT:
		return vcu_ipi_get(vcu, uarg);
	case VCU_GET_LOG_OBJECT:
		return vcu_log_get(vcu, uarg);
	case VCU_MVA_ALLOCATION: {
		struct mem_obj m;
		int ret;

		if (copy_from_user(&m, uarg, sizeof(m)))
			return -EFAULT;
		ret = vcu_mva_alloc(vcu, &m);
		if (ret) {
			m.va = (u64)-1;
			m.pa = (u64)-1;
			m.iova = (u64)-1;
			if (copy_to_user(uarg, &m, sizeof(m)))
				return -EFAULT;
			return ret;
		}
		return copy_to_user(uarg, &m, sizeof(m)) ? -EFAULT : 0;
	}
	case VCU_MVA_FREE: {
		struct mem_obj m;
		int ret;

		if (copy_from_user(&m, uarg, sizeof(m)))
			return -EFAULT;
		ret = vcu_mva_free(vcu, &m);
		if (ret)
			return ret;
		m.va = 0;
		m.pa = 0;
		m.iova = 0;
		return copy_to_user(uarg, &m, sizeof(m)) ? -EFAULT : 0;
	}
	case VCU_CACHE_FLUSH_ALL:
	case VCU_CACHE_FLUSH_BUFF:
	case VCU_CACHE_INVALIDATE_BUFF:
	case VCU_SET_MMAP_TYPE:
		/* All VCU/ION buffers are dma_alloc_coherent on MT6768 */
		return 0;
	case VCU_PA_ALLOCATION:
	case VCU_PA_FREE:
	case VCU_GCE_SET_CMD_FLUSH:
	case VCU_GCE_WAIT_CALLBACK:
		/* MT6768 VDEC uses direct GIC_SPI 246, not GCE/CMDQ */
		return -EOPNOTSUPP;
	default:
		dev_info(vcu->dev, "[VCU] unknown ioctl cmd=0x%x\n", cmd);
		return -ENOTTY;
	}
}

static_assert(sizeof(struct share_obj) == 72);

#if IS_ENABLED(CONFIG_COMPAT)
static_assert(sizeof(struct compat_mem_obj) == 24);

static long mtk_vcu_compat_ioctl(struct file *file, unsigned int cmd,
				 unsigned long arg)
{
	struct mtk_vcu *vcu = file->private_data;
	void __user *uarg = compat_ptr(arg);

	if (!vcu)
		return -ENODEV;

	switch (cmd) {
	case COMPAT_VCU_MVA_ALLOCATION: {
		struct compat_mem_obj m32;
		struct mem_obj m;
		int ret;

		if (copy_from_user(&m32, uarg, sizeof(m32)))
			return -EFAULT;
		m.iova = m32.iova;
		m.len = m32.len;
		m.pa = m32.pa;
		m.va = m32.va;
		ret = vcu_mva_alloc(vcu, &m);
		if (ret) {
			m32.va = (compat_u64)-1;
			m32.pa = (compat_u64)-1;
			m32.iova = (compat_ulong_t)-1;
			if (copy_to_user(uarg, &m32, sizeof(m32)))
				return -EFAULT;
			return ret;
		}
		m32.iova = (compat_ulong_t)m.iova;
		m32.len = m.len;
		m32.pa = (compat_u64)m.pa;
		m32.va = (compat_u64)m.va;
		return copy_to_user(uarg, &m32, sizeof(m32)) ? -EFAULT : 0;
	}
	case COMPAT_VCU_MVA_FREE: {
		struct compat_mem_obj m32;
		struct mem_obj m;
		int ret;

		if (copy_from_user(&m32, uarg, sizeof(m32)))
			return -EFAULT;
		m.iova = m32.iova;
		m.len = m32.len;
		m.pa = m32.pa;
		m.va = m32.va;
		ret = vcu_mva_free(vcu, &m);
		if (ret)
			return ret;
		m32.va = 0;
		m32.pa = 0;
		m32.iova = 0;
		return copy_to_user(uarg, &m32, sizeof(m32)) ? -EFAULT : 0;
	}
	case COMPAT_VCU_CACHE_FLUSH_ALL:
	case COMPAT_VCU_CACHE_FLUSH_BUFF:
	case COMPAT_VCU_CACHE_INVALIDATE_BUFF:
		return 0;
	case COMPAT_VCU_PA_ALLOCATION:
	case COMPAT_VCU_PA_FREE:
		return -EOPNOTSUPP;
	default:
		return mtk_vcu_unlocked_ioctl(file, cmd, (unsigned long)uarg);
	}
}
#endif

static const struct file_operations vcu_fops = {
	.owner = THIS_MODULE,
	.open = mtk_vcu_open,
	.release = mtk_vcu_release,
	.mmap = mtk_vcu_mmap,
	.unlocked_ioctl = mtk_vcu_unlocked_ioctl,
#if IS_ENABLED(CONFIG_COMPAT)
	.compat_ioctl = mtk_vcu_compat_ioctl,
#endif
};

/* Exported helpers consumed by mtk-vcodec-dec-mt6768 */
struct platform_device *vcu_get_plat_device(struct platform_device *pdev)
{
	struct device_node *np;
	struct platform_device *vcu_pdev;

	np = of_parse_phandle(pdev->dev.of_node, "mediatek,vcu", 0);
	if (!np)
		return NULL;
	vcu_pdev = of_find_device_by_node(np);
	of_node_put(np);
	return vcu_pdev;
}
EXPORT_SYMBOL_GPL(vcu_get_plat_device);

int vcu_load_firmware(struct platform_device *pdev)
{
	return pdev ? 0 : -EINVAL;
}
EXPORT_SYMBOL_GPL(vcu_load_firmware);

bool vcu_is_running(struct platform_device *pdev)
{
	struct mtk_vcu *vcu = pdev ? platform_get_drvdata(pdev) : NULL;

	return vcu_running(vcu);
}
EXPORT_SYMBOL_GPL(vcu_is_running);

int vcu_compare_version(struct platform_device *pdev, const char *expected)
{
	struct mtk_vcu *vcu = pdev ? platform_get_drvdata(pdev) : NULL;

	if (!vcu || !expected)
		return -1;
	return strcmp(vcu->run.fw_ver, expected);
}
EXPORT_SYMBOL_GPL(vcu_compare_version);

unsigned int vcu_get_vdec_hw_capa(struct platform_device *pdev)
{
	struct mtk_vcu *vcu = pdev ? platform_get_drvdata(pdev) : NULL;

	return vcu ? vcu->run.dec_capability : 0;
}
EXPORT_SYMBOL_GPL(vcu_get_vdec_hw_capa);

unsigned int vcu_get_venc_hw_capa(struct platform_device *pdev)
{
	struct mtk_vcu *vcu = pdev ? platform_get_drvdata(pdev) : NULL;

	return vcu ? vcu->run.enc_capability : 0;
}
EXPORT_SYMBOL_GPL(vcu_get_venc_hw_capa);

void *vcu_mapping_dm_addr(struct platform_device *pdev, uintptr_t dtcm_dmem_addr)
{
	struct mtk_vcu *vcu = pdev ? platform_get_drvdata(pdev) : NULL;
	uintptr_t off;

	if (!vcu || !vcu->shmem_va || !dtcm_dmem_addr)
		return NULL;
	if (dtcm_dmem_addr < vcu->shmem_user_vma)
		return NULL;
	off = dtcm_dmem_addr - vcu->shmem_user_vma;
	if (off >= vcu->shmem_len) {
		dev_err(vcu->dev, "[VCU] invalid dmem addr 0x%lx (base=0x%lx)\n",
			(unsigned long)dtcm_dmem_addr,
			(unsigned long)vcu->shmem_user_vma);
		return NULL;
	}
	return (u8 *)vcu->shmem_va + off;
}
EXPORT_SYMBOL_GPL(vcu_mapping_dm_addr);

void vcu_get_task(struct task_struct **task, struct files_struct **f, int reset)
{
	if (!g_vcu) {
		*task = NULL;
		*f = NULL;
		return;
	}
	if (reset) {
		g_vcu->vcud_task = NULL;
		g_vcu->vcud_files = NULL;
	}
	*task = g_vcu->vcud_task;
	*f = g_vcu->vcud_files;
}
EXPORT_SYMBOL_GPL(vcu_get_task);

void vcu_get_file_lock(void)
{
	if (g_vcu)
		mutex_lock(&g_vcu->vpud_file_mutex);
}
EXPORT_SYMBOL_GPL(vcu_get_file_lock);

void vcu_put_file_lock(void)
{
	if (g_vcu)
		mutex_unlock(&g_vcu->vpud_file_mutex);
}
EXPORT_SYMBOL_GPL(vcu_put_file_lock);

int vcu_get_sig_lock(unsigned long *flags)
{
	if (!g_vcu)
		return 0;
	return spin_trylock_irqsave(&g_vcu->vpud_sig_lock, *flags);
}
EXPORT_SYMBOL_GPL(vcu_get_sig_lock);

void vcu_put_sig_lock(unsigned long flags)
{
	if (g_vcu)
		spin_unlock_irqrestore(&g_vcu->vpud_sig_lock, flags);
}
EXPORT_SYMBOL_GPL(vcu_put_sig_lock);

int vcu_check_vpud_alive(void)
{
	return (g_vcu && g_vcu->vpud_is_going_down == 0) ? 1 : 0;
}
EXPORT_SYMBOL_GPL(vcu_check_vpud_alive);

int vcu_get_ctx_ipi_binding_lock(struct platform_device *pdev,
				 struct mutex **mutex, unsigned long type)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);

	if (!vcu || type >= VCU_CODEC_MAX)
		return -EINVAL;
	*mutex = &vcu->ctx_ipi_binding[type];
	return 0;
}
EXPORT_SYMBOL_GPL(vcu_get_ctx_ipi_binding_lock);

int vcu_set_codec_ctx(struct platform_device *pdev, void *codec_ctx,
		      struct vb2_buffer *src_vb, struct vb2_buffer *dst_vb,
		      unsigned long type)
{
	return 0;
}
EXPORT_SYMBOL_GPL(vcu_set_codec_ctx);

int vcu_clear_codec_ctx(struct platform_device *pdev, void *codec_ctx,
			unsigned long type)
{
	return 0;
}
EXPORT_SYMBOL_GPL(vcu_clear_codec_ctx);

static int mtk_vcu_suspend(struct device *dev)
{
	struct mtk_vcu *vcu = dev_get_drvdata(dev);

	if (vcu && vcu_running(vcu) &&
	    atomic_read(&vcu->ipi_done[VCU_VDEC]) == 0) {
		dev_info(dev, "[VCU] suspend busy (vdec ipi in flight)\n");
		return -EBUSY;
	}
	return 0;
}

static int mtk_vcu_resume(struct device *dev)
{
	return 0;
}

static int mtk_vcu_pm_notifier(struct notifier_block *nb, unsigned long action,
			       void *data)
{
	struct mtk_vcu *vcu = container_of(nb, struct mtk_vcu, pm_nb);

	if (action == PM_SUSPEND_PREPARE)
		vcu->is_entering_suspend = true;
	else if (action == PM_POST_SUSPEND)
		vcu->is_entering_suspend = false;
	return NOTIFY_DONE;
}

static int mtk_vcu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_vcu *vcu;
	u32 reg_range[2] = { 0x16000000, 0x40000 };
	int i, ret;

	vcu = devm_kzalloc(dev, sizeof(*vcu), GFP_KERNEL);
	if (!vcu)
		return -ENOMEM;

	vcu->dev = dev;
	of_property_read_u32(dev->of_node, "mediatek,vcuid", &vcu->vcuid);
	if (of_property_read_string(dev->of_node, "mediatek,vcuname",
				    &vcu->vcuname))
		vcu->vcuname = VCU_DEVNAME;
	of_property_read_u32_array(dev->of_node, "mediatek,vdec-reg-range",
				   reg_range, 2);
	vcu->vdec_reg_base = reg_range[0];
	vcu->vdec_reg_len = reg_range[1];

	/* Match mtk-iommu 32-bit single_domain */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	vcu->io_domain = iommu_get_domain_for_dev(dev);
	if (!vcu->io_domain) {
		dev_info(dev, "[VCU] deferring until mtk-iommu domain ready\n");
		return -EPROBE_DEFER;
	}

	/* Allow LARB1/VDEC power domain to stay off-0 when idle */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	mutex_init(&vcu->vcu_share);
	mutex_init(&vcu->vpud_file_mutex);
	mutex_init(&vcu->mva_lock);
	spin_lock_init(&vcu->fd_queue_lock);
	spin_lock_init(&vcu->vpud_sig_lock);
	sema_init(&vcu->vpud_killed, 1);
	init_waitqueue_head(&vcu->vdec_log_get_wq);
	atomic_set(&vcu->vdec_log_got, 0);

	for (i = 0; i < VCU_CODEC_MAX; i++) {
		mutex_init(&vcu->vcu_mutex[i]);
		mutex_init(&vcu->ctx_ipi_binding[i]);
		init_waitqueue_head(&vcu->ack_wq[i]);
		init_waitqueue_head(&vcu->get_wq[i]);
		atomic_set(&vcu->ipi_got[i], 0);
		atomic_set(&vcu->ipi_done[i], 1);
	}

	vcu->vdec_log_info = devm_kzalloc(dev, sizeof(*vcu->vdec_log_info),
					  GFP_KERNEL);
	if (!vcu->vdec_log_info)
		return -ENOMEM;

	vcu->shmem_len = VCU_SHMEM_SIZE;
	vcu->shmem_va = vmalloc_user(VCU_SHMEM_SIZE);
	if (!vcu->shmem_va)
		return -ENOMEM;

	platform_set_drvdata(pdev, vcu);
	g_vcu = vcu;

	vcu_ipi_register(pdev, IPI_VCU_INIT, vcu_init_ipi_handler,
			 "vcu_init", vcu);

	ret = alloc_chrdev_region(&vcu->vcu_devno, 0, 1, vcu->vcuname);
	if (ret)
		goto err_free_shmem;

	cdev_init(&vcu->vcu_cdev, &vcu_fops);
	vcu->vcu_cdev.owner = THIS_MODULE;
	ret = cdev_add(&vcu->vcu_cdev, vcu->vcu_devno, 1);
	if (ret)
		goto err_unreg_chrdev;

	vcu->vcu_class = class_create(vcu->vcuname);
	if (IS_ERR(vcu->vcu_class)) {
		ret = PTR_ERR(vcu->vcu_class);
		goto err_cdev_del;
	}

	vcu->vcu_device = device_create(vcu->vcu_class, dev, vcu->vcu_devno,
					NULL, "%s", vcu->vcuname);
	if (IS_ERR(vcu->vcu_device)) {
		ret = PTR_ERR(vcu->vcu_device);
		goto err_class_destroy;
	}

	ret = mtk_vcu_ion_compat_init(dev);
	if (ret)
		goto err_dev_destroy;

	vcu->pm_nb.notifier_call = mtk_vcu_pm_notifier;
	register_pm_notifier(&vcu->pm_nb);

	dev_info(dev, "[VCU] MT6768 VCU ready (/dev/%s, /dev/ion, vdec=0x%llx+0x%llx)\n",
		 vcu->vcuname, vcu->vdec_reg_base, vcu->vdec_reg_len);
	return 0;

err_dev_destroy:
	device_destroy(vcu->vcu_class, vcu->vcu_devno);
err_class_destroy:
	class_destroy(vcu->vcu_class);
err_cdev_del:
	cdev_del(&vcu->vcu_cdev);
err_unreg_chrdev:
	unregister_chrdev_region(vcu->vcu_devno, 1);
err_free_shmem:
	vfree(vcu->shmem_va);
	g_vcu = NULL;
	return ret;
}

static void mtk_vcu_remove(struct platform_device *pdev)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);
	int i;

	unregister_pm_notifier(&vcu->pm_nb);
	mtk_vcu_ion_compat_exit();
	device_destroy(vcu->vcu_class, vcu->vcu_devno);
	class_destroy(vcu->vcu_class);
	cdev_del(&vcu->vcu_cdev);
	unregister_chrdev_region(vcu->vcu_devno, 1);

	for (i = 0; i < VCU_MAX_MVA_BUFS; i++) {
		if (vcu->mva_bufs[i].used)
			dma_free_coherent(vcu->dev, vcu->mva_bufs[i].size,
					  vcu->mva_bufs[i].vaddr,
					  vcu->mva_bufs[i].iova);
	}
	if (vcu->shmem_va)
		vfree(vcu->shmem_va);
	g_vcu = NULL;
}

static const struct of_device_id mtk_vcu_match[] = {
	{ .compatible = "mediatek,mt6768-vcu" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_vcu_match);

static const struct dev_pm_ops mtk_vcu_pm_ops = {
	.suspend = mtk_vcu_suspend,
	.resume = mtk_vcu_resume,
};

static struct platform_driver mtk_vcu_driver = {
	.probe = mtk_vcu_probe,
	.remove = mtk_vcu_remove,
	.driver = {
		.name = "mtk-vcu-mt6768",
		.pm = &mtk_vcu_pm_ops,
		.of_match_table = mtk_vcu_match,
	},
};
module_platform_driver(mtk_vcu_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek MT6768 VCU bridge and /dev/ion compat shim for vpud");
