// SPDX-License-Identifier: GPL-2.0-only
/*
 * Opt-in CCCI audio transport (/dev/rmx3171_ccci_aud) over CCIF0 Q0
 * (TX ch 5 / RX ch 4) with bounded SMEM_USER_RAW_AUDIO mmap for
 * Realme Narzo 30A (RMX3171 / MT6769Z).
 */

#define pr_fmt(fmt) "rmx3171_md1_aud: " fmt

#include <linux/atomic.h>
#include <linux/bitops.h>
#include <linux/build_bug.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/overflow.h>
#include <linux/pgtable.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#include "rmx3171_md1_aud.h"

#define RMX3171_AUD_LOG_LIMIT	8U

struct ccci_aud_hdr {
	__le32 data[2];
	__le32 channel;
	__le32 reserved;
} __packed;

static_assert(sizeof(struct ccci_aud_hdr) == 16);

struct rmx3171_aud {
	struct kref refcount;
	struct device *dev;
	const char *tag;
	struct miscdevice miscdev;
	bool registered;

	rmx3171_aud_q0_tx_fn q0_tx;
	void *tx_priv;

	phys_addr_t smem_win_base;
	size_t smem_win_size;
	phys_addr_t audio_phys;
	size_t audio_size;
	bool smem_mmap_valid;

	struct mutex tx_lock;	/* Serializes write(), mmap(), and detach */
	struct mutex read_lock;	/* Serializes rx_copy_buf in read() */
	spinlock_t rx_lock;	/* Protects RX FIFO and state flags */
	wait_queue_head_t rx_wq;

	u8 *rx_ring;
	u8 *rx_copy_buf;
	u16 rx_lens[RMX3171_AUD_RX_RING_SLOTS];
	u32 rx_head;
	u32 rx_tail;
	u32 rx_count;

	u16 tx_seq;
	atomic_t tx_cnt;
	u32 rx_cnt;
	u32 rx_drop_cnt;
	bool closing;
	bool faulted;
};

static bool rmx3171_aud_smem_bounds_ok(phys_addr_t win_base, size_t win_size)
{
	u64 win_end, audio_end;

	if (!win_size)
		return false;
	if (!PAGE_ALIGNED(RMX3171_AUD_SMEM_AP_PHYS) ||
	    !PAGE_ALIGNED(RMX3171_AUD_SMEM_SIZE))
		return false;
	if (check_add_overflow((u64)win_base, (u64)win_size, &win_end))
		return false;
	if (check_add_overflow((u64)RMX3171_AUD_SMEM_AP_PHYS,
			       (u64)RMX3171_AUD_SMEM_SIZE, &audio_end))
		return false;

	return (u64)win_base <= RMX3171_AUD_SMEM_AP_PHYS &&
	       audio_end <= win_end;
}

static void rmx3171_aud_kref_release(struct kref *kref)
{
	struct rmx3171_aud *aud = container_of(kref, struct rmx3171_aud,
					       refcount);

	kfree(aud->rx_copy_buf);
	kvfree(aud->rx_ring);
	kfree(aud);
}

static bool rmx3171_aud_rx_wakeup(struct rmx3171_aud *aud)
{
	bool ready;

	spin_lock(&aud->rx_lock);
	ready = aud->rx_count > 0 || aud->closing || aud->faulted;
	spin_unlock(&aud->rx_lock);

	return ready;
}

static int rmx3171_aud_open(struct inode *inode, struct file *file)
{
	struct rmx3171_aud *aud = container_of(file->private_data,
					       struct rmx3171_aud, miscdev);

	spin_lock(&aud->rx_lock);
	if (aud->closing) {
		spin_unlock(&aud->rx_lock);
		return -ENODEV;
	}
	kref_get(&aud->refcount);
	spin_unlock(&aud->rx_lock);

	file->private_data = aud;
	return nonseekable_open(inode, file);
}

static int rmx3171_aud_release(struct inode *inode, struct file *file)
{
	struct rmx3171_aud *aud = file->private_data;

	if (aud)
		kref_put(&aud->refcount, rmx3171_aud_kref_release);
	return 0;
}

static ssize_t rmx3171_aud_read(struct file *file, char __user *ubuf,
				size_t count, loff_t *ppos)
{
	struct rmx3171_aud *aud = file->private_data;
	u32 pkt_len;
	int ret;

	if (!count)
		return 0;

	for (;;) {
		bool closing, faulted, empty;

		spin_lock(&aud->rx_lock);
		closing = aud->closing;
		faulted = aud->faulted;
		empty = (aud->rx_count == 0);
		spin_unlock(&aud->rx_lock);

		if (closing)
			return -ENODEV;

		if (!empty) {
			u8 *slot;

			ret = mutex_lock_interruptible(&aud->read_lock);
			if (ret)
				return ret;

			spin_lock(&aud->rx_lock);
			if (aud->closing) {
				spin_unlock(&aud->rx_lock);
				mutex_unlock(&aud->read_lock);
				return -ENODEV;
			}
			if (aud->rx_count == 0) {
				spin_unlock(&aud->rx_lock);
				mutex_unlock(&aud->read_lock);
				continue;
			}

			pkt_len = aud->rx_lens[aud->rx_tail];
			if (count < pkt_len) {
				spin_unlock(&aud->rx_lock);
				mutex_unlock(&aud->read_lock);
				return -EMSGSIZE;
			}

			slot = aud->rx_ring +
			       (size_t)aud->rx_tail * RMX3171_AUD_MAX_RX_PKT;
			memcpy(aud->rx_copy_buf, slot, pkt_len);
			aud->rx_tail = (aud->rx_tail + 1U) %
				       RMX3171_AUD_RX_RING_SLOTS;
			aud->rx_count--;
			spin_unlock(&aud->rx_lock);

			if (copy_to_user(ubuf, aud->rx_copy_buf, pkt_len)) {
				mutex_unlock(&aud->read_lock);
				return -EFAULT;
			}
			mutex_unlock(&aud->read_lock);
			return (ssize_t)pkt_len;
		}

		if (faulted)
			return -EIO;
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;

		ret = wait_event_interruptible(aud->rx_wq,
					       rmx3171_aud_rx_wakeup(aud));
		if (ret)
			return ret;
	}
}

static __poll_t rmx3171_aud_poll(struct file *file,
				 struct poll_table_struct *wait)
{
	struct rmx3171_aud *aud = file->private_data;
	__poll_t mask = 0;

	poll_wait(file, &aud->rx_wq, wait);

	spin_lock(&aud->rx_lock);
	if (aud->closing) {
		mask = EPOLLHUP | EPOLLERR;
	} else if (aud->faulted) {
		mask = EPOLLERR | EPOLLHUP;
		if (aud->rx_count > 0)
			mask |= EPOLLIN | EPOLLRDNORM;
	} else {
		mask = EPOLLOUT | EPOLLWRNORM;
		if (aud->rx_count > 0)
			mask |= EPOLLIN | EPOLLRDNORM;
	}
	spin_unlock(&aud->rx_lock);

	return mask;
}

static ssize_t rmx3171_aud_write(struct file *file, const char __user *ubuf,
				 size_t count, loff_t *ppos)
{
	struct rmx3171_aud *aud = file->private_data;
	struct ccci_aud_hdr hdr;
	unsigned int wait_ms;
	u32 d0, d1, seq, tx_n;
	u8 *kbuf;
	int ret;

	if (count < sizeof(hdr))
		return -EINVAL;
	if (count > RMX3171_AUD_MAX_TX_PKT)
		return -EMSGSIZE;

	kbuf = memdup_user(ubuf, count);
	if (IS_ERR(kbuf))
		return PTR_ERR(kbuf);

	memcpy(&hdr, kbuf, sizeof(hdr));
	d0 = le32_to_cpu(hdr.data[0]);
	d1 = le32_to_cpu(hdr.data[1]);

	if (count == sizeof(hdr)) {
		/* Mailbox packet (16 B): d0 must be 0xffffffff */
		if (d0 != RMX3171_AUD_CCCI_MAGIC) {
			kfree(kbuf);
			return -EINVAL;
		}
	} else {
		/* Stream packet (>16 B): d0 == 0, d1 == 0 or total len */
		if (d0 != 0 || (d1 != 0 && d1 != (u32)count)) {
			kfree(kbuf);
			return -EINVAL;
		}
		hdr.data[1] = cpu_to_le32((u32)count);
	}

	wait_ms = (file->f_flags & O_NONBLOCK) ? 0U : RMX3171_AUD_TX_WAIT_MS;

	ret = mutex_lock_interruptible(&aud->tx_lock);
	if (ret) {
		kfree(kbuf);
		return ret;
	}

	if (READ_ONCE(aud->closing) || READ_ONCE(aud->faulted) || !aud->q0_tx) {
		mutex_unlock(&aud->tx_lock);
		kfree(kbuf);
		return -ENODEV;
	}

	/* Kernel-enforce TX channel 5 with monotonic sequence + assert bit */
	seq = aud->tx_seq & 0x7fffU;
	hdr.channel = cpu_to_le32(RMX3171_AUD_CH_TX | (seq << 16) | BIT(31));
	memcpy(kbuf, &hdr, sizeof(hdr));

	ret = aud->q0_tx(aud->tx_priv, kbuf, (u32)count, wait_ms);
	if (!ret) {
		aud->tx_seq = (seq + 1U) & 0x7fffU;
		tx_n = (u32)atomic_inc_return(&aud->tx_cnt);
		if (tx_n <= RMX3171_AUD_LOG_LIMIT)
			dev_info(aud->dev,
				 "%s: aud TX[%u] ch=%u seq=%u len=%zu d0=0x%08x d1=0x%08x rsv=0x%08x\n",
				 aud->tag, tx_n, RMX3171_AUD_CH_TX, seq, count,
				 le32_to_cpu(hdr.data[0]),
				 le32_to_cpu(hdr.data[1]),
				 le32_to_cpu(hdr.reserved));
		else
			dev_dbg(aud->dev,
				"%s: aud TX[%u] ch=%u seq=%u len=%zu\n",
				aud->tag, tx_n, RMX3171_AUD_CH_TX, seq, count);
	}
	mutex_unlock(&aud->tx_lock);
	kfree(kbuf);

	return ret ? ret : (ssize_t)count;
}

static int rmx3171_aud_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct rmx3171_aud *aud = file->private_data;
	size_t size = vma->vm_end - vma->vm_start;
	int ret;

	if (vma->vm_pgoff != 0)
		return -EINVAL;
	if (!size || size > RMX3171_AUD_SMEM_SIZE)
		return -EINVAL;

	ret = mutex_lock_interruptible(&aud->tx_lock);
	if (ret)
		return ret;

	if (READ_ONCE(aud->closing) || READ_ONCE(aud->faulted) ||
	    !aud->smem_mmap_valid ||
	    !rmx3171_aud_smem_bounds_ok(aud->smem_win_base,
					aud->smem_win_size)) {
		mutex_unlock(&aud->tx_lock);
		return -ENODEV;
	}

	vm_flags_set(vma, VM_IO | VM_DONTCOPY | VM_DONTEXPAND | VM_DONTDUMP);
	vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);

	ret = remap_pfn_range(vma, vma->vm_start,
			      aud->audio_phys >> PAGE_SHIFT, size,
			      vma->vm_page_prot);
	mutex_unlock(&aud->tx_lock);

	return ret;
}

static const struct file_operations rmx3171_aud_fops = {
	.owner = THIS_MODULE,
	.open = rmx3171_aud_open,
	.release = rmx3171_aud_release,
	.read = rmx3171_aud_read,
	.write = rmx3171_aud_write,
	.poll = rmx3171_aud_poll,
	.mmap = rmx3171_aud_mmap,
};

struct rmx3171_aud *rmx3171_aud_alloc(const struct rmx3171_aud_config *cfg)
{
	struct rmx3171_aud *aud;

	if (!cfg || !cfg->dev || !cfg->q0_tx)
		return ERR_PTR(-EINVAL);

	aud = kzalloc_obj(*aud);
	if (!aud)
		return ERR_PTR(-ENOMEM);

	aud->rx_ring = kvzalloc((size_t)RMX3171_AUD_RX_RING_SLOTS *
				RMX3171_AUD_MAX_RX_PKT, GFP_KERNEL);
	aud->rx_copy_buf = kmalloc(RMX3171_AUD_MAX_RX_PKT, GFP_KERNEL);
	if (!aud->rx_ring || !aud->rx_copy_buf) {
		kfree(aud->rx_copy_buf);
		kvfree(aud->rx_ring);
		kfree(aud);
		return ERR_PTR(-ENOMEM);
	}

	kref_init(&aud->refcount);
	mutex_init(&aud->tx_lock);
	mutex_init(&aud->read_lock);
	spin_lock_init(&aud->rx_lock);
	init_waitqueue_head(&aud->rx_wq);
	atomic_set(&aud->tx_cnt, 0);

	aud->dev = cfg->dev;
	aud->tag = cfg->tag ? cfg->tag : "ccci_aud";
	aud->q0_tx = cfg->q0_tx;
	aud->tx_priv = cfg->tx_priv;
	aud->smem_win_base = cfg->smem_base;
	aud->smem_win_size = cfg->smem_size;

	if (rmx3171_aud_smem_bounds_ok(cfg->smem_base, cfg->smem_size)) {
		aud->audio_phys = RMX3171_AUD_SMEM_AP_PHYS;
		aud->audio_size = RMX3171_AUD_SMEM_SIZE;
		aud->smem_mmap_valid = true;
	} else {
		dev_warn(aud->dev,
			 "%s: SMEM_USER_RAW_AUDIO [0x%llx..0x%llx] outside active SMEM [0x%pa+0x%zx]; mmap disabled\n",
			 aud->tag,
			 (unsigned long long)RMX3171_AUD_SMEM_AP_PHYS,
			 (unsigned long long)(RMX3171_AUD_SMEM_AP_PHYS +
					      RMX3171_AUD_SMEM_SIZE),
			 &cfg->smem_base, cfg->smem_size);
		aud->smem_mmap_valid = false;
	}

	aud->miscdev.minor = MISC_DYNAMIC_MINOR;
	aud->miscdev.name = "rmx3171_ccci_aud";
	aud->miscdev.mode = 0600;
	aud->miscdev.fops = &rmx3171_aud_fops;
	aud->miscdev.parent = cfg->dev;

	return aud;
}

int rmx3171_aud_register(struct rmx3171_aud *aud)
{
	struct rmx3171_aud_stats stats;
	int ret;

	if (!aud)
		return -EINVAL;

	ret = misc_register(&aud->miscdev);
	if (ret) {
		dev_err(aud->dev,
			"%s: misc_register(rmx3171_ccci_aud) failed: %d\n",
			aud->tag, ret);
		return ret;
	}

	aud->registered = true;
	rmx3171_aud_get_stats(aud, &stats);
	dev_info(aud->dev,
		 "%s: /dev/%s ready (Q0 TX=%u RX=%u smem_mmap=%u[0x%llx+0x%lx] aud_tx=%u aud_rx=%u aud_drop=%u)\n",
		 aud->tag, aud->miscdev.name, RMX3171_AUD_CH_TX,
		 RMX3171_AUD_CH_RX, aud->smem_mmap_valid,
		 (unsigned long long)RMX3171_AUD_SMEM_AP_PHYS,
		 RMX3171_AUD_SMEM_SIZE, stats.tx, stats.rx, stats.drop);
	return 0;
}

void rmx3171_aud_rx(struct rmx3171_aud *aud, const void *pkt, u32 len)
{
	struct ccci_aud_hdr hdr;
	u32 rx_n;
	u8 *slot;

	if (!aud || !pkt || len < sizeof(hdr))
		return;

	memcpy(&hdr, pkt, sizeof(hdr));

	spin_lock(&aud->rx_lock);
	if (aud->closing) {
		spin_unlock(&aud->rx_lock);
		return;
	}

	if (len > RMX3171_AUD_MAX_RX_PKT ||
	    aud->rx_count >= RMX3171_AUD_RX_RING_SLOTS) {
		aud->rx_drop_cnt++;
		spin_unlock(&aud->rx_lock);
		dev_warn_ratelimited(aud->dev,
				     "%s: ccci_aud RX drop (len=%u q_full=%u)\n",
				     aud->tag, len,
				     len <= RMX3171_AUD_MAX_RX_PKT);
		return;
	}

	slot = aud->rx_ring + (size_t)aud->rx_head * RMX3171_AUD_MAX_RX_PKT;
	memcpy(slot, pkt, len);
	aud->rx_lens[aud->rx_head] = (u16)len;
	aud->rx_head = (aud->rx_head + 1U) % RMX3171_AUD_RX_RING_SLOTS;
	aud->rx_count++;
	aud->rx_cnt++;
	rx_n = aud->rx_cnt;
	spin_unlock(&aud->rx_lock);

	if (rx_n <= RMX3171_AUD_LOG_LIMIT)
		dev_info(aud->dev,
			 "%s: aud RX[%u] ch=%u seq=%u len=%u d0=0x%08x d1=0x%08x rsv=0x%08x\n",
			 aud->tag, rx_n,
			 le32_to_cpu(hdr.channel) & 0xffffU,
			 (le32_to_cpu(hdr.channel) >> 16) & 0x7fffU,
			 len, le32_to_cpu(hdr.data[0]),
			 le32_to_cpu(hdr.data[1]),
			 le32_to_cpu(hdr.reserved));
	else
		dev_dbg(aud->dev, "%s: aud RX[%u] len=%u\n",
			aud->tag, rx_n, len);

	wake_up_interruptible(&aud->rx_wq);
}

void rmx3171_aud_md_fault(struct rmx3171_aud *aud)
{
	if (!aud)
		return;

	spin_lock(&aud->rx_lock);
	WRITE_ONCE(aud->faulted, true);
	spin_unlock(&aud->rx_lock);

	wake_up_interruptible_all(&aud->rx_wq);
}

void rmx3171_aud_get_stats(struct rmx3171_aud *aud,
			   struct rmx3171_aud_stats *stats)
{
	if (!aud || !stats)
		return;

	stats->tx = (u32)atomic_read(&aud->tx_cnt);
	spin_lock(&aud->rx_lock);
	stats->rx = aud->rx_cnt;
	stats->drop = aud->rx_drop_cnt;
	spin_unlock(&aud->rx_lock);
}

void rmx3171_aud_prepare_teardown(struct rmx3171_aud *aud)
{
	if (!aud)
		return;

	spin_lock(&aud->rx_lock);
	WRITE_ONCE(aud->closing, true);
	spin_unlock(&aud->rx_lock);

	wake_up_interruptible_all(&aud->rx_wq);

	if (aud->registered) {
		misc_deregister(&aud->miscdev);
		aud->registered = false;
	}

	mutex_lock(&aud->tx_lock);
	aud->q0_tx = NULL;
	aud->tx_priv = NULL;
	aud->smem_mmap_valid = false;
	mutex_unlock(&aud->tx_lock);
}

void rmx3171_aud_teardown(struct rmx3171_aud *aud)
{
	struct rmx3171_aud_stats stats;

	if (!aud)
		return;

	rmx3171_aud_prepare_teardown(aud);
	rmx3171_aud_get_stats(aud, &stats);
	dev_info(aud->dev,
		 "%s: ccci_aud teardown aud_tx=%u aud_rx=%u aud_drop=%u\n",
		 aud->tag, stats.tx, stats.rx, stats.drop);

	kref_put(&aud->refcount, rmx3171_aud_kref_release);
}
