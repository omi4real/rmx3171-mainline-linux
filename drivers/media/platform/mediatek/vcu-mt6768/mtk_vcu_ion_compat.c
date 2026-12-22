// SPDX-License-Identifier: GPL-2.0
/*
 * Minimal /dev/ion and /dev/MTK_SMI compatibility shim for MT6768 vpud 0.2.14.
 * Backed entirely by mainline dma_alloc_coherent + dma-buf + mtk-iommu.
 */

#include <linux/atomic.h>
#include <linux/build_bug.h>
#include <linux/compat.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/idr.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/stddef.h>
#include <linux/uaccess.h>

#include "mtk_vcu.h"

MODULE_IMPORT_NS("DMA_BUF");

/* Legacy Android ION UAPI definitions matching stock MT6768 libion_mtk.so */
#define ION_IOC_MAGIC			'I'
#define ION_MM_DBG_NAME_LEN		48
#define ION_MM_SF_BUF_INFO_LEN		16

enum ion_cmds {
	ION_CMD_SYSTEM = 0,
	ION_CMD_MULTIMEDIA = 1,
	ION_CMD_MULTIMEDIA_SEC = 2,
};

enum ion_sys_cmds {
	ION_SYS_CACHE_SYNC = 0,
	ION_SYS_GET_PHYS = 1,
	ION_SYS_GET_CLIENT = 2,
	ION_SYS_SET_HANDLE_BACKTRACE = 3,
	ION_SYS_SET_CLIENT_NAME = 4,
	ION_SYS_DMA_OP = 5,
};

enum ion_mm_cmds {
	ION_MM_CONFIG_BUFFER = 0,
	ION_MM_SET_DEBUG_INFO = 1,
	ION_MM_GET_DEBUG_INFO = 2,
	ION_MM_SET_SF_BUF_INFO = 3,
	ION_MM_GET_SF_BUF_INFO = 4,
	ION_MM_CONFIG_BUFFER_EXT = 5,
	ION_MM_ACQ_CACHE_POOL = 6,
	ION_MM_QRY_CACHE_POOL = 7,
	ION_MM_GET_IOVA = 8,
	ION_MM_GET_IOVA_EXT = 9,
};

struct ion_allocation_data {
	size_t len;
	size_t align;
	unsigned int heap_id_mask;
	unsigned int flags;
	int handle;
};

struct ion_fd_data {
	int handle;
	int fd;
};

struct ion_handle_data {
	int handle;
};

struct ion_custom_data {
	unsigned int cmd;
	unsigned long arg;
};

struct ion_sys_cache_sync_param {
	union {
		int handle;
		void *kernel_handle;
	};
	void *va;
	unsigned int size;
	unsigned int sync_type;
	unsigned long long iova;
};

struct ion_sys_get_phys_param {
	union {
		int handle;
		void *kernel_handle;
	};
	unsigned long phy_addr;
	unsigned long len;
};

struct ion_sys_client_name {
	char name[ION_MM_DBG_NAME_LEN];
};

struct ion_sys_get_client_param {
	unsigned int client;
};

struct ion_dma_param {
	union {
		int handle;
		void *kernel_handle;
	};
	void *va;
	unsigned int size;
	unsigned int dma_type;
	unsigned int dma_dir;
};

struct ion_sys_data {
	unsigned int sys_cmd;
	union {
		struct ion_sys_cache_sync_param cache_sync_param;
		struct ion_sys_get_phys_param get_phys_param;
		struct ion_sys_get_client_param get_client_param;
		struct ion_sys_client_name client_name_param;
		struct ion_dma_param dma_param;
	};
};

struct ion_mm_config_buffer_param {
	union {
		int handle;
		void *kernel_handle;
	};
	int module_id;
	unsigned int security;
	unsigned int coherent;
	unsigned int reserve_iova_start;
	unsigned int reserve_iova_end;
};

struct ion_mm_buf_debug_info {
	union {
		int handle;
		void *kernel_handle;
	};
	char dbg_name[ION_MM_DBG_NAME_LEN];
	unsigned int value1;
	unsigned int value2;
	unsigned int value3;
	unsigned int value4;
};

struct ion_mm_pool_info {
	size_t len;
	size_t align;
	unsigned int heap_id_mask;
	unsigned int flags;
	unsigned int ret;
};

struct ion_mm_get_iova_param {
	union {
		int handle;
		void *kernel_handle;
	};
	int module_id;
	unsigned int security;
	unsigned int coherent;
	unsigned int reserve_iova_start;
	unsigned int reserve_iova_end;
	unsigned long long phy_addr;
	unsigned long len;
};

struct ion_mm_data {
	unsigned int mm_cmd;
	union {
		struct ion_mm_config_buffer_param config_buffer_param;
		struct ion_mm_buf_debug_info buf_debug_info_param;
		struct ion_mm_pool_info pool_info_param;
		struct ion_mm_get_iova_param get_phys_param;
	};
};

#define ION_IOC_ALLOC		_IOWR(ION_IOC_MAGIC, 0, struct ion_allocation_data)
#define ION_IOC_FREE		_IOWR(ION_IOC_MAGIC, 1, struct ion_handle_data)
#define ION_IOC_MAP		_IOWR(ION_IOC_MAGIC, 2, struct ion_fd_data)
#define ION_IOC_SHARE		_IOWR(ION_IOC_MAGIC, 4, struct ion_fd_data)
#define ION_IOC_IMPORT		_IOWR(ION_IOC_MAGIC, 5, struct ion_fd_data)
#define ION_IOC_CUSTOM		_IOWR(ION_IOC_MAGIC, 6, struct ion_custom_data)
#define ION_IOC_SYNC		_IOWR(ION_IOC_MAGIC, 7, struct ion_fd_data)

#if IS_ENABLED(CONFIG_COMPAT)
struct compat_ion_allocation_data {
	compat_size_t len;
	compat_size_t align;
	compat_uint_t heap_id_mask;
	compat_uint_t flags;
	compat_int_t handle;
};

struct compat_ion_custom_data {
	compat_uint_t cmd;
	compat_ulong_t arg;
};

struct compat_ion_sys_cache_sync_param {
	union {
		compat_int_t handle;
		compat_uptr_t kernel_handle;
	};
	compat_uptr_t va;
	compat_size_t size;
	compat_uint_t sync_type;
	compat_uint_t iova_lo;
	compat_uint_t iova_hi;
};

struct compat_ion_sys_get_phys_param {
	union {
		compat_int_t handle;
		compat_uptr_t kernel_handle;
	};
	compat_uint_t phy_addr;
	compat_size_t len;
};

struct compat_ion_dma_param {
	union {
		compat_int_t handle;
		compat_uptr_t kernel_handle;
	};
	compat_uptr_t va;
	compat_size_t size;
	compat_uint_t dma_type;
	compat_uint_t dma_dir;
};

struct compat_ion_sys_data {
	compat_uint_t sys_cmd;
	union {
		struct compat_ion_sys_cache_sync_param cache_sync_param;
		struct compat_ion_sys_get_phys_param get_phys_param;
		struct ion_sys_get_client_param get_client_param;
		struct ion_sys_client_name client_name_param;
		struct compat_ion_dma_param dma_param;
	};
};

struct compat_ion_mm_config_buf_param {
	union {
		compat_int_t handle;
		compat_uptr_t kernel_handle;
	};
	compat_uint_t module_id;
	compat_uint_t security;
	compat_uint_t coherent;
	compat_uint_t reserve_iova_start;
	compat_uint_t reserve_iova_end;
};

struct compat_ion_mm_buf_debug_info {
	union {
		compat_int_t handle;
		compat_uptr_t kernel_handle;
	};
	char dbg_name[ION_MM_DBG_NAME_LEN];
	compat_uint_t value1;
	compat_uint_t value2;
	compat_uint_t value3;
	compat_uint_t value4;
};

struct compat_ion_mm_pool_info {
	compat_size_t len;
	compat_size_t align;
	compat_uint_t heap_id_mask;
	compat_uint_t flags;
	compat_int_t ret;
};

struct compat_ion_mm_get_iova_param {
	union {
		compat_int_t handle;
		compat_uptr_t kernel_handle;
	};
	compat_uint_t module_id;
	compat_uint_t security;
	compat_uint_t coherent;
	compat_uint_t reserve_iova_start;
	compat_uint_t reserve_iova_end;
	compat_u64 phy_addr;
	compat_size_t len;
};

struct compat_ion_mm_data {
	compat_uint_t mm_cmd;
	union {
		struct compat_ion_mm_config_buf_param config_buffer_param;
		struct compat_ion_mm_buf_debug_info buf_debug_info_param;
		struct compat_ion_mm_pool_info pool_info_param;
		struct compat_ion_mm_get_iova_param get_phys_param;
	};
};

#define COMPAT_ION_IOC_ALLOC	_IOWR(ION_IOC_MAGIC, 0, struct compat_ion_allocation_data)
#define COMPAT_ION_IOC_FREE	_IOWR(ION_IOC_MAGIC, 1, struct ion_handle_data)
#define COMPAT_ION_IOC_CUSTOM	_IOWR(ION_IOC_MAGIC, 6, struct compat_ion_custom_data)

static_assert(offsetof(struct compat_ion_sys_data, get_phys_param) == 4);
static_assert(offsetof(struct compat_ion_sys_data, get_phys_param.handle) == 4);
static_assert(offsetof(struct compat_ion_sys_data, get_phys_param.phy_addr) == 8);
static_assert(offsetof(struct compat_ion_sys_data, get_phys_param.len) == 12);
static_assert(offsetof(struct compat_ion_mm_data, config_buffer_param) == 8);
static_assert(offsetof(struct compat_ion_mm_data, get_phys_param.handle) == 8);
#endif

struct vcu_ion_reg_entry {
	struct list_head list;
	struct dma_buf *dmabuf;
	dma_addr_t iova;
	size_t size;
};

struct vcu_ion_buf {
	struct device *dev;
	void *vaddr;
	dma_addr_t iova;
	size_t size;
};

struct vcu_ion_handle {
	struct dma_buf *dmabuf;
	dma_addr_t iova;
	size_t size;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	bool attached_by_us;
	int refcnt;
};

struct vcu_ion_client {
	struct mutex lock;
	struct idr handles;
};

static struct device *g_ion_vcu_dev;
static DEFINE_MUTEX(g_ion_reg_lock);
static LIST_HEAD(g_ion_reg_list);
static atomic_t ion_dbg_cnt;

static int vcu_ion_dmabuf_attach(struct dma_buf *dbuf,
				 struct dma_buf_attachment *attach)
{
	return 0;
}

static struct sg_table *vcu_ion_dmabuf_map(struct dma_buf_attachment *attach,
					   enum dma_data_direction dir)
{
	struct vcu_ion_buf *buf = attach->dmabuf->priv;
	struct sg_table *sgt;
	int ret;

	sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);
	if (!sgt)
		return ERR_PTR(-ENOMEM);

	ret = dma_get_sgtable(buf->dev, sgt, buf->vaddr, buf->iova, buf->size);
	if (ret) {
		kfree(sgt);
		return ERR_PTR(ret);
	}
	sg_dma_address(sgt->sgl) = buf->iova;
	sg_dma_len(sgt->sgl) = buf->size;
	sgt->nents = 1;
	return sgt;
}

static void vcu_ion_dmabuf_unmap(struct dma_buf_attachment *attach,
				 struct sg_table *sgt,
				 enum dma_data_direction dir)
{
	sg_free_table(sgt);
	kfree(sgt);
}

static int vcu_ion_dmabuf_mmap(struct dma_buf *dbuf, struct vm_area_struct *vma)
{
	struct vcu_ion_buf *buf = dbuf->priv;

	return dma_mmap_coherent(buf->dev, vma, buf->vaddr, buf->iova, buf->size);
}

static int vcu_ion_dmabuf_vmap(struct dma_buf *dbuf, struct iosys_map *map)
{
	struct vcu_ion_buf *buf = dbuf->priv;

	iosys_map_set_vaddr(map, buf->vaddr);
	return 0;
}

static void vcu_ion_dmabuf_release(struct dma_buf *dbuf)
{
	struct vcu_ion_buf *buf = dbuf->priv;

	mtk_vcu_ion_unregister_dmabuf(dbuf);
	dma_free_coherent(buf->dev, buf->size, buf->vaddr, buf->iova);
	put_device(buf->dev);
	kfree(buf);
}

static const struct dma_buf_ops vcu_ion_dmabuf_ops = {
	.attach = vcu_ion_dmabuf_attach,
	.map_dma_buf = vcu_ion_dmabuf_map,
	.unmap_dma_buf = vcu_ion_dmabuf_unmap,
	.mmap = vcu_ion_dmabuf_mmap,
	.vmap = vcu_ion_dmabuf_vmap,
	.release = vcu_ion_dmabuf_release,
};

int mtk_vcu_ion_register_dmabuf(struct dma_buf *dmabuf, dma_addr_t iova,
				size_t size)
{
	struct vcu_ion_reg_entry *e;

	if (!dmabuf)
		return -EINVAL;

	mutex_lock(&g_ion_reg_lock);
	list_for_each_entry(e, &g_ion_reg_list, list) {
		if (e->dmabuf == dmabuf) {
			e->iova = iova;
			e->size = size;
			mutex_unlock(&g_ion_reg_lock);
			return 0;
		}
	}
	e = kzalloc(sizeof(*e), GFP_KERNEL);
	if (!e) {
		mutex_unlock(&g_ion_reg_lock);
		return -ENOMEM;
	}
	e->dmabuf = dmabuf;
	e->iova = iova;
	e->size = size;
	list_add_tail(&e->list, &g_ion_reg_list);
	mutex_unlock(&g_ion_reg_lock);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_vcu_ion_register_dmabuf);

void mtk_vcu_ion_unregister_dmabuf(struct dma_buf *dmabuf)
{
	struct vcu_ion_reg_entry *e, *tmp;

	if (!dmabuf)
		return;

	mutex_lock(&g_ion_reg_lock);
	list_for_each_entry_safe(e, tmp, &g_ion_reg_list, list) {
		if (e->dmabuf == dmabuf) {
			list_del(&e->list);
			kfree(e);
			break;
		}
	}
	mutex_unlock(&g_ion_reg_lock);
}
EXPORT_SYMBOL_GPL(mtk_vcu_ion_unregister_dmabuf);

static bool vcu_ion_lookup_registered(struct dma_buf *dmabuf, dma_addr_t *iova,
				      size_t *size)
{
	struct vcu_ion_reg_entry *e;
	bool found = false;

	mutex_lock(&g_ion_reg_lock);
	list_for_each_entry(e, &g_ion_reg_list, list) {
		if (e->dmabuf == dmabuf) {
			*iova = e->iova;
			*size = e->size;
			found = true;
			break;
		}
	}
	mutex_unlock(&g_ion_reg_lock);
	return found;
}

static void vcu_ion_handle_free(struct vcu_ion_handle *h)
{
	if (!h)
		return;
	if (h->attached_by_us && h->attach) {
		if (h->sgt)
			dma_buf_unmap_sgt_unlocked(h->attach, h->sgt,
						   DMA_BIDIRECTIONAL);
		dma_buf_detach(h->dmabuf, h->attach);
	}
	if (h->dmabuf)
		dma_buf_put(h->dmabuf);
	kfree(h);
}

static int vcu_ion_open(struct inode *inode, struct file *file)
{
	struct vcu_ion_client *client;

	client = kzalloc(sizeof(*client), GFP_KERNEL);
	if (!client)
		return -ENOMEM;

	mutex_init(&client->lock);
	idr_init(&client->handles);
	file->private_data = client;
	return 0;
}

static int vcu_ion_release(struct inode *inode, struct file *file)
{
	struct vcu_ion_client *client = file->private_data;
	struct vcu_ion_handle *h;
	int id;

	mutex_lock(&client->lock);
	idr_for_each_entry(&client->handles, h, id)
		vcu_ion_handle_free(h);
	idr_destroy(&client->handles);
	mutex_unlock(&client->lock);
	kfree(client);
	return 0;
}

static int vcu_ion_do_alloc(struct vcu_ion_client *client, size_t len,
			    int *out_handle)
{
	DEFINE_DMA_BUF_EXPORT_INFO(exp_info);
	struct vcu_ion_buf *buf;
	struct vcu_ion_handle *h;
	struct dma_buf *dbuf;
	size_t aligned;
	int id;

	if (!g_ion_vcu_dev || !len || len > (128UL << 20))
		return -EINVAL;

	aligned = PAGE_ALIGN(len);
	buf = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	buf->dev = get_device(g_ion_vcu_dev);
	buf->size = aligned;
	buf->vaddr = dma_alloc_coherent(buf->dev, aligned, &buf->iova,
					GFP_KERNEL | __GFP_ZERO);
	if (!buf->vaddr) {
		put_device(buf->dev);
		kfree(buf);
		return -ENOMEM;
	}

	exp_info.ops = &vcu_ion_dmabuf_ops;
	exp_info.size = aligned;
	exp_info.flags = O_CLOEXEC | O_RDWR;
	exp_info.priv = buf;
	dbuf = dma_buf_export(&exp_info);
	if (IS_ERR(dbuf)) {
		dma_free_coherent(buf->dev, aligned, buf->vaddr, buf->iova);
		put_device(buf->dev);
		kfree(buf);
		return PTR_ERR(dbuf);
	}

	mtk_vcu_ion_register_dmabuf(dbuf, buf->iova, aligned);

	h = kzalloc(sizeof(*h), GFP_KERNEL);
	if (!h) {
		dma_buf_put(dbuf);
		return -ENOMEM;
	}
	h->dmabuf = dbuf;
	h->iova = buf->iova;
	h->size = aligned;
	h->refcnt = 1;

	mutex_lock(&client->lock);
	id = idr_alloc(&client->handles, h, 1, 0, GFP_KERNEL);
	mutex_unlock(&client->lock);
	if (id < 0) {
		vcu_ion_handle_free(h);
		return id;
	}

	*out_handle = id;
	if (atomic_inc_return(&ion_dbg_cnt) <= 16)
		pr_info("vcu-ion: alloc h=%d iova=0x%llx size=%zu\n",
			id, (unsigned long long)buf->iova, aligned);
	return 0;
}

static int vcu_ion_do_import(struct vcu_ion_client *client, int fd,
			     int *out_handle)
{
	struct vcu_ion_handle *h;
	struct dma_buf *dbuf;
	int id, ret;

	dbuf = dma_buf_get(fd);
	if (IS_ERR(dbuf))
		return PTR_ERR(dbuf);

	/* Reuse existing client handle if already imported */
	mutex_lock(&client->lock);
	idr_for_each_entry(&client->handles, h, id) {
		if (h->dmabuf == dbuf) {
			h->refcnt++;
			mutex_unlock(&client->lock);
			dma_buf_put(dbuf);
			*out_handle = id;
			return 0;
		}
	}
	mutex_unlock(&client->lock);

	h = kzalloc(sizeof(*h), GFP_KERNEL);
	if (!h) {
		dma_buf_put(dbuf);
		return -ENOMEM;
	}
	h->dmabuf = dbuf;
	h->refcnt = 1;

	if (!vcu_ion_lookup_registered(dbuf, &h->iova, &h->size)) {
		h->attach = dma_buf_attach(dbuf, g_ion_vcu_dev);
		if (IS_ERR(h->attach)) {
			ret = PTR_ERR(h->attach);
			h->attach = NULL;
			vcu_ion_handle_free(h);
			return ret;
		}
		h->attached_by_us = true;
		h->sgt = dma_buf_map_sgt_unlocked(h->attach,
						  DMA_BIDIRECTIONAL);
		if (IS_ERR(h->sgt)) {
			ret = PTR_ERR(h->sgt);
			h->sgt = NULL;
			vcu_ion_handle_free(h);
			return ret;
		}
		h->iova = sg_dma_address(h->sgt->sgl);
		h->size = dbuf->size;
	}

	mutex_lock(&client->lock);
	id = idr_alloc(&client->handles, h, 1, 0, GFP_KERNEL);
	mutex_unlock(&client->lock);
	if (id < 0) {
		vcu_ion_handle_free(h);
		return id;
	}

	*out_handle = id;
	if (atomic_inc_return(&ion_dbg_cnt) <= 16)
		pr_info("vcu-ion: import fd=%d h=%d iova=0x%llx size=%zu reg=%d\n",
			fd, id, (unsigned long long)h->iova, h->size,
			!h->attached_by_us);
	return 0;
}

static int vcu_ion_do_free(struct vcu_ion_client *client, int handle)
{
	struct vcu_ion_handle *h;

	mutex_lock(&client->lock);
	h = idr_find(&client->handles, handle);
	if (!h) {
		mutex_unlock(&client->lock);
		pr_info_ratelimited("vcu-ion: free invalid handle=%d\n", handle);
		return -EINVAL;
	}
	if (--h->refcnt > 0) {
		mutex_unlock(&client->lock);
		return 0;
	}
	idr_remove(&client->handles, handle);
	mutex_unlock(&client->lock);
	vcu_ion_handle_free(h);
	return 0;
}

static int vcu_ion_do_share(struct vcu_ion_client *client, int handle, int *fd)
{
	struct vcu_ion_handle *h;
	struct dma_buf *dbuf;

	mutex_lock(&client->lock);
	h = idr_find(&client->handles, handle);
	if (!h || !h->dmabuf) {
		mutex_unlock(&client->lock);
		return -EINVAL;
	}
	dbuf = h->dmabuf;
	get_dma_buf(dbuf);
	mutex_unlock(&client->lock);

	*fd = dma_buf_fd(dbuf, O_CLOEXEC);
	if (*fd < 0) {
		dma_buf_put(dbuf);
		return *fd;
	}
	return 0;
}

static int vcu_ion_lookup_iova(struct vcu_ion_client *client, int handle,
			       dma_addr_t *iova, size_t *len)
{
	struct vcu_ion_handle *h;

	mutex_lock(&client->lock);
	h = idr_find(&client->handles, handle);
	if (!h) {
		mutex_unlock(&client->lock);
		return -EINVAL;
	}
	*iova = h->iova;
	*len = h->size;
	mutex_unlock(&client->lock);
	return 0;
}

static long vcu_ion_unlocked_ioctl(struct file *file, unsigned int cmd,
				   unsigned long arg)
{
	struct vcu_ion_client *client = file->private_data;
	void __user *uarg = (void __user *)arg;

	switch (cmd) {
	case ION_IOC_ALLOC: {
		struct ion_allocation_data d;
		int ret;

		if (copy_from_user(&d, uarg, sizeof(d)))
			return -EFAULT;
		ret = vcu_ion_do_alloc(client, d.len, &d.handle);
		if (ret)
			return ret;
		return copy_to_user(uarg, &d, sizeof(d)) ? -EFAULT : 0;
	}
	case ION_IOC_FREE: {
		struct ion_handle_data d;

		if (copy_from_user(&d, uarg, sizeof(d)))
			return -EFAULT;
		return vcu_ion_do_free(client, d.handle);
	}
	case ION_IOC_SHARE:
	case ION_IOC_MAP: {
		struct ion_fd_data d;
		int ret;

		if (copy_from_user(&d, uarg, sizeof(d)))
			return -EFAULT;
		ret = vcu_ion_do_share(client, d.handle, &d.fd);
		if (ret)
			return ret;
		return copy_to_user(uarg, &d, sizeof(d)) ? -EFAULT : 0;
	}
	case ION_IOC_IMPORT: {
		struct ion_fd_data d;
		int ret;

		if (copy_from_user(&d, uarg, sizeof(d)))
			return -EFAULT;
		ret = vcu_ion_do_import(client, d.fd, &d.handle);
		if (ret)
			return ret;
		return copy_to_user(uarg, &d, sizeof(d)) ? -EFAULT : 0;
	}
	case ION_IOC_SYNC:
		return 0;
	case ION_IOC_CUSTOM: {
		struct ion_custom_data c;

		if (copy_from_user(&c, uarg, sizeof(c)))
			return -EFAULT;
		if (c.cmd == ION_CMD_SYSTEM) {
			struct ion_sys_data s;
			dma_addr_t iova;
			size_t len;
			int ret;

			if (copy_from_user(&s, (void __user *)c.arg, sizeof(s)))
				return -EFAULT;
			if (s.sys_cmd == ION_SYS_GET_PHYS) {
				ret = vcu_ion_lookup_iova(client,
						s.get_phys_param.handle,
						&iova, &len);
				if (ret)
					return ret;
				s.get_phys_param.phy_addr = (unsigned long)iova;
				s.get_phys_param.len = (unsigned long)len;
				return copy_to_user((void __user *)c.arg, &s,
						    sizeof(s)) ? -EFAULT : 0;
			}
			return 0;
		}
		if (c.cmd == ION_CMD_MULTIMEDIA) {
			struct ion_mm_data m;
			dma_addr_t iova;
			size_t len;
			int ret;

			if (copy_from_user(&m, (void __user *)c.arg, sizeof(m)))
				return -EFAULT;
			if (m.mm_cmd == ION_MM_GET_IOVA ||
			    m.mm_cmd == ION_MM_GET_IOVA_EXT) {
				ret = vcu_ion_lookup_iova(client,
						m.get_phys_param.handle,
						&iova, &len);
				if (ret)
					return ret;
				m.get_phys_param.phy_addr = (unsigned long long)iova;
				m.get_phys_param.len = (unsigned long)len;
				return copy_to_user((void __user *)c.arg, &m,
						    sizeof(m)) ? -EFAULT : 0;
			}
			return 0;
		}
		return 0;
	}
	default:
		pr_debug("vcu-ion: unhandled ioctl 0x%x\n", cmd);
		return -ENOTTY;
	}
}

#if IS_ENABLED(CONFIG_COMPAT)
static long vcu_ion_compat_ioctl(struct file *file, unsigned int cmd,
				 unsigned long arg)
{
	struct vcu_ion_client *client = file->private_data;
	void __user *uarg = compat_ptr(arg);

	switch (cmd) {
	case COMPAT_ION_IOC_ALLOC: {
		struct compat_ion_allocation_data d32;
		int handle, ret;

		if (copy_from_user(&d32, uarg, sizeof(d32)))
			return -EFAULT;
		ret = vcu_ion_do_alloc(client, d32.len, &handle);
		if (ret)
			return ret;
		d32.handle = handle;
		return copy_to_user(uarg, &d32, sizeof(d32)) ? -EFAULT : 0;
	}
	case ION_IOC_FREE:
	case ION_IOC_SHARE:
	case ION_IOC_MAP:
	case ION_IOC_IMPORT:
	case ION_IOC_SYNC:
		return vcu_ion_unlocked_ioctl(file, cmd, (unsigned long)uarg);
	case COMPAT_ION_IOC_CUSTOM: {
		struct compat_ion_custom_data c32;
		void __user *carg;

		if (copy_from_user(&c32, uarg, sizeof(c32)))
			return -EFAULT;
		carg = compat_ptr(c32.arg);

		if (c32.cmd == ION_CMD_SYSTEM) {
			struct compat_ion_sys_data s32;
			dma_addr_t iova;
			size_t len;
			int ret;

			if (copy_from_user(&s32, carg, sizeof(s32)))
				return -EFAULT;
			if (s32.sys_cmd == ION_SYS_GET_PHYS) {
				ret = vcu_ion_lookup_iova(client,
						s32.get_phys_param.handle,
						&iova, &len);
				if (ret)
					return ret;
				s32.get_phys_param.phy_addr = (compat_uint_t)iova;
				s32.get_phys_param.len = (compat_size_t)len;
				return copy_to_user(carg, &s32, sizeof(s32)) ?
					-EFAULT : 0;
			}
			return 0;
		}
		if (c32.cmd == ION_CMD_MULTIMEDIA) {
			struct compat_ion_mm_data m32;
			dma_addr_t iova;
			size_t len;
			int ret;

			if (copy_from_user(&m32, carg, sizeof(m32)))
				return -EFAULT;
			if (m32.mm_cmd == ION_MM_GET_IOVA ||
			    m32.mm_cmd == ION_MM_GET_IOVA_EXT) {
				ret = vcu_ion_lookup_iova(client,
						m32.get_phys_param.handle,
						&iova, &len);
				if (ret)
					return ret;
				m32.get_phys_param.phy_addr = (compat_u64)iova;
				m32.get_phys_param.len = (compat_size_t)len;
				return copy_to_user(carg, &m32, sizeof(m32)) ?
					-EFAULT : 0;
			}
			return 0;
		}
		return 0;
	}
	default:
		pr_info("vcu-ion: unhandled compat ioctl 0x%x\n", cmd);
		return -ENOTTY;
	}
}
#endif

static const struct file_operations vcu_ion_fops = {
	.owner = THIS_MODULE,
	.open = vcu_ion_open,
	.release = vcu_ion_release,
	.unlocked_ioctl = vcu_ion_unlocked_ioctl,
#if IS_ENABLED(CONFIG_COMPAT)
	.compat_ioctl = vcu_ion_compat_ioctl,
#endif
};

static struct miscdevice vcu_ion_miscdev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "ion",
	.fops = &vcu_ion_fops,
};

/* Minimal no-op /dev/MTK_SMI so stock libbwc.so BWC ioctls succeed harmlessly */
static long vcu_smi_noop_ioctl(struct file *file, unsigned int cmd,
			       unsigned long arg)
{
	return 0;
}

static const struct file_operations vcu_smi_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = vcu_smi_noop_ioctl,
#if IS_ENABLED(CONFIG_COMPAT)
	.compat_ioctl = vcu_smi_noop_ioctl,
#endif
};

static struct miscdevice vcu_smi_miscdev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "MTK_SMI",
	.fops = &vcu_smi_fops,
};

int mtk_vcu_ion_compat_init(struct device *vcu_dev)
{
	int ret;

	g_ion_vcu_dev = vcu_dev;
	ret = misc_register(&vcu_ion_miscdev);
	if (ret) {
		dev_err(vcu_dev, "failed to register /dev/ion compat: %d\n", ret);
		return ret;
	}
	ret = misc_register(&vcu_smi_miscdev);
	if (ret)
		dev_warn(vcu_dev, "optional /dev/MTK_SMI register failed: %d\n", ret);
	return 0;
}

void mtk_vcu_ion_compat_exit(void)
{
	misc_deregister(&vcu_smi_miscdev);
	misc_deregister(&vcu_ion_miscdev);
	g_ion_vcu_dev = NULL;
}
