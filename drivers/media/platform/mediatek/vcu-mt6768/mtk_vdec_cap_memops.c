// SPDX-License-Identifier: GPL-2.0
/*
 * Zero-copy contiguous 2-plane MM21 capture allocator for MT6768 vpud 0.2.14.
 *
 * Stock libvpud_vcodec.so only imports plane 0's dma-buf fd with size
 * (fb_sz[0] + fb_sz[1]) and addresses chroma at (Y_IOVA + fb_sz[0],
 * Y_VA + fb_sz[0]). Allocate both planes out of one refcounted coherent
 * DMA backing whenever y_sz is page-aligned, slicing plane 1 at offset y_sz.
 * Non-page-aligned y_sz and imported DMABUF queues transparently delegate to
 * vb2_dma_contig_memops (with a staging backing fallback managed by the
 * decoder driver).
 */

#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/iosys-map.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/refcount.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <media/videobuf2-core.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-memops.h>

#include "mtk_vcodec_dec.h"

MODULE_IMPORT_NS("DMA_BUF");

struct mtk_vdec_contig_backing {
	struct device *dev;
	void *vaddr;
	dma_addr_t dma_addr;
	unsigned long total_size;
	unsigned long attrs;
	struct sg_table *sgt_full;
	struct mutex sgt_lock;
	refcount_t refcount;
};

struct mtk_vdec_cap_buf {
	bool is_dc;
	void *dc_priv;
	struct mtk_vdec_contig_backing *backing;
	struct vb2_buffer *vb;
	struct device *dev;
	dma_addr_t dma_addr;
	void *vaddr;
	unsigned long offset;
	unsigned long size;
	struct vb2_vmarea_handler handler;
	refcount_t refcount;
};

struct mtk_vdec_dmabuf_attach {
	struct sg_table sgt;
	enum dma_data_direction dma_dir;
};

static void mtk_vdec_backing_put(struct mtk_vdec_contig_backing *b)
{
	if (!b || !refcount_dec_and_test(&b->refcount))
		return;

	if (b->sgt_full) {
		sg_free_table(b->sgt_full);
		kfree(b->sgt_full);
		b->sgt_full = NULL;
	}
	if (b->vaddr)
		dma_free_attrs(b->dev, b->total_size, b->vaddr, b->dma_addr,
			       b->attrs);
	put_device(b->dev);
	kfree(b);
}

static int mtk_vdec_backing_get_sgt(struct mtk_vdec_contig_backing *b)
{
	struct sg_table *sgt;
	int ret;

	mutex_lock(&b->sgt_lock);
	if (b->sgt_full) {
		mutex_unlock(&b->sgt_lock);
		return 0;
	}

	sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);
	if (!sgt) {
		mutex_unlock(&b->sgt_lock);
		return -ENOMEM;
	}

	ret = dma_get_sgtable_attrs(b->dev, sgt, b->vaddr, b->dma_addr,
				    b->total_size, b->attrs);
	if (ret < 0) {
		kfree(sgt);
		mutex_unlock(&b->sgt_lock);
		return ret;
	}

	b->sgt_full = sgt;
	mutex_unlock(&b->sgt_lock);
	return 0;
}

static void mtk_vdec_dmabuf_detach_common(struct dma_buf *dbuf,
					  struct dma_buf_attachment *db_attach)
{
	struct mtk_vdec_dmabuf_attach *attach = db_attach->priv;

	if (!attach)
		return;

	if (attach->dma_dir != DMA_NONE)
		dma_unmap_sgtable(db_attach->dev, &attach->sgt, attach->dma_dir,
				  DMA_ATTR_SKIP_CPU_SYNC);
	sg_free_table(&attach->sgt);
	kfree(attach);
	db_attach->priv = NULL;
}

static struct sg_table *
mtk_vdec_dmabuf_map_common(struct dma_buf_attachment *db_attach,
			   enum dma_data_direction dma_dir)
{
	struct mtk_vdec_dmabuf_attach *attach = db_attach->priv;
	struct sg_table *sgt = &attach->sgt;

	if (attach->dma_dir == dma_dir)
		return sgt;

	if (attach->dma_dir != DMA_NONE) {
		dma_unmap_sgtable(db_attach->dev, sgt, attach->dma_dir,
				  DMA_ATTR_SKIP_CPU_SYNC);
		attach->dma_dir = DMA_NONE;
	}

	if (dma_map_sgtable(db_attach->dev, sgt, dma_dir,
			    DMA_ATTR_SKIP_CPU_SYNC))
		return ERR_PTR(-EIO);

	attach->dma_dir = dma_dir;
	return sgt;
}

static void mtk_vdec_dmabuf_unmap_common(struct dma_buf_attachment *db_attach,
					 struct sg_table *sgt,
					 enum dma_data_direction dma_dir)
{
}

static int mtk_vdec_dmabuf_begin_cpu(struct dma_buf *dbuf,
				     enum dma_data_direction dir)
{
	return 0;
}

static int mtk_vdec_dmabuf_end_cpu(struct dma_buf *dbuf,
				   enum dma_data_direction dir)
{
	return 0;
}

static void mtk_vdec_cap_put(void *buf_priv);

static int mtk_vdec_cap_mmap(void *buf_priv, struct vm_area_struct *vma)
{
	struct mtk_vdec_cap_buf *buf = buf_priv;
	unsigned long orig_pgoff, plane_pages;
	int ret;

	if (!buf)
		return -EINVAL;
	if (buf->is_dc)
		return vb2_dma_contig_memops.mmap(buf->dc_priv, vma);

	orig_pgoff = vma->vm_pgoff;
	plane_pages = buf->size >> PAGE_SHIFT;
	if (orig_pgoff >= plane_pages ||
	    vma_pages(vma) > plane_pages - orig_pgoff)
		return -ENXIO;

	vma->vm_pgoff = orig_pgoff + (buf->offset >> PAGE_SHIFT);
	ret = dma_mmap_attrs(buf->backing->dev, vma, buf->backing->vaddr,
			     buf->backing->dma_addr, buf->backing->total_size,
			     buf->backing->attrs);
	vma->vm_pgoff = orig_pgoff;
	if (ret)
		return ret;

	vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP);
	vma->vm_private_data = &buf->handler;
	vma->vm_ops = &vb2_common_vm_ops;
	vma->vm_ops->open(vma);
	return 0;
}

/* Sliced per-plane dma_buf ops for VIDIOC_EXPBUF / GStreamer DMA_DRM */
static int mtk_vdec_slice_dmabuf_attach(struct dma_buf *dbuf,
					struct dma_buf_attachment *db_attach)
{
	struct mtk_vdec_cap_buf *buf = dbuf->priv;
	struct mtk_vdec_contig_backing *b = buf->backing;
	struct mtk_vdec_dmabuf_attach *attach;
	struct scatterlist *rd, *wr;
	unsigned int i, nents = 0;
	size_t cur_off = 0, start = buf->offset, end = buf->offset + buf->size;
	int ret;

	ret = mtk_vdec_backing_get_sgt(b);
	if (ret)
		return ret;

	for_each_sgtable_sg(b->sgt_full, rd, i) {
		size_t seg_end = cur_off + rd->length;

		if (seg_end > start && cur_off < end)
			nents++;
		cur_off = seg_end;
	}
	if (!nents)
		return -EINVAL;

	attach = kzalloc(sizeof(*attach), GFP_KERNEL);
	if (!attach)
		return -ENOMEM;

	ret = sg_alloc_table(&attach->sgt, nents, GFP_KERNEL);
	if (ret) {
		kfree(attach);
		return ret;
	}

	cur_off = 0;
	wr = attach->sgt.sgl;
	for_each_sgtable_sg(b->sgt_full, rd, i) {
		size_t seg_start = cur_off;
		size_t seg_end = cur_off + rd->length;

		if (seg_end > start && seg_start < end) {
			size_t clip_start = max(seg_start, start);
			size_t clip_end = min(seg_end, end);
			size_t byte_off = rd->offset + (clip_start - seg_start);
			struct page *page = sg_page(rd) +
					    (byte_off >> PAGE_SHIFT);

			sg_set_page(wr, page, clip_end - clip_start,
				    byte_off & ~PAGE_MASK);
			wr = sg_next(wr);
		}
		cur_off = seg_end;
	}

	attach->dma_dir = DMA_NONE;
	db_attach->priv = attach;
	return 0;
}

static int mtk_vdec_slice_dmabuf_vmap(struct dma_buf *dbuf,
				      struct iosys_map *map)
{
	struct mtk_vdec_cap_buf *buf = dbuf->priv;

	if (!buf->vaddr)
		return -EINVAL;
	iosys_map_set_vaddr(map, buf->vaddr);
	return 0;
}

static int mtk_vdec_slice_dmabuf_mmap(struct dma_buf *dbuf,
				      struct vm_area_struct *vma)
{
	return mtk_vdec_cap_mmap(dbuf->priv, vma);
}

static void mtk_vdec_slice_dmabuf_release(struct dma_buf *dbuf)
{
	mtk_vdec_cap_put(dbuf->priv);
}

static const struct dma_buf_ops mtk_vdec_slice_dmabuf_ops = {
	.attach = mtk_vdec_slice_dmabuf_attach,
	.detach = mtk_vdec_dmabuf_detach_common,
	.map_dma_buf = mtk_vdec_dmabuf_map_common,
	.unmap_dma_buf = mtk_vdec_dmabuf_unmap_common,
	.begin_cpu_access = mtk_vdec_dmabuf_begin_cpu,
	.end_cpu_access = mtk_vdec_dmabuf_end_cpu,
	.vmap = mtk_vdec_slice_dmabuf_vmap,
	.mmap = mtk_vdec_slice_dmabuf_mmap,
	.release = mtk_vdec_slice_dmabuf_release,
};

/* Full-backing dma_buf ops used strictly for vpud (refs backing, not plane) */
static int mtk_vdec_backing_dmabuf_attach(struct dma_buf *dbuf,
					  struct dma_buf_attachment *db_attach)
{
	struct mtk_vdec_contig_backing *b = dbuf->priv;
	struct mtk_vdec_dmabuf_attach *attach;
	struct scatterlist *rd, *wr;
	unsigned int i;
	int ret;

	ret = mtk_vdec_backing_get_sgt(b);
	if (ret)
		return ret;

	attach = kzalloc(sizeof(*attach), GFP_KERNEL);
	if (!attach)
		return -ENOMEM;

	ret = sg_alloc_table(&attach->sgt, b->sgt_full->orig_nents, GFP_KERNEL);
	if (ret) {
		kfree(attach);
		return ret;
	}

	rd = b->sgt_full->sgl;
	wr = attach->sgt.sgl;
	for (i = 0; i < attach->sgt.orig_nents; i++) {
		sg_set_page(wr, sg_page(rd), rd->length, rd->offset);
		rd = sg_next(rd);
		wr = sg_next(wr);
	}

	attach->dma_dir = DMA_NONE;
	db_attach->priv = attach;
	return 0;
}

static int mtk_vdec_backing_dmabuf_vmap(struct dma_buf *dbuf,
					struct iosys_map *map)
{
	struct mtk_vdec_contig_backing *b = dbuf->priv;

	if (!b->vaddr)
		return -EINVAL;
	iosys_map_set_vaddr(map, b->vaddr);
	return 0;
}

static int mtk_vdec_backing_dmabuf_mmap(struct dma_buf *dbuf,
					struct vm_area_struct *vma)
{
	struct mtk_vdec_contig_backing *b = dbuf->priv;
	unsigned long nr_pages = b->total_size >> PAGE_SHIFT;

	if (vma->vm_pgoff >= nr_pages ||
	    vma_pages(vma) > nr_pages - vma->vm_pgoff)
		return -ENXIO;

	return dma_mmap_attrs(b->dev, vma, b->vaddr, b->dma_addr,
			      b->total_size, b->attrs);
}

static void mtk_vdec_backing_dmabuf_release(struct dma_buf *dbuf)
{
	mtk_vdec_backing_put(dbuf->priv);
}

static const struct dma_buf_ops mtk_vdec_backing_dmabuf_ops = {
	.attach = mtk_vdec_backing_dmabuf_attach,
	.detach = mtk_vdec_dmabuf_detach_common,
	.map_dma_buf = mtk_vdec_dmabuf_map_common,
	.unmap_dma_buf = mtk_vdec_dmabuf_unmap_common,
	.begin_cpu_access = mtk_vdec_dmabuf_begin_cpu,
	.end_cpu_access = mtk_vdec_dmabuf_end_cpu,
	.vmap = mtk_vdec_backing_dmabuf_vmap,
	.mmap = mtk_vdec_backing_dmabuf_mmap,
	.release = mtk_vdec_backing_dmabuf_release,
};

static struct mtk_vdec_cap_buf *mtk_vdec_cap_alloc_dc_wrap(struct vb2_buffer *vb,
							   struct device *dev,
							   unsigned long size)
{
	struct mtk_vdec_cap_buf *buf;
	void *dc_priv;

	buf = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return ERR_PTR(-ENOMEM);

	dc_priv = vb2_dma_contig_memops.alloc(vb, dev, size);
	if (IS_ERR(dc_priv)) {
		kfree(buf);
		return dc_priv;
	}

	buf->is_dc = true;
	buf->dc_priv = dc_priv;
	buf->vb = vb;
	buf->dev = dev;
	buf->size = size;
	return buf;
}

static void *mtk_vdec_cap_alloc(struct vb2_buffer *vb, struct device *dev,
				unsigned long size)
{
	struct mtk_vdec_cap_buf *buf, *p0;
	struct mtk_vdec_contig_backing *b;

	if (WARN_ON(!dev))
		return ERR_PTR(-EINVAL);

	if (!vb->planes[0].mem_priv) {
		unsigned long y_sz, c_sz, total_sz;

		if (vb->num_planes != 2 || !vb->planes[0].length ||
		    !vb->planes[1].length ||
		    !PAGE_ALIGNED(vb->planes[0].length))
			return mtk_vdec_cap_alloc_dc_wrap(vb, dev, size);

		y_sz = PAGE_ALIGN(vb->planes[0].length);
		c_sz = PAGE_ALIGN(vb->planes[1].length);
		total_sz = y_sz + c_sz;
		if (y_sz != size || total_sz < y_sz)
			return mtk_vdec_cap_alloc_dc_wrap(vb, dev, size);

		b = kzalloc(sizeof(*b), GFP_KERNEL);
		if (!b)
			return ERR_PTR(-ENOMEM);

		b->dev = get_device(dev);
		b->total_size = total_sz;
		b->attrs = vb->vb2_queue->dma_attrs;
		mutex_init(&b->sgt_lock);
		refcount_set(&b->refcount, 1);
		b->vaddr = dma_alloc_attrs(dev, total_sz, &b->dma_addr,
					   GFP_KERNEL | vb->vb2_queue->gfp_flags,
					   b->attrs);
		if (!b->vaddr) {
			put_device(b->dev);
			kfree(b);
			return ERR_PTR(-ENOMEM);
		}

		buf = kzalloc(sizeof(*buf), GFP_KERNEL);
		if (!buf) {
			mtk_vdec_backing_put(b);
			return ERR_PTR(-ENOMEM);
		}

		buf->backing = b;
		buf->vb = vb;
		buf->dev = dev;
		buf->offset = 0;
		buf->size = y_sz;
		buf->dma_addr = b->dma_addr;
		buf->vaddr = b->vaddr;
		refcount_set(&buf->refcount, 1);
		buf->handler.refcount = &buf->refcount;
		buf->handler.put = mtk_vdec_cap_put;
		buf->handler.arg = buf;
		return buf;
	}

	p0 = vb->planes[0].mem_priv;
	if (!p0->is_dc && p0->backing &&
	    p0->backing->total_size >= p0->size + size) {
		buf = kzalloc(sizeof(*buf), GFP_KERNEL);
		if (!buf)
			return ERR_PTR(-ENOMEM);

		b = p0->backing;
		refcount_inc(&b->refcount);
		buf->backing = b;
		buf->vb = vb;
		buf->dev = dev;
		buf->offset = p0->size;
		buf->size = size;
		buf->dma_addr = b->dma_addr + p0->size;
		buf->vaddr = (u8 *)b->vaddr + p0->size;
		refcount_set(&buf->refcount, 1);
		buf->handler.refcount = &buf->refcount;
		buf->handler.put = mtk_vdec_cap_put;
		buf->handler.arg = buf;
		return buf;
	}

	return mtk_vdec_cap_alloc_dc_wrap(vb, dev, size);
}

static void mtk_vdec_cap_put(void *buf_priv)
{
	struct mtk_vdec_cap_buf *buf = buf_priv;

	if (!buf)
		return;
	if (buf->is_dc) {
		vb2_dma_contig_memops.put(buf->dc_priv);
		kfree(buf);
		return;
	}
	if (!refcount_dec_and_test(&buf->refcount))
		return;
	mtk_vdec_backing_put(buf->backing);
	kfree(buf);
}

static struct dma_buf *mtk_vdec_cap_get_dmabuf(struct vb2_buffer *vb,
					       void *buf_priv,
					       unsigned long flags)
{
	struct mtk_vdec_cap_buf *buf = buf_priv;
	DEFINE_DMA_BUF_EXPORT_INFO(exp_info);
	struct dma_buf *dbuf;

	if (!buf)
		return NULL;
	if (buf->is_dc)
		return vb2_dma_contig_memops.get_dmabuf(vb, buf->dc_priv, flags);

	if (mtk_vdec_backing_get_sgt(buf->backing))
		return NULL;

	if (buf->offset == 0 && buf->backing->total_size >= buf->size) {
		exp_info.ops = &mtk_vdec_backing_dmabuf_ops;
		exp_info.size = buf->backing->total_size;
		exp_info.flags = flags;
		exp_info.priv = buf->backing;

		dbuf = dma_buf_export(&exp_info);
		if (IS_ERR(dbuf))
			return NULL;

		refcount_inc(&buf->backing->refcount);
		return dbuf;
	}

	exp_info.ops = &mtk_vdec_slice_dmabuf_ops;
	exp_info.size = buf->size;
	exp_info.flags = flags;
	exp_info.priv = buf;

	dbuf = dma_buf_export(&exp_info);
	if (IS_ERR(dbuf))
		return NULL;

	refcount_inc(&buf->refcount);
	return dbuf;
}

static void *mtk_vdec_cap_cookie(struct vb2_buffer *vb, void *buf_priv)
{
	struct mtk_vdec_cap_buf *buf = buf_priv;

	if (buf->is_dc)
		return vb2_dma_contig_memops.cookie(vb, buf->dc_priv);
	return &buf->dma_addr;
}

static void *mtk_vdec_cap_vaddr(struct vb2_buffer *vb, void *buf_priv)
{
	struct mtk_vdec_cap_buf *buf = buf_priv;

	if (buf->is_dc)
		return vb2_dma_contig_memops.vaddr(vb, buf->dc_priv);
	return buf->vaddr;
}

static unsigned int mtk_vdec_cap_num_users(void *buf_priv)
{
	struct mtk_vdec_cap_buf *buf = buf_priv;

	if (buf->is_dc)
		return vb2_dma_contig_memops.num_users(buf->dc_priv);
	return refcount_read(&buf->refcount);
}

static void mtk_vdec_cap_prepare(void *buf_priv)
{
	struct mtk_vdec_cap_buf *buf = buf_priv;

	if (buf->is_dc)
		vb2_dma_contig_memops.prepare(buf->dc_priv);
}

static void mtk_vdec_cap_finish(void *buf_priv)
{
	struct mtk_vdec_cap_buf *buf = buf_priv;

	if (buf->is_dc)
		vb2_dma_contig_memops.finish(buf->dc_priv);
}

static void *mtk_vdec_cap_attach_dmabuf(struct vb2_buffer *vb,
					struct device *dev,
					struct dma_buf *dbuf,
					unsigned long size)
{
	struct mtk_vdec_cap_buf *buf;
	void *dc_priv;

	buf = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return ERR_PTR(-ENOMEM);

	dc_priv = vb2_dma_contig_memops.attach_dmabuf(vb, dev, dbuf, size);
	if (IS_ERR(dc_priv)) {
		kfree(buf);
		return dc_priv;
	}

	buf->is_dc = true;
	buf->dc_priv = dc_priv;
	buf->vb = vb;
	buf->dev = dev;
	buf->size = size;
	return buf;
}

static void mtk_vdec_cap_detach_dmabuf(void *buf_priv)
{
	struct mtk_vdec_cap_buf *buf = buf_priv;

	if (!buf)
		return;
	vb2_dma_contig_memops.detach_dmabuf(buf->dc_priv);
	kfree(buf);
}

static int mtk_vdec_cap_map_dmabuf(void *buf_priv)
{
	struct mtk_vdec_cap_buf *buf = buf_priv;

	return vb2_dma_contig_memops.map_dmabuf(buf->dc_priv);
}

static void mtk_vdec_cap_unmap_dmabuf(void *buf_priv)
{
	struct mtk_vdec_cap_buf *buf = buf_priv;

	vb2_dma_contig_memops.unmap_dmabuf(buf->dc_priv);
}

const struct vb2_mem_ops mtk_vdec_cap_memops = {
	.alloc = mtk_vdec_cap_alloc,
	.put = mtk_vdec_cap_put,
	.get_dmabuf = mtk_vdec_cap_get_dmabuf,
	.cookie = mtk_vdec_cap_cookie,
	.vaddr = mtk_vdec_cap_vaddr,
	.mmap = mtk_vdec_cap_mmap,
	.prepare = mtk_vdec_cap_prepare,
	.finish = mtk_vdec_cap_finish,
	.attach_dmabuf = mtk_vdec_cap_attach_dmabuf,
	.detach_dmabuf = mtk_vdec_cap_detach_dmabuf,
	.map_dmabuf = mtk_vdec_cap_map_dmabuf,
	.unmap_dmabuf = mtk_vdec_cap_unmap_dmabuf,
	.num_users = mtk_vdec_cap_num_users,
};

struct dma_buf *mtk_vdec_cap_export_vpud_dmabuf(struct vb2_buffer *vb,
						size_t y_sz, size_t need_sz,
						dma_addr_t *iova,
						size_t *out_size)
{
	struct mtk_vdec_cap_buf *p0, *p1;
	struct mtk_vdec_contig_backing *b;
	DEFINE_DMA_BUF_EXPORT_INFO(exp_info);
	struct dma_buf *dbuf;

	if (vb->memory != VB2_MEMORY_MMAP || vb->num_planes != 2)
		return NULL;

	p0 = vb->planes[0].mem_priv;
	p1 = vb->planes[1].mem_priv;
	if (!p0 || !p1 || p0->is_dc || p1->is_dc)
		return NULL;

	b = p0->backing;
	if (!b || b != p1->backing || p0->offset != 0 || p1->offset != y_sz ||
	    b->total_size < need_sz)
		return NULL;

	if (mtk_vdec_backing_get_sgt(b))
		return NULL;

	exp_info.ops = &mtk_vdec_backing_dmabuf_ops;
	exp_info.size = b->total_size;
	exp_info.flags = O_RDWR | O_CLOEXEC;
	exp_info.priv = b;

	dbuf = dma_buf_export(&exp_info);
	if (IS_ERR(dbuf))
		return NULL;

	refcount_inc(&b->refcount);
	*iova = b->dma_addr;
	*out_size = b->total_size;
	return dbuf;
}

struct dma_buf *mtk_vdec_cap_alloc_staging_dmabuf(struct device *dev,
						  size_t need_sz,
						  dma_addr_t *iova,
						  size_t *out_size,
						  void **out_vaddr)
{
	struct mtk_vdec_contig_backing *b;
	DEFINE_DMA_BUF_EXPORT_INFO(exp_info);
	struct dma_buf *dbuf;
	size_t total_sz;

	if (!dev || !need_sz)
		return NULL;

	total_sz = PAGE_ALIGN(need_sz);
	if (total_sz < need_sz)
		return NULL;

	b = kzalloc(sizeof(*b), GFP_KERNEL);
	if (!b)
		return NULL;

	b->dev = get_device(dev);
	b->total_size = total_sz;
	mutex_init(&b->sgt_lock);
	refcount_set(&b->refcount, 1);
	b->vaddr = dma_alloc_attrs(dev, total_sz, &b->dma_addr,
				   GFP_KERNEL | __GFP_ZERO, 0);
	if (!b->vaddr) {
		put_device(b->dev);
		kfree(b);
		return NULL;
	}

	if (mtk_vdec_backing_get_sgt(b)) {
		mtk_vdec_backing_put(b);
		return NULL;
	}

	exp_info.ops = &mtk_vdec_backing_dmabuf_ops;
	exp_info.size = total_sz;
	exp_info.flags = O_RDWR | O_CLOEXEC;
	exp_info.priv = b;

	dbuf = dma_buf_export(&exp_info);
	if (IS_ERR(dbuf)) {
		mtk_vdec_backing_put(b);
		return NULL;
	}

	*iova = b->dma_addr;
	*out_size = total_sz;
	*out_vaddr = b->vaddr;
	return dbuf;
}
