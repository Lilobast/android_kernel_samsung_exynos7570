// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung Exynos5 SoC series FIMC-IS driver
 *
 * Copyright (c) 2011 Samsung Electronics Co., Ltd
 *
 * Buffers of the 4.19 port: private buffers, video buffers (DMABUF import and MMAP) and the memory of the DDK
 * library. All of them are ordinary pages mapped by the ISP System MMU, nothing is reserved while the camera is closed.
 */

#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include <asm/cacheflush.h>
#include <media/videobuf2-memops.h>

#include "fimc-is-core.h"
#include "fimc-is-cmd.h"
#include "fimc-is-regs.h"
#include "fimc-is-err.h"
#include "fimc-is-binary.h"
#include "j3-is-iommu.h"

/* ---- page arrays ---- */

static void pages_free(struct page **pages, unsigned int n)
{
	unsigned int i;

	for (i = 0; i < n; i++)
		if (pages[i])
			__free_page(pages[i]);
	kvfree(pages);
}

static struct page **pages_alloc(unsigned int n)
{
	struct page **pages = kvcalloc(n, sizeof(*pages), GFP_KERNEL);
	unsigned int i;

	if (!pages)
		return NULL;
	for (i = 0; i < n; i++) {
		pages[i] = alloc_page(GFP_KERNEL | __GFP_ZERO | __GFP_NOWARN);
		if (!pages[i]) {
			pages_free(pages, i);
			return NULL;
		}
		/* the device must see the zeroes */
		__flush_dcache_area(page_address(pages[i]), PAGE_SIZE);
	}
	return pages;
}

/* ---- private buffers ---- */

static void priv_free(struct fimc_is_priv_buf *pbuf)
{
	if (!pbuf)
		return;
	j3is_iommu_unmap(pbuf->dvaddr);
	vunmap(pbuf->kvaddr);
	pages_free(pbuf->pages, pbuf->npages);
	kfree(pbuf);
}

static ulong priv_kvaddr(struct fimc_is_priv_buf *pbuf)
{
	return pbuf ? (ulong)pbuf->kvaddr : 0;
}

static dma_addr_t priv_dvaddr(struct fimc_is_priv_buf *pbuf)
{
	return pbuf ? pbuf->dvaddr : 0;
}

static phys_addr_t priv_phaddr(struct fimc_is_priv_buf *pbuf)
{
	return pbuf ? page_to_phys(pbuf->pages[0]) : 0;
}

static bool priv_range_ok(struct fimc_is_priv_buf *pbuf, off_t offset, size_t size)
{
	return pbuf && offset >= 0 && size && offset + size <= pbuf->size;
}

static void priv_sync_for_device(struct fimc_is_priv_buf *pbuf,
		off_t offset, size_t size, enum dma_data_direction dir)
{
	if (priv_range_ok(pbuf, offset, size))
		__dma_map_area(pbuf->kvaddr + offset, size, dir);
}

static void priv_sync_for_cpu(struct fimc_is_priv_buf *pbuf,
		off_t offset, size_t size, enum dma_data_direction dir)
{
	if (priv_range_ok(pbuf, offset, size))
		__dma_unmap_area(pbuf->kvaddr + offset, size, dir);
}

static const struct fimc_is_priv_buf_ops fimc_is_priv_buf_ops_pages = {
	.free			= priv_free,
	.kvaddr			= priv_kvaddr,
	.dvaddr			= priv_dvaddr,
	.phaddr			= priv_phaddr,
	.sync_for_device	= priv_sync_for_device,
	.sync_for_cpu		= priv_sync_for_cpu,
};

static struct fimc_is_priv_buf *priv_alloc(void *ctx, size_t size, size_t align)
{
	struct fimc_is_priv_buf *buf = kzalloc(sizeof(*buf), GFP_KERNEL);

	if (!buf)
		return ERR_PTR(-ENOMEM);

	buf->size = size;
	buf->align = align;
	buf->ops = &fimc_is_priv_buf_ops_pages;
	buf->npages = PAGE_ALIGN(size) >> PAGE_SHIFT;
	buf->pages = pages_alloc(buf->npages);
	if (!buf->pages)
		goto err_pages;
	buf->kvaddr = vmap(buf->pages, buf->npages, VM_MAP, PAGE_KERNEL);
	if (!buf->kvaddr)
		goto err_vmap;
	buf->dvaddr = j3is_iommu_map_pages(buf->pages, buf->npages);
	if (!buf->dvaddr)
		goto err_iommu;
	return buf;

err_iommu:
	vunmap(buf->kvaddr);
err_vmap:
	pages_free(buf->pages, buf->npages);
err_pages:
	kfree(buf);
	err("failed to allocate a private buffer, size: %zd", size);
	return ERR_PTR(-ENOMEM);
}

/* memory the hardware never reads or writes (library log) */
static void km_free(struct fimc_is_priv_buf *pbuf)
{
	kvfree(pbuf->kvaddr);
	kfree(pbuf);
}

static const struct fimc_is_priv_buf_ops fimc_is_priv_buf_ops_km = {
	.free			= km_free,
	.kvaddr			= priv_kvaddr,
};

static struct fimc_is_priv_buf *fimc_is_kmalloc(size_t size, size_t align)
{
	struct fimc_is_priv_buf *buf = kzalloc(sizeof(*buf), GFP_KERNEL);

	if (!buf)
		return ERR_PTR(-ENOMEM);
	buf->kvaddr = kvzalloc(size, GFP_KERNEL);
	if (!buf->kvaddr) {
		kfree(buf);
		return ERR_PTR(-ENOMEM);
	}
	buf->size = size;
	buf->align = align;
	buf->ops = &fimc_is_priv_buf_ops_km;
	return buf;
}

/* ---- video buffers ---- */

struct j3is_plane {
	struct device *dev;
	size_t size;
	enum dma_data_direction dir;
	dma_addr_t iova;
	void *kva;			/* made on first use: only the metadata plane needs it */
	struct mutex lock;

	/* MMAP */
	struct page **pages;
	unsigned int npages;
	refcount_t ref;
	struct vb2_vmarea_handler handler;

	/* DMABUF */
	struct dma_buf *dbuf;
	struct dma_buf_attachment *att;
	struct sg_table *sgt;
};

static void plane_put(void *priv)
{
	struct j3is_plane *p = priv;

	if (!refcount_dec_and_test(&p->ref))
		return;
	j3is_iommu_unmap(p->iova);
	vunmap(p->kva);
	pages_free(p->pages, p->npages);
	kfree(p);
}

static void *plane_alloc(struct device *dev, unsigned long attrs, unsigned long size,
		enum dma_data_direction dir, gfp_t gfp, int memflags)
{
	struct j3is_plane *p = kzalloc(sizeof(*p), GFP_KERNEL);

	if (!p)
		return ERR_PTR(-ENOMEM);
	p->dev = dev;
	p->size = size;
	p->dir = dir;
	mutex_init(&p->lock);
	p->npages = PAGE_ALIGN(size) >> PAGE_SHIFT;
	p->pages = pages_alloc(p->npages);
	if (!p->pages)
		goto err;
	p->iova = j3is_iommu_map_pages(p->pages, p->npages);
	if (!p->iova) {
		pages_free(p->pages, p->npages);
		goto err;
	}
	p->handler.refcount = &p->ref;
	p->handler.put = plane_put;
	p->handler.arg = p;
	refcount_set(&p->ref, 1);
	return p;
err:
	kfree(p);
	return ERR_PTR(-ENOMEM);
}

static int plane_mmap(void *priv, struct vm_area_struct *vma)
{
	struct j3is_plane *p = priv;
	unsigned long addr = vma->vm_start;
	unsigned int i, n = vma_pages(vma);
	int ret;

	if (!p->pages || n > p->npages)
		return -EINVAL;
	for (i = 0; i < n; i++, addr += PAGE_SIZE) {
		ret = vm_insert_page(vma, addr, p->pages[i]);
		if (ret)
			return ret;
	}
	vma->vm_flags |= VM_DONTEXPAND | VM_DONTDUMP;
	vma->vm_private_data = &p->handler;
	vma->vm_ops = &vb2_common_vm_ops;
	vma->vm_ops->open(vma);
	return 0;
}

static unsigned int plane_num_users(void *priv)
{
	return refcount_read(&((struct j3is_plane *)priv)->ref);
}

static void *plane_attach_dmabuf(struct device *dev, struct dma_buf *dbuf, unsigned long size,
		enum dma_data_direction dir)
{
	struct j3is_plane *p;
	int ret = -ENOMEM;

	if (dbuf->size < size) {
		err("dma-buf too small: %zu < %lu", dbuf->size, size);
		return ERR_PTR(-EINVAL);
	}
	p = kzalloc(sizeof(*p), GFP_KERNEL);
	if (!p)
		return ERR_PTR(-ENOMEM);
	p->dev = dev;
	p->size = size;
	p->dir = dir;
	mutex_init(&p->lock);
	p->dbuf = dbuf;

	p->att = dma_buf_attach(dbuf, dev);
	if (IS_ERR(p->att)) {
		ret = PTR_ERR(p->att);
		goto err_attach;
	}
	p->sgt = dma_buf_map_attachment(p->att, DMA_BIDIRECTIONAL);
	if (IS_ERR_OR_NULL(p->sgt)) {
		ret = p->sgt ? PTR_ERR(p->sgt) : -ENOMEM;
		goto err_map;
	}
	p->iova = j3is_iommu_map_sg(p->sgt->sgl, p->sgt->orig_nents, size);
	if (!p->iova)
		goto err_iommu;
	return p;

err_iommu:
	dma_buf_unmap_attachment(p->att, p->sgt, DMA_BIDIRECTIONAL);
err_map:
	dma_buf_detach(dbuf, p->att);
err_attach:
	kfree(p);
	err("dma-buf import failed(%d)", ret);
	return ERR_PTR(ret);
}

static void plane_detach_dmabuf(void *priv)
{
	struct j3is_plane *p = priv;

	j3is_iommu_unmap(p->iova);
	if (p->kva) {
		dma_buf_vunmap(p->dbuf, p->kva);
		dma_buf_end_cpu_access(p->dbuf, DMA_BIDIRECTIONAL);
	}
	dma_buf_unmap_attachment(p->att, p->sgt, DMA_BIDIRECTIONAL);
	dma_buf_detach(p->dbuf, p->att);
	kfree(p);
}

/* the buffer stays mapped from attach to detach */
static int plane_map_dmabuf(void *priv, size_t size, int memflags)
{
	return 0;
}

static void plane_unmap_dmabuf(void *priv, size_t size)
{
}

static void plane_prepare(void *priv, size_t size, int memflags)
{
	struct j3is_plane *p = priv;
	unsigned int i;

	if (p->sgt)
		dma_sync_sg_for_device(p->dev, p->sgt->sgl, p->sgt->orig_nents, p->dir);
	else
		for (i = 0; i < p->npages; i++)
			__dma_map_area(page_address(p->pages[i]), PAGE_SIZE, p->dir);
}

static void plane_finish(void *priv, size_t size, int memflags)
{
	struct j3is_plane *p = priv;
	unsigned int i;

	if (p->dir == DMA_TO_DEVICE)
		return;
	if (p->sgt)
		dma_sync_sg_for_cpu(p->dev, p->sgt->sgl, p->sgt->orig_nents, p->dir);
	else
		for (i = 0; i < p->npages; i++)
			__dma_unmap_area(page_address(p->pages[i]), PAGE_SIZE, p->dir);
}

static void *plane_vaddr(void *priv)
{
	struct j3is_plane *p = priv;

	mutex_lock(&p->lock);
	if (!p->kva) {
		if (p->pages) {
			p->kva = vmap(p->pages, p->npages, VM_MAP, PAGE_KERNEL);
		} else if (!dma_buf_begin_cpu_access(p->dbuf, DMA_BIDIRECTIONAL)) {
			p->kva = dma_buf_vmap(p->dbuf);
			if (IS_ERR(p->kva))
				p->kva = NULL;
			if (!p->kva)
				dma_buf_end_cpu_access(p->dbuf, DMA_BIDIRECTIONAL);
		}
	}
	mutex_unlock(&p->lock);
	return p->kva;
}

static void *plane_cookie(void *priv)
{
	return priv;
}

static const struct vb2_mem_ops j3is_vb2_memops = {
	.alloc		= plane_alloc,
	.put		= plane_put,
	.mmap		= plane_mmap,
	.num_users	= plane_num_users,
	.attach_dmabuf	= plane_attach_dmabuf,
	.detach_dmabuf	= plane_detach_dmabuf,
	.map_dmabuf	= plane_map_dmabuf,
	.unmap_dmabuf	= plane_unmap_dmabuf,
	.prepare	= plane_prepare,
	.finish		= plane_finish,
	.vaddr		= plane_vaddr,
	.cookie		= plane_cookie,
};

static ulong buf_plane_kvaddr(struct fimc_is_vb2_buf *vbuf, u32 plane)
{
	return (ulong)vb2_plane_vaddr(&vbuf->vb.vb2_buf, plane);
}

static ulong buf_plane_cookie(struct fimc_is_vb2_buf *vbuf, u32 plane)
{
	return (ulong)vb2_plane_cookie(&vbuf->vb.vb2_buf, plane);
}

static dma_addr_t buf_plane_dvaddr(struct fimc_is_vb2_buf *vbuf, u32 plane)
{
	struct j3is_plane *p = vb2_plane_cookie(&vbuf->vb.vb2_buf, plane);

	/* data_offset is not used by this driver's users */
	return WARN_ON(!p) ? 0 : p->iova;
}

static const struct fimc_is_vb2_buf_ops fimc_is_vb2_buf_ops_pages = {
	.plane_kvaddr	= buf_plane_kvaddr,
	.plane_cookie	= buf_plane_cookie,
	.plane_dvaddr	= buf_plane_dvaddr,
};

/* ---- context: the device whose DMA settings are used for imported buffers ---- */

static void *mem_ctx_init(struct platform_device *pdev)
{
	int ret;

	if (!j3is_iommu_ready())
		return ERR_PTR(-EPROBE_DEFER);
	/* pages may be anywhere in RAM (all below 4 GB on this SoC), the MMU gives the hardware its 32-bit addresses */
	ret = dma_coerce_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(36));
	return ret ? ERR_PTR(ret) : &pdev->dev;
}

static int mem_ctx_resume(void *ctx)
{
	return ctx ? j3is_iommu_resume() : -ENOENT;
}

static void mem_ctx_suspend(void *ctx)
{
	if (ctx)
		j3is_iommu_suspend();
}

static const struct fimc_is_mem_ops fimc_is_mem_ops_pages = {
	.init			= mem_ctx_init,
	.resume			= mem_ctx_resume,
	.suspend		= mem_ctx_suspend,
	.alloc			= priv_alloc,
};

int fimc_is_mem_init(struct fimc_is_mem *mem, struct platform_device *pdev)
{
	mem->fimc_is_mem_ops = &fimc_is_mem_ops_pages;
	mem->vb2_mem_ops = &j3is_vb2_memops;
	mem->fimc_is_vb2_buf_ops = &fimc_is_vb2_buf_ops_pages;
	mem->kmalloc = &fimc_is_kmalloc;

	mem->default_ctx = CALL_PTR_MEMOP(mem, init, pdev);
	if (IS_ERR(mem->default_ctx)) {
		int ret = PTR_ERR(mem->default_ctx);

		mem->default_ctx = NULL;
		return ret;
	}
	return 0;
}

/* ---- DDK library: linked for one fixed address in the vmalloc area ---- */

static struct vm_struct *lib_area;
static struct page **lib_pages;
static DEFINE_MUTEX(lib_lock);
#define LIB_NPAGES	(PAGE_ALIGN(LIB_SIZE) >> PAGE_SHIFT)

/* takes the address range early, before anything else in the vmalloc area can get it (no RAM is used) */
static int __init j3is_lib_area_init(void)
{
	if (!j3_camera_enabled)
		return 0;
	BUILD_BUG_ON(LIB_START < VMALLOC_START || LIB_START + LIB_SIZE > VMALLOC_END);
	lib_area = __get_vm_area(LIB_SIZE + PAGE_SIZE, VM_MAP, LIB_START, LIB_START + LIB_SIZE + 2 * PAGE_SIZE);
	if (!lib_area || (ulong)lib_area->addr != LIB_START) {
		pr_err("[@][ERR] library address %lx is not free\n", LIB_START);
		if (lib_area)
			free_vm_area(lib_area);
		lib_area = NULL;
	}
	return 0;
}
core_initcall(j3is_lib_area_init);

int j3is_lib_mem_get(void)
{
	int ret = 0;

	mutex_lock(&lib_lock);
	if (lib_pages)
		goto out;
	if (!lib_area) {
		ret = -ENODEV;
		goto out;
	}
	lib_pages = pages_alloc(LIB_NPAGES);
	if (!lib_pages) {
		ret = -ENOMEM;
		goto out;
	}
	ret = map_kernel_range_noflush(LIB_START, LIB_SIZE, PAGE_KERNEL_EXEC, lib_pages);
	if (ret < 0) {
		unmap_kernel_range(LIB_START, LIB_SIZE);
		pages_free(lib_pages, LIB_NPAGES);
		lib_pages = NULL;
		goto out;
	}
	ret = 0;
	flush_cache_vmap(LIB_START, LIB_START + LIB_SIZE);
out:
	mutex_unlock(&lib_lock);
	if (ret)
		err("no memory for the library(%d)", ret);
	return ret;
}

void j3is_lib_mem_put(void)
{
	mutex_lock(&lib_lock);
	if (lib_pages) {
		unmap_kernel_range(LIB_START, LIB_SIZE);
		pages_free(lib_pages, LIB_NPAGES);
		lib_pages = NULL;
	}
	mutex_unlock(&lib_lock);
}
