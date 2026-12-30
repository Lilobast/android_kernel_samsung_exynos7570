/* SPDX-License-Identifier: GPL-2.0 */
/* Small driver for the ISP System MMU (v7) of the Exynos 7570: one address space, used by fimc-is only. */
#ifndef J3_IS_IOMMU_H
#define J3_IS_IOMMU_H

#include <linux/types.h>
#include <linux/scatterlist.h>
#include <linux/mm.h>

/* power (call with the ISP power domain on; nested calls are counted) */
int j3is_iommu_resume(void);
void j3is_iommu_suspend(void);
bool j3is_iommu_ready(void);

/* mappings: may be made with the MMU off; both return 0 on failure */
dma_addr_t j3is_iommu_map_sg(struct scatterlist *sgl, unsigned int nents, size_t size);
dma_addr_t j3is_iommu_map_pages(struct page **pages, unsigned int npages);
void j3is_iommu_unmap(dma_addr_t iova);

/* physical address of a mapped I/O address, 0 if unmapped */
phys_addr_t j3is_iommu_iova_to_phys(dma_addr_t iova);
unsigned int j3is_iommu_fault_count(void);
void j3is_iommu_show(void);
#endif
