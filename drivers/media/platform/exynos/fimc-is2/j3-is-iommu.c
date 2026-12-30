// SPDX-License-Identifier: GPL-2.0
/*
 * System MMU (v7) of the Exynos 7570 ISP block, for the fimc-is2 port on 4.19.
 *
 * The 3.18 kernel ran the ISP through the exynos-iovmm layer; the 4.19 one no longer fits this SoC (other register
 * layout), so this is a small self-contained driver: one address space, one user (fimc-is). Register use and page
 * table format follow drivers/iommu/exynos-iommu.c of the Samsung 3.18 kernel.
 *
 * A page fault does not panic: the first ones are logged, a scratch page is mapped at the faulting address so the
 * hardware can go on, and the fault counter tells the camera driver that the picture is broken.
 */
#undef pr_fmt
#define pr_fmt(fmt) "j3is-iommu: " fmt

#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <asm/cacheflush.h>

#include "j3-is-iommu.h"

#define REG_CTRL		0x000
#define REG_CFG			0x004
#define REG_PT_BASE_PPN		0x00C
#define REG_FLUSH		0x010
#define REG_VERSION		0x034
#define REG_INT_STATUS		0x060
#define REG_INT_CLEAR		0x064
#define REG_FAULT_ADDR		0x070
#define REG_FAULT_TRANS_INFO	0x078
#define REG_CAPA_V7		0x870
#define REG_PUBLIC_WAY_CFG	0x120
#define REG_PRIVATE_WAY_CFG(n)	(0x200 + (n) * 0x10)
#define REG_PRIVATE_ID(n)	(0x20C + (n) * 0x10)

#define CTRL_ENABLE		0x5
#define CTRL_BLOCK		0x7

#define CFG_MASK		0x01101FBC
#define CFG_ACGEN		BIT(24)
#define CFG_FLPDCACHE		BIT(20)
#define CFG_QOS_OVERRIDE	BIT(11)
#define CFG_QOS(n)		(((n) & 0xF) << 7)

#define WAY_FETCH_MASK		(7 << 5)
#define WAY_FETCH_BL1		(0 << 5)
#define WAY_FETCH_BL2		(1 << 5)
#define WAY_FETCH_BL4		(2 << 5)
#define WAY_DIR_MASK		(3 << 2)
#define WAY_DIR_PREDICTION	(2 << 2)
#define WAY_TARGET_MASK		(3 << 8)
#define WAY_TARGET_READ		(1 << 8)
#define WAY_TARGET_WRITE	(2 << 8)
#define WAY_ID_MATCH		BIT(4)
#define WAY_PREFETCH		BIT(1)
#define WAY_VALID		BIT(0)

#define SECT_SHIFT		20
#define SECT_SIZE		(1UL << SECT_SHIFT)
#define L1_ENTRIES		4096
#define L2_ENTRIES		256
#define L1_ORDER		2			/* 16 KB */
#define L2_SHARE		BIT(4)

#define l1_idx(iova)		((u32)(iova) >> SECT_SHIFT)
#define l2_idx(iova)		(((u32)(iova) >> PAGE_SHIFT) & (L2_ENTRIES - 1))
#define mk_l1(pa)		((u32)((pa) >> 4) | 1)	/* no "shared" bit: bit 6 is address bit 10 of a second level table */
#define mk_l2(pa)		((u32)((pa) >> 4) | 2 | L2_SHARE)
#define l1_table_pa(e)		(((phys_addr_t)((e) & ~0x3Fu)) << 4)
#define l2_page_pa(e)		(((phys_addr_t)((e) & ~0xFFu)) << 4)

/* same window as the 3.18 kernel; address 0 stays invalid, as the ISP code uses it for "no buffer" */
#define IOVA_START		0x10000000UL
#define IOVA_END		0xC0000000UL
#define IOVA_ALIGN		SZ_64K
#define IOVA_GUARD		SZ_64K			/* unmapped gap: the TLB prefetches past a buffer */

struct j3is_way {
	u8 id;
	bool write;
	u32 attr;
};

/* tlb properties of sysmmu_isp in the stock device tree */
static const struct j3is_way ways[] = {
	{ 0x0, true,  WAY_FETCH_BL1 | WAY_DIR_PREDICTION | WAY_PREFETCH },
	{ 0x4, true,  WAY_FETCH_BL1 | WAY_DIR_PREDICTION | WAY_PREFETCH },
	{ 0x1, false, WAY_FETCH_BL1 | WAY_DIR_PREDICTION | WAY_PREFETCH },
	{ 0x1, true,  WAY_FETCH_BL1 | WAY_DIR_PREDICTION | WAY_PREFETCH },
	{ 0x5, true,  WAY_FETCH_BL1 | WAY_DIR_PREDICTION | WAY_PREFETCH },
	{ 0x2, true,  WAY_FETCH_BL1 | WAY_DIR_PREDICTION | WAY_PREFETCH },
	{ 0x6, true,  WAY_FETCH_BL1 | WAY_DIR_PREDICTION | WAY_PREFETCH },
	{ 0xA, true,  WAY_FETCH_BL1 | WAY_DIR_PREDICTION | WAY_PREFETCH },
	{ 0x3, true,  WAY_FETCH_BL1 | WAY_DIR_PREDICTION | WAY_PREFETCH },
	{ 0x3, false, WAY_FETCH_BL2 },
};

struct j3is_region {
	struct list_head node;
	unsigned long start;
	size_t size;				/* mapped bytes, without the guard */
};

static struct {
	struct device *dev;
	void __iomem *base;
	struct clk *clk;
	int irq;
	u32 qos;

	struct mutex lock;			/* regions, power count */
	spinlock_t pt_lock;			/* page tables, registers */
	struct list_head regions;		/* sorted by start */
	int users;
	bool on;

	u32 *l1;
	u32 **l2;				/* kernel address of each second level table */
	u32 *spare_l2[4];			/* for the fault handler */
	struct page *scratch;
	unsigned int faults;
	bool stormed;				/* the fault handler turned the interrupt off */
} mmu;

static void pt_clean(void *p, size_t len)
{
	__flush_dcache_area(p, len);
}

static u32 *l2_alloc(gfp_t gfp)
{
	/* 1 KB objects of the kmalloc-1k cache are 1 KB aligned only without debugging: ask for 2 KB and check */
	u32 *t = kzalloc(L2_ENTRIES * sizeof(u32), gfp);

	if (t && !IS_ALIGNED((unsigned long)t, L2_ENTRIES * sizeof(u32))) {
		kfree(t);
		t = (u32 *)get_zeroed_page(gfp);
	}
	if (t)
		pt_clean(t, L2_ENTRIES * sizeof(u32));
	return t;
}

static void l2_free(u32 *t)
{
	if (!t)
		return;
	if (PageSlab(virt_to_head_page(t)))
		kfree(t);
	else
		free_page((unsigned long)t);
}

static void tlb_flush(void)
{
	if (mmu.on)
		writel(0x1, mmu.base + REG_FLUSH);
}

static int tables_get(void)
{
	int i;

	if (mmu.l1)
		return 0;

	mmu.l2 = kcalloc(L1_ENTRIES, sizeof(*mmu.l2), GFP_KERNEL);
	mmu.l1 = (u32 *)__get_free_pages(GFP_KERNEL | __GFP_ZERO, L1_ORDER);
	mmu.scratch = alloc_page(GFP_KERNEL | __GFP_ZERO);
	for (i = 0; i < ARRAY_SIZE(mmu.spare_l2); i++)
		mmu.spare_l2[i] = l2_alloc(GFP_KERNEL);
	if (!mmu.l2 || !mmu.l1 || !mmu.scratch) {
		kfree(mmu.l2);
		if (mmu.l1)
			free_pages((unsigned long)mmu.l1, L1_ORDER);
		if (mmu.scratch)
			__free_page(mmu.scratch);
		for (i = 0; i < ARRAY_SIZE(mmu.spare_l2); i++) {
			l2_free(mmu.spare_l2[i]);
			mmu.spare_l2[i] = NULL;
		}
		mmu.l1 = NULL;
		mmu.l2 = NULL;
		mmu.scratch = NULL;
		return -ENOMEM;
	}
	pt_clean(mmu.l1, PAGE_SIZE << L1_ORDER);
	pt_clean(page_address(mmu.scratch), PAGE_SIZE);
	return 0;
}

/* everything goes away when the last mapping is gone and the hardware is off */
static void tables_put(void)
{
	int i;

	if (!mmu.l1 || mmu.on || !list_empty(&mmu.regions))
		return;

	for (i = 0; i < L1_ENTRIES; i++)
		l2_free(mmu.l2[i]);
	for (i = 0; i < ARRAY_SIZE(mmu.spare_l2); i++) {
		l2_free(mmu.spare_l2[i]);
		mmu.spare_l2[i] = NULL;
	}
	kfree(mmu.l2);
	free_pages((unsigned long)mmu.l1, L1_ORDER);
	__free_page(mmu.scratch);
	mmu.l1 = NULL;
	mmu.l2 = NULL;
	mmu.scratch = NULL;
}

/* second level tables for a range, allocated outside the spinlock */
static int l2_prepare(unsigned long start, size_t size)
{
	u32 i;

	for (i = l1_idx(start); i <= l1_idx(start + size - 1); i++) {
		unsigned long flags;
		u32 *t;

		if (READ_ONCE(mmu.l2[i]))
			continue;
		t = l2_alloc(GFP_KERNEL);
		if (!t)
			return -ENOMEM;
		spin_lock_irqsave(&mmu.pt_lock, flags);
		if (!mmu.l2[i]) {
			mmu.l2[i] = t;
			mmu.l1[i] = mk_l1(virt_to_phys(t));
			pt_clean(&mmu.l1[i], sizeof(u32));
			t = NULL;
		}
		spin_unlock_irqrestore(&mmu.pt_lock, flags);
		l2_free(t);
	}
	return 0;
}

static struct j3is_region *region_get(size_t size)
{
	struct j3is_region *r, *n;
	unsigned long start = IOVA_START;

	n = kzalloc(sizeof(*n), GFP_KERNEL);
	if (!n)
		return NULL;

	list_for_each_entry(r, &mmu.regions, node) {
		if (start + size + IOVA_GUARD <= r->start)
			break;
		start = ALIGN(r->start + r->size + IOVA_GUARD, IOVA_ALIGN);
	}
	if (start + size + IOVA_GUARD > IOVA_END) {
		kfree(n);
		return NULL;
	}
	n->start = start;
	n->size = size;
	list_add_tail(&n->node, &r->node);	/* before r (or at the end) */
	return n;
}

static void ptes_clean(unsigned long start, size_t size)
{
	unsigned long a = start, end = start + size;

	while (a < end) {
		unsigned long next = min(ALIGN(a + 1, SECT_SIZE), end);
		u32 *t = mmu.l2[l1_idx(a)];

		pt_clean(&t[l2_idx(a)], ((next - a) >> PAGE_SHIFT) * sizeof(u32));
		a = next;
	}
}

static struct j3is_region *map_begin(size_t size)
{
	struct j3is_region *r;

	size = PAGE_ALIGN(size);
	if (!size || tables_get())
		return NULL;
	r = region_get(size);
	if (r && l2_prepare(r->start, size)) {
		list_del(&r->node);
		kfree(r);
		r = NULL;
	}
	if (!r)
		tables_put();
	return r;
}

dma_addr_t j3is_iommu_map_sg(struct scatterlist *sgl, unsigned int nents, size_t size)
{
	struct sg_page_iter it;
	struct j3is_region *r;
	unsigned long a, end, flags;

	mutex_lock(&mmu.lock);
	r = map_begin(size);
	if (!r)
		goto fail;

	a = r->start;
	end = r->start + r->size;
	spin_lock_irqsave(&mmu.pt_lock, flags);
	for_each_sg_page(sgl, &it, nents, 0) {
		if (a >= end)
			break;
		mmu.l2[l1_idx(a)][l2_idx(a)] = mk_l2(page_to_phys(sg_page_iter_page(&it)));
		a += PAGE_SIZE;
	}
	ptes_clean(r->start, a - r->start);
	tlb_flush();
	spin_unlock_irqrestore(&mmu.pt_lock, flags);
	mutex_unlock(&mmu.lock);

	if (a < end) {
		pr_err("buffer is shorter than %zu bytes\n", size);
		j3is_iommu_unmap(r->start);
		return 0;
	}
	return r->start;
fail:
	mutex_unlock(&mmu.lock);
	pr_err("no room for %zu bytes\n", size);
	return 0;
}

dma_addr_t j3is_iommu_map_pages(struct page **pages, unsigned int npages)
{
	struct j3is_region *r;
	unsigned long a, flags;
	unsigned int i;

	mutex_lock(&mmu.lock);
	r = map_begin((size_t)npages << PAGE_SHIFT);
	if (!r) {
		mutex_unlock(&mmu.lock);
		pr_err("no room for %u pages\n", npages);
		return 0;
	}
	spin_lock_irqsave(&mmu.pt_lock, flags);
	for (i = 0, a = r->start; i < npages; i++, a += PAGE_SIZE)
		mmu.l2[l1_idx(a)][l2_idx(a)] = mk_l2(page_to_phys(pages[i]));
	ptes_clean(r->start, r->size);
	tlb_flush();
	spin_unlock_irqrestore(&mmu.pt_lock, flags);
	mutex_unlock(&mmu.lock);
	return r->start;
}

void j3is_iommu_unmap(dma_addr_t iova)
{
	struct j3is_region *r;
	unsigned long a, flags;

	if (!iova)
		return;

	mutex_lock(&mmu.lock);
	list_for_each_entry(r, &mmu.regions, node)
		if (r->start == iova)
			goto found;
	mutex_unlock(&mmu.lock);
	WARN(1, "j3is-iommu: unmap of unknown address %pad\n", &iova);
	return;
found:
	spin_lock_irqsave(&mmu.pt_lock, flags);
	for (a = r->start; a < r->start + r->size; a += PAGE_SIZE)
		mmu.l2[l1_idx(a)][l2_idx(a)] = 0;
	ptes_clean(r->start, r->size);
	tlb_flush();
	spin_unlock_irqrestore(&mmu.pt_lock, flags);
	list_del(&r->node);
	kfree(r);
	tables_put();
	mutex_unlock(&mmu.lock);
}

phys_addr_t j3is_iommu_iova_to_phys(dma_addr_t iova)
{
	phys_addr_t pa = 0;
	unsigned long flags;
	u32 e;

	if (iova >> 32)
		return 0;
	spin_lock_irqsave(&mmu.pt_lock, flags);
	if (mmu.l1 && mmu.l2[l1_idx(iova)]) {
		e = mmu.l2[l1_idx(iova)][l2_idx(iova)];
		if (e & 2)
			pa = l2_page_pa(e) | (iova & ~PAGE_MASK);
	}
	spin_unlock_irqrestore(&mmu.pt_lock, flags);
	return pa;
}

unsigned int j3is_iommu_fault_count(void)
{
	return mmu.faults;
}

void j3is_iommu_show(void)
{
	struct j3is_region *r;

	mutex_lock(&mmu.lock);
	pr_info("%s, %u faults\n", mmu.on ? "on" : "off", mmu.faults);
	list_for_each_entry(r, &mmu.regions, node)
		pr_info("  %08lx + %zx\n", r->start, r->size);
	mutex_unlock(&mmu.lock);
}

static irqreturn_t j3is_iommu_irq(int irq, void *data)
{
	u32 status, addr, info, *t;
	unsigned long flags;
	int i;

	spin_lock_irqsave(&mmu.pt_lock, flags);
	if (!mmu.on) {
		spin_unlock_irqrestore(&mmu.pt_lock, flags);
		return IRQ_NONE;
	}
	status = readl(mmu.base + REG_INT_STATUS);
	if (!status) {
		spin_unlock_irqrestore(&mmu.pt_lock, flags);
		return IRQ_NONE;
	}
	addr = readl(mmu.base + REG_FAULT_ADDR);
	info = readl(mmu.base + REG_FAULT_TRANS_INFO);
	if (mmu.faults++ < 20)
		pr_err("fault at %08x, status %08x, id %04x, %s\n", addr, status, info & 0xFFFF,
		       status & 0xFFFF ? "read" : "write");

	/* let the transaction finish on the scratch page */
	t = mmu.l2[l1_idx(addr)];
	for (i = 0; !t && i < ARRAY_SIZE(mmu.spare_l2); i++) {
		if (!mmu.spare_l2[i])
			continue;
		t = mmu.l2[l1_idx(addr)] = mmu.spare_l2[i];
		mmu.spare_l2[i] = NULL;
		mmu.l1[l1_idx(addr)] = mk_l1(virt_to_phys(t));
		pt_clean(&mmu.l1[l1_idx(addr)], sizeof(u32));
	}
	if (t && !(t[l2_idx(addr)] & 2) && mmu.faults < 4096) {
		t[l2_idx(addr)] = mk_l2(page_to_phys(mmu.scratch));
		pt_clean(&t[l2_idx(addr)], sizeof(u32));
	} else {
		/* nothing more to try: stop translating, so the interrupt cannot storm */
		pr_err("giving up, MMU blocked\n");
		mmu.stormed = true;
		disable_irq_nosync(irq);
	}
	tlb_flush();
	writel(status, mmu.base + REG_INT_CLEAR);
	spin_unlock_irqrestore(&mmu.pt_lock, flags);
	return IRQ_HANDLED;
}

static void hw_init(void)
{
	u32 cfg, nways, i;

	writel(CTRL_BLOCK, mmu.base + REG_CTRL);

	cfg = readl(mmu.base + REG_CFG) & ~CFG_MASK;
	cfg |= CFG_FLPDCACHE | CFG_ACGEN | CFG_QOS_OVERRIDE | CFG_QOS(mmu.qos);
	writel(cfg, mmu.base + REG_CFG);

	nways = readl(mmu.base + REG_CAPA_V7) & 0xFF;
	if (nways > ARRAY_SIZE(ways)) {
		cfg = readl(mmu.base + REG_PUBLIC_WAY_CFG) & ~(WAY_FETCH_MASK | WAY_PREFETCH);
		writel(cfg | WAY_FETCH_BL4, mmu.base + REG_PUBLIC_WAY_CFG);
	}
	for (i = 0; i < nways && i < ARRAY_SIZE(ways); i++) {
		cfg = readl(mmu.base + REG_PRIVATE_WAY_CFG(i));
		cfg &= ~(WAY_FETCH_MASK | WAY_DIR_MASK | WAY_TARGET_MASK | WAY_PREFETCH);
		cfg |= WAY_ID_MATCH | WAY_VALID | ways[i].attr |
		       (ways[i].write ? WAY_TARGET_WRITE : WAY_TARGET_READ);
		writel(0xFFFF0000 | ways[i].id, mmu.base + REG_PRIVATE_ID(i));
		writel(cfg, mmu.base + REG_PRIVATE_WAY_CFG(i));
	}

	writel(virt_to_phys(mmu.l1) >> PAGE_SHIFT, mmu.base + REG_PT_BASE_PPN);
	writel(0x1, mmu.base + REG_FLUSH);
	writel(CTRL_ENABLE, mmu.base + REG_CTRL);
}

int j3is_iommu_resume(void)
{
	unsigned long flags;
	u32 ctrl, base;
	int ret = 0;

	if (!mmu.base)
		return -ENODEV;

	mutex_lock(&mmu.lock);
	if (mmu.users++)
		goto out;
	/* J3 guard */
	ret = j3is_power_ok("mmu on") ? tables_get() : -EIO;
	if (!ret && mmu.clk)
		ret = clk_prepare_enable(mmu.clk);
	if (ret) {
		mmu.users--;
		goto out;
	}
	spin_lock_irqsave(&mmu.pt_lock, flags);
	mmu.faults = 0;
	hw_init();
	ctrl = readl(mmu.base + REG_CTRL);
	base = readl(mmu.base + REG_PT_BASE_PPN);
	mmu.on = (ctrl & CTRL_BLOCK) == CTRL_ENABLE && base == (u32)(virt_to_phys(mmu.l1) >> PAGE_SHIFT);
	if (!mmu.on)
		writel(CTRL_BLOCK, mmu.base + REG_CTRL);
	spin_unlock_irqrestore(&mmu.pt_lock, flags);
	if (!mmu.on) {
		pr_err("does not take its settings: control %x, table %x\n", ctrl, base);
		if (mmu.clk)
			clk_disable_unprepare(mmu.clk);
		tables_put();
		mmu.users--;
		ret = -EIO;
		goto out;
	}
	enable_irq(mmu.irq);
	pr_info("on: version %x, %u private ways\n", readl(mmu.base + REG_VERSION) >> 17,
		readl(mmu.base + REG_CAPA_V7) & 0xFF);
out:
	mutex_unlock(&mmu.lock);
	return ret;
}

void j3is_iommu_suspend(void)
{
	unsigned long flags;

	mutex_lock(&mmu.lock);
	if (WARN_ON(!mmu.users) || --mmu.users)
		goto out;
	disable_irq(mmu.irq);
	if (mmu.stormed) {
		mmu.stormed = false;
		enable_irq(mmu.irq);		/* only takes back the handler's disable */
	}
	spin_lock_irqsave(&mmu.pt_lock, flags);
	/*
	 * Blocked, not CTRL_DISABLE: disabled means bypass, and a late frame of a sensor that did not stop would go to
	 * its I/O address as if it were a physical one, which is where the registers of the SoC are.
	 */
	if (j3is_power_ok("mmu off"))
		writel(CTRL_BLOCK, mmu.base + REG_CTRL);
	mmu.on = false;
	spin_unlock_irqrestore(&mmu.pt_lock, flags);
	if (mmu.clk)
		clk_disable_unprepare(mmu.clk);
	if (mmu.faults)
		pr_err("off after %u faults\n", mmu.faults);
	tables_put();
out:
	mutex_unlock(&mmu.lock);
}

bool j3is_iommu_ready(void)
{
	return mmu.base != NULL;
}

static int j3is_iommu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	void __iomem *base;
	int ret;

	base = devm_ioremap_resource(dev, res);
	if (IS_ERR(base))
		return PTR_ERR(base);
	mmu.irq = platform_get_irq(pdev, 0);
	if (mmu.irq < 0)
		return mmu.irq;
	mmu.clk = devm_clk_get(dev, "aclk");
	if (IS_ERR(mmu.clk)) {
		dev_err(dev, "no clock: %ld\n", PTR_ERR(mmu.clk));
		return PTR_ERR(mmu.clk);
	}
	mmu.qos = 15;
	of_property_read_u32(dev->of_node, "qos", &mmu.qos);

	/* stays off until the ISP power domain is on */
	irq_set_status_flags(mmu.irq, IRQ_NOAUTOEN);
	ret = devm_request_irq(dev, mmu.irq, j3is_iommu_irq, 0, dev_name(dev), &mmu);
	if (ret)
		return ret;
	mmu.dev = dev;
	mmu.base = base;
	dev_info(dev, "ISP MMU ready\n");
	return 0;
}

static const struct of_device_id j3is_iommu_match[] = {
	{ .compatible = "samsung,exynos7570-isp-sysmmu" },
	{ }
};

static struct platform_driver j3is_iommu_driver = {
	.probe = j3is_iommu_probe,
	.driver = {
		.name = "j3is-iommu",
		.of_match_table = j3is_iommu_match,
		.suppress_bind_attrs = true,
	},
};

static int __init j3is_iommu_init(void)
{
	mutex_init(&mmu.lock);
	spin_lock_init(&mmu.pt_lock);
	INIT_LIST_HEAD(&mmu.regions);
	return j3_camera_enabled ? platform_driver_register(&j3is_iommu_driver) : 0;
}
subsys_initcall(j3is_iommu_init);
