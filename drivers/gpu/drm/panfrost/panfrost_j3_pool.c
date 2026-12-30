// SPDX-License-Identifier: GPL-2.0
/*
 * J3: page pool for GPU buffers.
 *
 * The first frame of a window or animation creates several buffers of 1-6 MB
 * in the thread that draws it. Through shmem every page was cleared twice
 * (init_on_alloc and shmem), added to the page cache and LRU, and flushed from
 * the CPU caches, often with reclaim in between: about 3 ms per MB. Here a
 * thread with the lowest normal priority keeps a few MB of pages ready.
 *
 * A page is only ever handed out once: it comes cleared from the page
 * allocator and goes back there when the buffer is freed. So a buffer can never
 * show old contents of another process. If the pool is empty, pages are
 * allocated and cleared on the spot.
 */
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/gfp.h>
#include <linux/jiffies.h>
#include <linux/kthread.h>
#include <linux/list.h>
#include <linux/mm.h>
#include <linux/moduleparam.h>
#include <linux/sched.h>
#include <linux/shrinker.h>
#include <linux/spinlock.h>
#include <linux/swap.h>

#include "panfrost_device.h"
#include "panfrost_gem.h"

#define J3_POOL_MAX_MB	32
#define J3_POOL_BATCH	64

static DEFINE_SPINLOCK(j3_pool_lock);
static LIST_HEAD(j3_pool_list);
static unsigned int j3_pool_count;		/* pages in j3_pool_list */
static unsigned long j3_pool_hold;		/* no refill before (jiffies) */
static struct task_struct *j3_pool_task;
static struct device *j3_pool_dev;

static unsigned int page_pool_mb = 12;

static int page_pool_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_uint(val, kp);

	if (!ret && j3_pool_task)
		wake_up_process(j3_pool_task);
	return ret;
}

static const struct kernel_param_ops page_pool_ops = {
	.set = page_pool_set,
	.get = param_get_uint,
};
module_param_cb(page_pool_mb, &page_pool_ops, &page_pool_mb, 0644);
MODULE_PARM_DESC(page_pool_mb, "MB of cleared pages kept for GPU buffers (0 = off, pages from shmem)");

static unsigned int page_pool_hit, page_pool_miss;
module_param(page_pool_hit, uint, 0644);
module_param(page_pool_miss, uint, 0644);

bool panfrost_j3_pool_on(void)
{
	return READ_ONCE(page_pool_mb) && j3_pool_dev;
}

/* A cleared page with no dirty lines in the CPU caches */
static struct page *j3_page_alloc(gfp_t gfp)
{
	struct page *page = alloc_page(gfp | __GFP_ZERO);
	dma_addr_t addr;

	if (!page)
		return NULL;

	addr = dma_map_page(j3_pool_dev, page, 0, PAGE_SIZE, DMA_BIDIRECTIONAL);
	if (dma_mapping_error(j3_pool_dev, addr)) {
		__free_page(page);
		return NULL;
	}
	dma_unmap_page_attrs(j3_pool_dev, addr, PAGE_SIZE, DMA_BIDIRECTIONAL,
			     DMA_ATTR_SKIP_CPU_SYNC);
	return page;
}

/* Take up to @max (<= J3_POOL_BATCH) pages out of the pool */
static unsigned int j3_pool_take(struct page **pages, unsigned int max)
{
	unsigned int n = 0;

	spin_lock(&j3_pool_lock);
	while (n < max && !list_empty(&j3_pool_list)) {
		struct page *page = list_first_entry(&j3_pool_list,
						     struct page, lru);

		list_del_init(&page->lru);
		pages[n++] = page;
	}
	j3_pool_count -= n;
	spin_unlock(&j3_pool_lock);

	return n;
}

struct page **panfrost_j3_get_pages(struct drm_gem_object *obj)
{
	unsigned int npages = obj->size >> PAGE_SHIFT, i = 0, n;
	struct page **pages;

	pages = kvmalloc_array(npages, sizeof(struct page *), GFP_KERNEL);
	if (!pages)
		return ERR_PTR(-ENOMEM);

	do {
		n = j3_pool_take(pages + i, min_t(unsigned int, npages - i,
						  J3_POOL_BATCH));
		i += n;
	} while (n && i < npages);

	page_pool_hit += i;
	page_pool_miss += npages - i;

	/* The same flags as the shmem mapping of drm_gem_shmem_create() */
	for (; i < npages; i++) {
		pages[i] = j3_page_alloc(GFP_HIGHUSER | __GFP_RETRY_MAYFAIL |
					 __GFP_NOWARN);
		if (!pages[i])
			goto fail;
	}

	wake_up_process(j3_pool_task);
	return pages;

fail:
	while (i--)
		put_page(pages[i]);
	kvfree(pages);
	return ERR_PTR(-ENOMEM);
}

static unsigned int j3_pool_drop(unsigned int max)
{
	struct page *pages[16];
	unsigned int n, i, done = 0;

	while (done < max) {
		n = j3_pool_take(pages, min_t(unsigned int, max - done,
					      ARRAY_SIZE(pages)));
		if (!n)
			break;
		for (i = 0; i < n; i++)
			__free_page(pages[i]);
		done += n;
	}
	return done;
}

static int j3_pool_thread(void *unused)
{
	while (!kthread_should_stop()) {
		unsigned int want = min_t(unsigned int, READ_ONCE(page_pool_mb),
					  J3_POOL_MAX_MB) << (20 - PAGE_SHIFT);
		unsigned int have;
		struct page *page;

		set_current_state(TASK_INTERRUPTIBLE);
		if (kthread_should_stop())
			break;
		have = READ_ONCE(j3_pool_count);
		if (have == want) {
			schedule();
			continue;
		}
		if (have < want && time_before(jiffies, READ_ONCE(j3_pool_hold))) {
			schedule_timeout(HZ);
			continue;
		}
		__set_current_state(TASK_RUNNING);

		if (have > want) {
			j3_pool_drop(have - want);
			continue;
		}

		/* Never reclaim here; kswapd is woken if memory is short */
		page = j3_page_alloc((GFP_HIGHUSER & ~__GFP_DIRECT_RECLAIM) |
				     __GFP_NOWARN);
		if (!page) {
			WRITE_ONCE(j3_pool_hold, jiffies + HZ / 2);
			continue;
		}
		spin_lock(&j3_pool_lock);
		list_add_tail(&page->lru, &j3_pool_list);
		j3_pool_count++;
		spin_unlock(&j3_pool_lock);
		cond_resched();
	}
	__set_current_state(TASK_RUNNING);
	return 0;
}

/*
 * Free memory is always near the watermark on this phone, so kswapd would
 * empty the pool all the time. Give the pages back only when a process has to
 * reclaim memory itself.
 */
static unsigned long j3_pool_shrink_count(struct shrinker *s,
					  struct shrink_control *sc)
{
	return current_is_kswapd() ? 0 : READ_ONCE(j3_pool_count);
}

static unsigned long j3_pool_shrink_scan(struct shrinker *s,
					 struct shrink_control *sc)
{
	unsigned int n;

	if (current_is_kswapd())
		return SHRINK_STOP;
	WRITE_ONCE(j3_pool_hold, jiffies + 2 * HZ);
	n = j3_pool_drop(sc->nr_to_scan);
	return n ? n : SHRINK_STOP;
}

static struct shrinker j3_pool_shrinker = {
	.count_objects = j3_pool_shrink_count,
	.scan_objects = j3_pool_shrink_scan,
	.seeks = DEFAULT_SEEKS,
};

/* Every failure here only leaves the old path (shmem pages) in use */
void panfrost_j3_pool_init(struct device *dev)
{
	struct task_struct *task;

	if (register_shrinker(&j3_pool_shrinker))
		return;

	j3_pool_hold = jiffies;
	task = kthread_create(j3_pool_thread, NULL, "panfrost_pages");
	if (IS_ERR(task)) {
		unregister_shrinker(&j3_pool_shrinker);
		return;
	}
	set_user_nice(task, MAX_NICE);
	j3_pool_task = task;
	/* pairs with panfrost_j3_pool_on(): the device is set last */
	smp_store_release(&j3_pool_dev, dev);
	wake_up_process(task);
}

void panfrost_j3_pool_fini(void)
{
	if (!j3_pool_dev)
		return;
	kthread_stop(j3_pool_task);
	j3_pool_task = NULL;
	unregister_shrinker(&j3_pool_shrinker);
	j3_pool_drop(UINT_MAX);
	j3_pool_dev = NULL;
}
