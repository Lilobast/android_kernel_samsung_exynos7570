// SPDX-License-Identifier: GPL-2.0
/*
 * Exynos 7570 MFC ("7J_2"): firmware runner. After the stock 3.18 s5p_mfc_hrvc_worker.c.
 *
 * This MFC has no RISC core. mfc_fw.bin is position-dependent arm64 code for 0xffffff8040000000. The host interface
 * (registers 0xF000-0xFFFF) is a RAM page that the firmware reads and writes; each host command and each hardware
 * interrupt is one call of the firmware. It returns with an answer in RISC2HOST_CMD, or with HW_START: then the
 * hardware works and raises an interrupt.
 *
 * Off by default: s5p_mfc.hrvc=1 on the command line or /sys/module/s5p_mfc/parameters/hrvc, read at the first open.
 * Nothing here runs, and no memory is taken, before a first open with the switch on.
 *
 * Every access to a hardware register goes through hrvc_sfr_*() with hrvc.powered checked, because an access while
 * the block has no power or clock hangs the bus. While a firmware call has not returned, the power stays on.
 */
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kthread.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/set_memory.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include <asm/cacheflush.h>
#include "s5p_mfc_common.h"
#include "s5p_mfc_debug.h"
#include "s5p_mfc_intr.h"
#include "s5p_mfc_opr.h"
#include "s5p_mfc_hrvc.h"

#define HRVC_FW_NAME		"mfc_fw.bin"
#define HRVC_FW_SIZE		0xd5f38			/* the J330 stock blob; anything else is refused */
#define HRVC_FW_CRC		0x900433de

#define HRVC_VA			0xffffff8040000000UL
#define HRVC_CODE_SIZE		0xd3000			/* code and constants; behind it data */
#define HRVC_DEV_CTX		0x100000		/* common context, behind the firmware's data */
#define HRVC_SIZE		0x110000
#define HRVC_SHARED_SIZE	SZ_64K

#define HRVC_COMMAND_INIT	0x8200F810
#define HRVC_COMMAND_CMD	0x8200F811

/* hardware registers */
#define SFR_RISC_ON		0x0000
#define SFR_INT_SRC		0x002c
#define SFR_INT_CLEAR		0x0030
#define SFR_MFC_RESET		0x1070
#define SFR_TIMEOUT_SIG		0x1118
#define SFR_INT_SRC_COPY	0x111c
#define SFR_BUS_RESET_CTRL	0x7110

/* shared page (0xF000-based) */
#define SHR_INSTANCE_ID		0x008
#define SHR_CTX_ADDR		0x014
#define SHR_CTX_SIZE		0x018
#define SHR_H2R_CMD		0x058
#define SHR_R2H_CMD		0x05c
#define SHR_CTX_ADDR_UPPER	0x060
#define SHR_ERROR		0x074
#define SHR_D_FORCE_PIXEL	0x0c8
#define SHR_DEC_TIMEOUT		0x03c
#define SHR_D_CPB_UPPER		0x5f4
#define SHR_D_CPB_LOWER		0x5f8
#define SHR_D_CPB_SIZE		0x5b4
#define SHR_E_STREAM_UPPER	0x9d4
#define SHR_E_STREAM_LOWER	0x9d8

#define H2R_HW_INT		32
#define R2H_HW_START		31
#define DEC_TIMEOUT		200000000		/* stock value */
#define CONCEAL_COLOR		0x8020000

typedef unsigned int (*hrvc_entry_t)(unsigned int mode, unsigned long shared, unsigned long sfr);

bool s5p_mfc_hrvc_param;
module_param_named(hrvc, s5p_mfc_hrvc_param, bool, 0644);
MODULE_PARM_DESC(hrvc, "Exynos 7570: run the codec firmware on the CPU (default off: open returns ENODEV)");

/* bit 15: parse all headers including PPS, bits 8-10: conceal with FORCE_PIXEL (both as stock) */
static unsigned int hrvc_dec_opts = 0x8400;
module_param(hrvc_dec_opts, uint, 0644);

static char *hrvc_fw = "/vendor/firmware/" HRVC_FW_NAME;
module_param(hrvc_fw, charp, 0644);
MODULE_PARM_DESC(hrvc_fw, "firmware file, if the normal firmware directories don't have it");

/* 0: stop before the firmware's INIT call, 1: INIT only, 2: up to SYS_INIT, 3: everything */
static int hrvc_stage = 3;
module_param(hrvc_stage, int, 0644);
MODULE_PARM_DESC(hrvc_stage, "bring-up: 0 power and reset only, 1 firmware INIT, 2 SYS_INIT, 3 normal");

/*
 * Seen on the phone (2026-12-25): reading BUS_RESET_CTRL before the firmware has run is a synchronous external abort.
 * Stock touches it only with a known firmware date, that is after SYS_INIT. 0: never, 1: as stock.
 */
static int hrvc_bus_ctrl = 1;
module_param(hrvc_bus_ctrl, int, 0644);

static struct {
	struct s5p_mfc_dev *dev;
	struct vm_struct *area;
	u8 *shared;
	u32 dummy;			/* target for the RISC interrupt registers that do not exist here */
	struct kthread_worker *worker;
	struct kthread_work load_work, init_work, cmd_work, int_work;
	struct completion done;		/* load and init */
	int load_ret;
	spinlock_t lock;		/* powered, running, stopping */
	bool powered;
	bool dead;			/* a firmware call never returned: stay powered, refuse everything */
	bool irq_off;
	bool fresh;			/* loaded and not started yet */
	bool fw_up;			/* SYS_INIT answered since the last power on: BUS_RESET_CTRL may be used */
	bool running;			/* a call into the firmware is active */
	bool stopping;			/* no new calls */
	bool wait_hw;			/* the firmware said HW_START (worker thread only) */
	atomic_t stray;
	unsigned long n_cmd, n_int, n_stray;
	u64 ns_max;
} hrvc;

/* ---- register access ---- */
static u32 shr_read(unsigned int off)
{
	return readl((void __iomem *)(hrvc.shared + off));
}

static void shr_write(u32 val, unsigned int off)
{
	writel(val, (void __iomem *)(hrvc.shared + off));
}

static bool hrvc_sfr_write(u32 val, unsigned int off)
{
	unsigned long flags;
	bool on;

	spin_lock_irqsave(&hrvc.lock, flags);
	on = hrvc.powered;
	if (on)
		writel(val, hrvc.dev->regs_base + off);
	spin_unlock_irqrestore(&hrvc.lock, flags);
	return on;
}

static u32 hrvc_sfr_read(unsigned int off)
{
	unsigned long flags;
	u32 val = 0;

	spin_lock_irqsave(&hrvc.lock, flags);
	if (hrvc.powered)
		val = readl(hrvc.dev->regs_base + off);
	spin_unlock_irqrestore(&hrvc.lock, flags);
	return val;
}

/* where the driver's register "reg" lives: only the 0xF000 page and the two command registers are ever used */
void __iomem *s5p_mfc_hrvc_reg(struct s5p_mfc_dev *dev, unsigned int reg)
{
	if (reg == S5P_FIMV_HOST2RISC_CMD_V6)
		return (void __iomem *)(hrvc.shared + SHR_H2R_CMD);
	if (reg == S5P_FIMV_RISC2HOST_CMD_V6)
		return (void __iomem *)(hrvc.shared + SHR_R2H_CMD);
	if (reg >= 0xf000 && reg < 0x10000)
		return (void __iomem *)(hrvc.shared + (reg - 0xf000));
	return (void __iomem *)&hrvc.dummy;
}

/* ---- firmware thread ---- */
/* false: not called, the power is off or about to go off */
static bool hrvc_call(unsigned int mode, unsigned long shared, unsigned long sfr)
{
	unsigned long flags;
	bool ok;
	u64 t;

	/* one decision under the lock: either this call counts as running, or hrvc_close_gate() came first */
	spin_lock_irqsave(&hrvc.lock, flags);
	ok = hrvc.powered && !hrvc.stopping;
	hrvc.running = ok;
	spin_unlock_irqrestore(&hrvc.lock, flags);
	if (!ok)
		return false;

	t = ktime_get_ns();
	((hrvc_entry_t)HRVC_VA)(mode, shared, sfr);
	mb();	/* the firmware has no barriers of its own */
	t = ktime_get_ns() - t;
	if (t > hrvc.ns_max)
		hrvc.ns_max = t;

	spin_lock_irqsave(&hrvc.lock, flags);
	hrvc.running = false;
	spin_unlock_irqrestore(&hrvc.lock, flags);
	return true;
}

/* true: no firmware call is active, and none can start until the next power on */
static bool hrvc_close_gate(void)
{
	unsigned long flags;
	bool idle;

	spin_lock_irqsave(&hrvc.lock, flags);
	hrvc.stopping = true;
	idle = !hrvc.running;
	spin_unlock_irqrestore(&hrvc.lock, flags);
	return idle;
}

static int hrvc_map(void)
{
	struct page **pages;
	int i, n = HRVC_SIZE >> PAGE_SHIFT;

	if (hrvc.area)
		return 0;
	pages = kcalloc(n, sizeof(*pages), GFP_KERNEL);
	if (!pages)
		return -ENOMEM;
	for (i = 0; i < n; i++) {
		pages[i] = alloc_page(GFP_KERNEL | __GFP_ZERO);
		if (!pages[i])
			goto err;
	}
	/* exactly this address or nothing (the size grows by one guard page) */
	hrvc.area = __get_vm_area(HRVC_SIZE, VM_ALLOC, HRVC_VA, HRVC_VA + HRVC_SIZE + PAGE_SIZE);
	if (!hrvc.area) {
		mfc_err("hrvc: address range %lx is in use\n", HRVC_VA);
		goto err;
	}
	if ((unsigned long)hrvc.area->addr != HRVC_VA || map_vm_area(hrvc.area, PAGE_KERNEL, pages)) {
		mfc_err("hrvc: mapping failed (%px)\n", hrvc.area->addr);
		free_vm_area(hrvc.area);
		hrvc.area = NULL;
		goto err;
	}
	hrvc.area->pages = pages;	/* kept for good */
	hrvc.area->nr_pages = n;
	return 0;
err:
	for (i = 0; i < n && pages[i]; i++)
		__free_page(pages[i]);
	kfree(pages);
	return -ENOMEM;
}

/* Runs in the thread: the file is then read with the kernel's own rights and root directory. */
static int hrvc_load(void)
{
	const struct firmware *fw = NULL;
	void *buf = NULL;
	loff_t size = 0;
	const u8 *data;
	int ret, code = HRVC_CODE_SIZE >> PAGE_SHIFT;
	u32 crc;

	ret = hrvc_map();
	if (ret)
		return ret;
	if (!request_firmware_direct(&fw, HRVC_FW_NAME, &hrvc.dev->plat_dev->dev)) {
		data = fw->data;
		size = fw->size;
	} else {
		char path[128];

		fw = NULL;
		kernel_param_lock(THIS_MODULE);
		strscpy(path, hrvc_fw, sizeof(path));
		kernel_param_unlock(THIS_MODULE);
		ret = kernel_read_file_from_path(strim(path), &buf, &size, SZ_2M, READING_FIRMWARE);
		if (ret < 0) {
			mfc_err("hrvc: no firmware file %s (%d)\n", path, ret);
			return ret;
		}
		data = buf;
	}
	crc = size == HRVC_FW_SIZE ? crc32_le(~0, data, size) ^ ~0 : 0;
	if (crc != HRVC_FW_CRC) {
		mfc_err("hrvc: unknown firmware (size %lld, crc %08x), not run\n", size, crc);
		ret = -EINVAL;
		goto out;
	}

	ret = set_memory_nx(HRVC_VA, code);
	if (!ret)
		ret = set_memory_rw(HRVC_VA, code);
	if (ret)
		goto out;
	memcpy((void *)HRVC_VA, data, size);
	memset((void *)(HRVC_VA + size), 0, HRVC_SIZE - size);
	ret = set_memory_ro(HRVC_VA, code);
	if (ret)
		goto out;
	flush_icache_range(HRVC_VA, HRVC_VA + HRVC_CODE_SIZE);
	ret = set_memory_x(HRVC_VA, code);
out:
	release_firmware(fw);
	vfree(buf);
	return ret;
}

static void hrvc_load_fn(struct kthread_work *work)
{
	hrvc.load_ret = hrvc_load();
	hrvc.fresh = !hrvc.load_ret;
	complete(&hrvc.done);
}

static void hrvc_init_fn(struct kthread_work *work)
{
	hrvc.wait_hw = false;
	hrvc.fresh = false;
	hrvc_call(HRVC_COMMAND_INIT, (unsigned long)hrvc.shared, (unsigned long)hrvc.dev->regs_base);
	complete(&hrvc.done);
}

/* the firmware answered: either the hardware runs now, or this is what an interrupt means for the driver */
static void hrvc_answer(void)
{
	struct s5p_mfc_dev *dev = hrvc.dev;
	u32 r = shr_read(SHR_R2H_CMD);

	hrvc.wait_hw = r == R2H_HW_START;
	if (hrvc.wait_hw)
		return;
	if (!r) {
		mfc_err("hrvc: the firmware gave no answer (error %u)\n", shr_read(SHR_ERROR));
		return;		/* the watchdog cleans up */
	}
	if (!dev->ctx[dev->curr_ctx] && r != S5P_MFC_R2H_CMD_SYS_INIT_RET) {
		mfc_err("hrvc: answer %u (error %u) without a context\n", r, shr_read(SHR_ERROR));
		return;
	}
	s5p_mfc_handle_irq(dev);
}

static void hrvc_cmd_fn(struct kthread_work *work)
{
	hrvc.n_cmd++;
	hrvc.wait_hw = false;
	if (hrvc_call(HRVC_COMMAND_CMD, 0, 0))
		hrvc_answer();
}

static void hrvc_int_fn(struct kthread_work *work)
{
	struct s5p_mfc_dev *dev = hrvc.dev;
	struct s5p_mfc_ctx *ctx = dev->ctx[dev->curr_ctx];

	/* a late interrupt must not overwrite the next command in the shared page */
	if (!hrvc.wait_hw || !ctx) {
		hrvc.n_stray++;
		return;
	}
	atomic_set(&hrvc.stray, 0);
	hrvc.n_int++;
	shr_write(ctx->inst_no, SHR_INSTANCE_ID);
	shr_write(H2R_HW_INT, SHR_H2R_CMD);
	if (hrvc_call(HRVC_COMMAND_CMD, 0, 0))
		hrvc_answer();
}

/* the command and its parameters are in the shared page (atomic context) */
void s5p_mfc_hrvc_run_cmd(struct s5p_mfc_dev *dev)
{
	kthread_queue_work(hrvc.worker, &hrvc.cmd_work);
}

irqreturn_t s5p_mfc_hrvc_irq(struct s5p_mfc_dev *dev)
{
	bool storm = false;
	u32 val;

	spin_lock(&hrvc.lock);
	if (!hrvc.powered) {
		spin_unlock(&hrvc.lock);
		return IRQ_NONE;
	}
	val = readl(dev->regs_base + SFR_INT_SRC);
	writel(val, dev->regs_base + SFR_INT_SRC_COPY);
	writel(val, dev->regs_base + SFR_INT_CLEAR);
	writel(0, dev->regs_base + SFR_INT_CLEAR);
	if (atomic_inc_return(&hrvc.stray) > 2000 && !hrvc.irq_off)
		storm = hrvc.irq_off = true;
	spin_unlock(&hrvc.lock);
	if (storm) {
		disable_irq_nosync(dev->irq);
		mfc_err("hrvc: interrupt storm (source %08x), interrupt switched off\n", val);
	}
	kthread_queue_work(hrvc.worker, &hrvc.int_work);
	return IRQ_HANDLED;
}

/* once a second while the hardware is busy (timer): the firmware's own polling loops give up on this signal */
void s5p_mfc_hrvc_watchdog(struct s5p_mfc_dev *dev, int cnt)
{
	if (cnt == 2 && READ_ONCE(hrvc.running) && hrvc_sfr_write(1, SFR_TIMEOUT_SIG))
		mfc_err("hrvc: firmware is late, timeout signal sent\n");
}

/* ---- life cycle, all under mfc_mutex (or the watchdog worker) ---- */
static int hrvc_wait(struct kthread_work *work, const char *what)
{
	reinit_completion(&hrvc.done);
	kthread_queue_work(hrvc.worker, work);
	if (wait_for_completion_timeout(&hrvc.done, msecs_to_jiffies(3000)))
		return 0;
	mfc_err("hrvc: %s did not finish\n", what);
	hrvc_sfr_write(1, SFR_TIMEOUT_SIG);
	if (wait_for_completion_timeout(&hrvc.done, msecs_to_jiffies(1000)))
		return -ETIMEDOUT;
	hrvc.dead = true;
	return -ETIMEDOUT;
}

int s5p_mfc_hrvc_prepare(struct s5p_mfc_dev *dev)
{
	int ret;

	if (hrvc.dead)
		return -EIO;
	if (!hrvc.worker) {
		struct kthread_worker *w;

		hrvc.dev = dev;
		spin_lock_init(&hrvc.lock);
		init_completion(&hrvc.done);
		kthread_init_work(&hrvc.load_work, hrvc_load_fn);
		kthread_init_work(&hrvc.init_work, hrvc_init_fn);
		kthread_init_work(&hrvc.cmd_work, hrvc_cmd_fn);
		kthread_init_work(&hrvc.int_work, hrvc_int_fn);
		if (!hrvc.shared)
			hrvc.shared = (u8 *)__get_free_pages(GFP_KERNEL | __GFP_ZERO, get_order(HRVC_SHARED_SIZE));
		if (!hrvc.shared)
			return -ENOMEM;
		w = kthread_create_worker(0, "mfc_hrvc");
		if (IS_ERR(w))
			return PTR_ERR(w);
		/* not SCHED_FIFO as in stock: a firmware loop must not take a core away from everything else */
		set_user_nice(w->task, -15);
		hrvc.worker = w;
	}
	ret = hrvc_wait(&hrvc.load_work, "loading the firmware");
	return ret ? ret : hrvc.load_ret;
}

void s5p_mfc_hrvc_powered(struct s5p_mfc_dev *dev, bool on)
{
	unsigned long flags;

	spin_lock_irqsave(&hrvc.lock, flags);
	hrvc.powered = on;
	hrvc.fw_up = false;
	if (on)
		hrvc.stopping = false;
	spin_unlock_irqrestore(&hrvc.lock, flags);
	if (on && hrvc.irq_off) {
		hrvc.irq_off = false;
		atomic_set(&hrvc.stray, 0);
		enable_irq(dev->irq);
	}
	if (!on)
		synchronize_irq(dev->irq);
}

/* let the bus master finish what it has on the bus */
static int hrvc_bus_stop(void)
{
	int i;

	/* before SYS_INIT nothing has used the bus */
	if (!hrvc.fw_up || !hrvc_bus_ctrl)
		return 0;
	pr_info("s5p-mfc hrvc: stopping the bus\n");
	hrvc_sfr_write(1, SFR_BUS_RESET_CTRL);
	for (i = 0; i < 200; i++) {
		if (hrvc_sfr_read(SFR_BUS_RESET_CTRL) & 2)
			return 0;
		usleep_range(500, 1000);
	}
	mfc_err("hrvc: the MFC bus does not stop\n");
	return -EIO;
}

/* 0: no firmware call is active and none will start, the bus is quiet, registers are locked: power may go off */
int s5p_mfc_hrvc_quiesce(struct s5p_mfc_dev *dev)
{
	int i;

	if (!hrvc.powered)
		return 0;
	if (!hrvc.dead) {
		for (i = 0; i < 300 && !hrvc_close_gate(); i++) {
			if (i == 100)
				hrvc_sfr_write(1, SFR_TIMEOUT_SIG);
			msleep(10);
		}
		if (!hrvc_close_gate())
			hrvc.dead = true;
	}
	if (hrvc.dead || hrvc_bus_stop()) {
		hrvc.dead = true;
		mfc_err("hrvc: MFC stays powered, video decoding is off until the next boot\n");
		return -EIO;
	}
	s5p_mfc_hrvc_powered(dev, false);
	kthread_flush_worker(hrvc.worker);	/* leftovers now see powered == false */
	pr_info("s5p-mfc hrvc: %lu commands, %lu interrupts, %lu stray, longest call %llu us\n",
		hrvc.n_cmd, hrvc.n_int, hrvc.n_stray, hrvc.ns_max / 1000);
	hrvc.n_cmd = hrvc.n_int = hrvc.n_stray = hrvc.ns_max = 0;
	return 0;
}

static void hrvc_reset(void)
{
	memset(hrvc.shared, 0, HRVC_SHARED_SIZE);
	hrvc.wait_hw = false;
	hrvc_sfr_write(0x1fff, SFR_MFC_RESET);
	hrvc_sfr_write(0, SFR_MFC_RESET);
	hrvc.fw_up = false;
}

void s5p_mfc_hrvc_set_ctx_addr(struct s5p_mfc_dev *dev, void *virt)
{
	shr_write(upper_32_bits((unsigned long)virt), SHR_CTX_ADDR_UPPER);
	shr_write(lower_32_bits((unsigned long)virt), SHR_CTX_ADDR);
}

/* the firmware parses headers itself: it wants the stream's kernel address too, and its real size */
void s5p_mfc_hrvc_set_stream(struct s5p_mfc_dev *dev, struct vb2_buffer *vb, bool enc)
{
	unsigned long va = vb ? (unsigned long)vb2_plane_vaddr(vb, 0) : 0;

	shr_write(upper_32_bits(va), enc ? SHR_E_STREAM_UPPER : SHR_D_CPB_UPPER);
	shr_write(lower_32_bits(va), enc ? SHR_E_STREAM_LOWER : SHR_D_CPB_LOWER);
	if (!enc) {
		if (vb)
			shr_write(vb2_plane_size(vb, 0) & ~15ul, SHR_D_CPB_SIZE);
		shr_write(DEC_TIMEOUT, SHR_DEC_TIMEOUT);
		shr_write(CONCEAL_COLOR, SHR_D_FORCE_PIXEL);
	}
}

unsigned int s5p_mfc_hrvc_dec_options(void)
{
	return hrvc_dec_opts;
}

int s5p_mfc_hrvc_init_hw(struct s5p_mfc_dev *dev)
{
	struct s5p_mfc_buf_size_v6 *buf_size = dev->variant->buf_size->priv;
	u32 ver;
	int ret;

	/* second time only: the driver's watchdog starts over after a timeout */
	if (!hrvc.fresh) {
		if (hrvc.dead)
			return -EIO;
		/* waits for a call that is still active, and gives the firmware clean data */
		ret = hrvc_wait(&hrvc.load_work, "reloading the firmware");
		if (ret || hrvc.load_ret)
			return ret ? ret : hrvc.load_ret;
	}

	hrvc_reset();
	pr_info("s5p-mfc hrvc: reset done, stage %d\n", hrvc_stage);
	if (hrvc_stage < 1)
		return -ECANCELED;

	ret = hrvc_wait(&hrvc.init_work, "firmware INIT");
	if (ret)
		return ret;
	pr_info("s5p-mfc hrvc: INIT answer %u, error %u\n", shr_read(SHR_R2H_CMD), shr_read(SHR_ERROR));
	if (hrvc_stage < 2)
		return -ECANCELED;

	s5p_mfc_clean_dev_int_flags(dev);
	s5p_mfc_hrvc_set_ctx_addr(dev, (void *)(HRVC_VA + HRVC_DEV_CTX));
	shr_write(buf_size->dev_ctx, SHR_CTX_SIZE);
	shr_write(0, SHR_R2H_CMD);
	shr_write(S5P_FIMV_H2R_CMD_SYS_INIT_V6, SHR_H2R_CMD);
	s5p_mfc_hrvc_run_cmd(dev);
	if (s5p_mfc_wait_for_done_dev(dev, S5P_MFC_R2H_CMD_SYS_INIT_RET)) {
		mfc_err("hrvc: SYS_INIT failed (answer %u, error %u)\n", shr_read(SHR_R2H_CMD), shr_read(SHR_ERROR));
		return -EIO;
	}
	dev->int_cond = 0;
	if (dev->int_err || dev->int_type != S5P_MFC_R2H_CMD_SYS_INIT_RET) {
		mfc_err("hrvc: SYS_INIT answer %d, error %d\n", dev->int_type, dev->int_err);
		return -EIO;
	}
	hrvc.fw_up = true;
	ver = shr_read(0);
	pr_info("s5p-mfc hrvc: firmware %02x-%02x-%02x (%c), MFC version %x\n", (ver >> 16) & 0xff, (ver >> 8) & 0xff,
		ver & 0xff, (ver >> 24) >= 0x20 && (ver >> 24) < 0x7f ? ver >> 24 : '?', shr_read(0x28));
	return hrvc_stage < 3 ? -ECANCELED : 0;
}

/* the last instance is gone (or the watchdog resets): the power-off path does the rest in quiesce */
void s5p_mfc_hrvc_deinit_hw(struct s5p_mfc_dev *dev)
{
}

int s5p_mfc_hrvc_sleep(struct s5p_mfc_dev *dev)
{
	return s5p_mfc_hrvc_quiesce(dev);
}

/* no wakeup command: the firmware's state is in RAM. Only the hardware needs its reset. */
int s5p_mfc_hrvc_wakeup(struct s5p_mfc_dev *dev)
{
	if (hrvc.dead)
		return -EIO;
	s5p_mfc_hrvc_powered(dev, true);
	hrvc_reset();
	hrvc_sfr_write(1, SFR_RISC_ON);
	dev->int_cond = 0;
	clear_bit(0, &dev->hw_lock);
	clear_bit(0, &dev->enter_suspend);
	s5p_mfc_hw_call(dev->mfc_ops, try_run, dev);
	return 0;
}
