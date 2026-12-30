/* SPDX-License-Identifier: GPL-2.0 */
/* 3.18 -> 4.19 kernel API differences used by the fimc-is2 port */
#ifndef J3_CAM_COMPAT_H
#define J3_CAM_COMPAT_H

#ifndef __ASSEMBLY__
#include <linux/types.h>
#include <linux/version.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/sched.h>
#include <linux/sched/types.h>
#include <linux/sched/clock.h>
#include <linux/sched/signal.h>
#include <linux/timer.h>
#include <linux/timekeeping.h>
#include <linux/ktime.h>
#include <linux/fs.h>
#include <linux/uaccess.h>
#include <linux/interrupt.h>
#include <linux/pm_qos.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <media/v4l2-subdev.h>
#include <asm/fpsimd.h>
#include <asm/neon.h>
#include <uapi/linux/media-bus-format.h>

/* kthread workers were renamed in 4.9 */
#define init_kthread_worker(w)		kthread_init_worker(w)
#define init_kthread_work(w, f)		kthread_init_work(w, f)
#define queue_kthread_work(w, k)	kthread_queue_work(w, k)
#define flush_kthread_worker(w)		kthread_flush_worker(w)
#define flush_kthread_work(k)		kthread_flush_work(k)

#ifndef IRQF_GIC_MULTI_TARGET
#define IRQF_GIC_MULTI_TARGET		0
#endif

/* media bus formats were renamed in 3.19 */
#define V4L2_MBUS_FMT_SBGGR10_1X10	MEDIA_BUS_FMT_SBGGR10_1X10
#define V4L2_MBUS_FMT_SBGGR12_1X12	MEDIA_BUS_FMT_SBGGR12_1X12
#define V4L2_MBUS_FMT_SGRBG10_1X10	MEDIA_BUS_FMT_SGRBG10_1X10
#define V4L2_MBUS_FMT_SGRBG8_1X8	MEDIA_BUS_FMT_SGRBG8_1X8
#define V4L2_MBUS_FMT_YUYV8_2X8		MEDIA_BUS_FMT_YUYV8_2X8
#define V4L2_MBUS_FMT_JPEG_1X8		MEDIA_BUS_FMT_JPEG_1X8
#define V4L2_MBUS_FMT_FIXED		MEDIA_BUS_FMT_FIXED

/* off unless the kernel command line has j3_camera=1 */
extern bool j3_camera_enabled;

/* J3 guard: see j3-cam-main.c */
extern bool j3is_keep_pd;
int j3is_power_prepare(void);
bool j3is_power_ok(const char *who);
#define j3is_step(fmt, args...)	pr_info("j3cam: " fmt "\n", ##args)

#undef module_i2c_driver
#define module_i2c_driver(drv)						\
static int __init drv##_init(void)					\
{									\
	return j3_camera_enabled ? i2c_add_driver(&(drv)) : 0;		\
}									\
device_initcall(drv##_init)

#undef module_platform_driver
#define module_platform_driver(drv)					\
static int __init drv##_init(void)					\
{									\
	return j3_camera_enabled ? platform_driver_register(&(drv)) : 0; \
}									\
device_initcall(drv##_init)

/* all lookups of this driver are for children; the original also drops a reference of the parent node */
#include <linux/of.h>
#define of_find_node_by_name(np, name)	of_get_child_by_name(np, name)

/* the s_mbus_fmt and s_parm subdev operations are gone */
static inline int j3is_s_mbus_fmt(struct v4l2_subdev *sd, struct v4l2_mbus_framefmt *fmt)
{
	struct v4l2_subdev_format format = { .which = V4L2_SUBDEV_FORMAT_ACTIVE, .format = *fmt };

	return v4l2_subdev_call(sd, pad, set_fmt, NULL, &format);
}

static inline int j3is_s_timeperframe(struct v4l2_subdev *sd, struct v4l2_fract *tpf)
{
	struct v4l2_subdev_frame_interval interval = { .interval = *tpf };

	return v4l2_subdev_call(sd, video, s_frame_interval, &interval);
}
#endif
#endif
