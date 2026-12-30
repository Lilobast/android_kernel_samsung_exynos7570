/* Android wake_lock API on top of wakeup sources (the 4.19 tree has none). */
#ifndef J3_WAKELOCK_H
#define J3_WAKELOCK_H
#include <linux/ktime.h>
#include <linux/device.h>
#include <linux/pm_wakeup.h>
enum { WAKE_LOCK_SUSPEND };
struct wake_lock { struct wakeup_source ws; };
static inline void wake_lock_init(struct wake_lock *l, int type, const char *name) { wakeup_source_init(&l->ws, name); }
static inline void wake_lock_destroy(struct wake_lock *l) { wakeup_source_trash(&l->ws); }
static inline void wake_lock(struct wake_lock *l) { __pm_stay_awake(&l->ws); }
static inline void wake_lock_timeout(struct wake_lock *l, long t) { __pm_wakeup_event(&l->ws, jiffies_to_msecs(t)); }
static inline void wake_unlock(struct wake_lock *l) { __pm_relax(&l->ws); }
static inline int wake_lock_active(struct wake_lock *l) { return l->ws.active; }
#endif
