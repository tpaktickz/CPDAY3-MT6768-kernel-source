/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Minimal wakelock shim for kernels older than 4.19 that lack
 * <linux/wakelock.h>.  The AW35615 driver only needs a suspend blocker,
 * which maps 1:1 onto the generic wakeup_source API.
 */
#ifndef _AW35615_WAKELOCK_COMPAT_H_
#define _AW35615_WAKELOCK_COMPAT_H_

#include <linux/pm_wakeup.h>
#include <linux/pm_qos.h>

#define WAKE_LOCK_SUSPEND	0

struct wake_lock {
	struct wakeup_source *ws;
};

static inline void wake_lock_init(struct wake_lock *lock, int type,
				  const char *name)
{
	lock->ws = wakeup_source_register(NULL, name);
}

static inline void wake_lock(struct wake_lock *lock)
{
	if (lock->ws)
		__pm_stay_awake(lock->ws);
}

static inline void wake_unlock(struct wake_lock *lock)
{
	if (lock->ws)
		__pm_relax(lock->ws);
}

static inline void wake_lock_destroy(struct wake_lock *lock)
{
	if (lock->ws)
		wakeup_source_unregister(lock->ws);
	lock->ws = NULL;
}

/*
 * 4.14 still exposes the pm_qos_* names; newer kernels renamed them to
 * the cpu_latency_qos_* family used by the vendor driver.
 */
#define cpu_latency_qos_add_request(req, val) \
	pm_qos_add_request((req), PM_QOS_CPU_DMA_LATENCY, (val))
#define cpu_latency_qos_update_request(req, val) \
	pm_qos_update_request((req), (val))
#define cpu_latency_qos_remove_request(req) \
	pm_qos_remove_request((req))
#define cpu_latency_qos_request_active(req) \
	pm_qos_request_active((req))

#endif /* _AW35615_WAKELOCK_COMPAT_H_ */
