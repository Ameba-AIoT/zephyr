/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Event groups with FreeRTOS semantics. k_event cannot set bits, test a
 * waiter's condition and clear bits in one step, which rtos_event_group_sync()
 * needs, so the group keeps its own bits and waiter list under a spinlock.
 *
 * Each waiter blocks on a semaphore in its own stack frame. Setting bits
 * decides every satisfied waiter's result under the lock and wakes it after
 * unlocking. A group counts the waiters still using it, so deleting it with
 * waiters pending wakes them with 0 and the last one out frees it.
 */

#include "ameba.h"
#include "os_wrapper.h"
#include <zephyr/kernel.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/dlist.h>
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(os_if_event);

struct event_group {
	struct k_spinlock lock;
	rtos_event_bits_t bits;
	sys_dlist_t waiters;
	uint32_t users; /* blocked waiters that still touch the group */
	bool deleted;
};

struct event_waiter {
	sys_dnode_t node;
	rtos_event_bits_t wait_bits;
	bool clear_on_exit;
	bool wait_all;
	bool done; /* result is final and the semaphore will be given */
	rtos_event_bits_t result;
	struct k_sem sem;
};

static bool event_bits_match(rtos_event_bits_t bits, rtos_event_bits_t wait_bits, bool wait_all)
{
	if (wait_all) {
		return (bits & wait_bits) == wait_bits;
	}
	return (bits & wait_bits) != 0;
}

static k_timeout_t event_timeout(uint32_t wait_ms)
{
	if (rtos_critical_is_in_interrupt() || rtos_get_critical_state() != 0) {
		return K_NO_WAIT;
	}
	if (wait_ms == 0xFFFFFFFFUL) {
		return K_FOREVER;
	}
	return K_MSEC(wait_ms);
}

static void event_resolve_locked(struct event_waiter *w, rtos_event_bits_t result,
				 sys_dlist_t *woken)
{
	w->result = result;
	w->done = true;
	sys_dlist_remove(&w->node);
	sys_dlist_append(woken, &w->node);
}

/* Set bits and resolve the waiters they satisfy, as xEventGroupSetBits(): all
 * waiters see the same bits, clear-on-exit bits are cleared after the walk.
 */
static void event_set_locked(struct event_group *eg, rtos_event_bits_t set, sys_dlist_t *woken)
{
	struct event_waiter *w, *next;
	rtos_event_bits_t clear = 0;

	eg->bits |= set;
	SYS_DLIST_FOR_EACH_CONTAINER_SAFE(&eg->waiters, w, next, node) {
		if (event_bits_match(eg->bits, w->wait_bits, w->wait_all)) {
			if (w->clear_on_exit) {
				clear |= w->wait_bits;
			}
			event_resolve_locked(w, eg->bits, woken);
		}
	}
	eg->bits &= ~clear;
}

/* Give each resolved waiter its semaphore. Called unlocked; the node is
 * unlinked before the give since the waiter's frame may vanish right after.
 */
static void event_wake(sys_dlist_t *woken)
{
	struct event_waiter *w;

	while ((w = SYS_DLIST_PEEK_HEAD_CONTAINER(woken, w, node)) != NULL) {
		sys_dlist_remove(&w->node);
		k_sem_give(&w->sem);
	}
}

/* Queue the caller, unlock, wake @woken, block. Returns the result decided by
 * a setter or by delete, or the current bits on timeout.
 */
static rtos_event_bits_t event_block(struct event_group *eg, k_spinlock_key_t key,
				     sys_dlist_t *woken, rtos_event_bits_t wait_bits,
				     bool clear_on_exit, bool wait_all, k_timeout_t timeout)
{
	struct event_waiter w = {
		.wait_bits = wait_bits,
		.clear_on_exit = clear_on_exit,
		.wait_all = wait_all,
	};
	rtos_event_bits_t bits;
	bool free_group;

	k_sem_init(&w.sem, 0, 1);
	sys_dlist_append(&eg->waiters, &w.node);
	eg->users++;
	k_spin_unlock(&eg->lock, key);
	event_wake(woken);

	if (k_sem_take(&w.sem, timeout) != 0) {
		key = k_spin_lock(&eg->lock);
		if (!w.done) {
			sys_dlist_remove(&w.node);
			w.result = eg->bits;
			w.done = true;
			k_spin_unlock(&eg->lock, key);
		} else {
			/* Resolved while timing out: wait for the give in flight. */
			k_spin_unlock(&eg->lock, key);
			(void)k_sem_take(&w.sem, K_FOREVER);
		}
	}
	bits = w.result;

	key = k_spin_lock(&eg->lock);
	eg->users--;
	free_group = eg->deleted && eg->users == 0;
	k_spin_unlock(&eg->lock, key);
	if (free_group) {
		k_free(eg);
	}

	return bits;
}

rtos_event_group_t rtos_event_group_create(void)
{
#if (CONFIG_HEAP_MEM_POOL_SIZE > 0)
	struct event_group *eg = k_calloc(1, sizeof(*eg));

	if (eg != NULL) {
		sys_dlist_init(&eg->waiters);
	}
	return (rtos_event_group_t)eg;
#else
	LOG_ERR("%s <<< k_malloc not support. >>>", __func__);
	return NULL;
#endif
}

void rtos_event_group_delete(rtos_event_group_t xEventGroup)
{
	struct event_group *eg = xEventGroup;
	struct event_waiter *w, *next;
	sys_dlist_t woken;
	k_spinlock_key_t key;
	bool free_group;

	if (eg == NULL) {
		return;
	}

	/* As vEventGroupDelete(): pending waiters return 0. */
	sys_dlist_init(&woken);
	key = k_spin_lock(&eg->lock);
	SYS_DLIST_FOR_EACH_CONTAINER_SAFE(&eg->waiters, w, next, node) {
		event_resolve_locked(w, 0, &woken);
	}
	eg->deleted = true;
	free_group = eg->users == 0;
	k_spin_unlock(&eg->lock, key);

	event_wake(&woken);
	if (free_group) {
		k_free(eg);
	}
}

rtos_event_bits_t rtos_event_group_wait_bits(rtos_event_group_t xEventGroup,
					     const rtos_event_bits_t uxBitsToWaitFor,
					     const long xClearOnExit, const long xWaitForAllBits,
					     uint32_t MsToWait)
{
	struct event_group *eg = xEventGroup;
	k_timeout_t timeout = event_timeout(MsToWait);
	sys_dlist_t woken;
	rtos_event_bits_t bits;
	k_spinlock_key_t key;

	if (eg == NULL) {
		return 0;
	}

	key = k_spin_lock(&eg->lock);
	bits = eg->bits;
	if (uxBitsToWaitFor == 0 || event_bits_match(bits, uxBitsToWaitFor, xWaitForAllBits)) {
		if (xClearOnExit) {
			eg->bits &= ~uxBitsToWaitFor;
		}
		k_spin_unlock(&eg->lock, key);
		return bits;
	}
	if (K_TIMEOUT_EQ(timeout, K_NO_WAIT)) {
		k_spin_unlock(&eg->lock, key);
		return bits;
	}

	sys_dlist_init(&woken);
	return event_block(eg, key, &woken, uxBitsToWaitFor, xClearOnExit, xWaitForAllBits,
			   timeout);
}

int rtos_event_group_clear_bits(rtos_event_group_t xEventGroup,
				const rtos_event_bits_t uxBitsToClear)
{
	struct event_group *eg = xEventGroup;
	k_spinlock_key_t key;

	if (eg == NULL) {
		return RTK_FAIL;
	}

	key = k_spin_lock(&eg->lock);
	eg->bits &= ~uxBitsToClear;
	k_spin_unlock(&eg->lock, key);
	return RTK_SUCCESS;
}

int rtos_event_group_set_bits(rtos_event_group_t xEventGroup, const rtos_event_bits_t uxBitsToSet)
{
	struct event_group *eg = xEventGroup;
	sys_dlist_t woken;
	k_spinlock_key_t key;

	if (eg == NULL) {
		return RTK_FAIL;
	}

	sys_dlist_init(&woken);
	key = k_spin_lock(&eg->lock);
	event_set_locked(eg, uxBitsToSet, &woken);
	k_spin_unlock(&eg->lock, key);
	event_wake(&woken);
	return RTK_SUCCESS;
}

rtos_event_bits_t rtos_event_group_get_bits(rtos_event_group_t xEventGroup)
{
	struct event_group *eg = xEventGroup;
	rtos_event_bits_t bits;
	k_spinlock_key_t key;

	if (eg == NULL) {
		return 0;
	}

	key = k_spin_lock(&eg->lock);
	bits = eg->bits;
	k_spin_unlock(&eg->lock, key);
	return bits;
}

/* As xEventGroupSync(): set uxBitsToSet, then wait for all of uxBitsToWaitFor
 * and clear them. The set, the check and the clear are one locked step, so the
 * last task to reach a rendezvous returns at once.
 */
rtos_event_bits_t rtos_event_group_sync(rtos_event_group_t xEventGroup,
					const rtos_event_bits_t uxBitsToSet,
					const rtos_event_bits_t uxBitsToWaitFor, uint32_t MsToWait)
{
	struct event_group *eg = xEventGroup;
	k_timeout_t timeout = event_timeout(MsToWait);
	rtos_event_bits_t bits;
	sys_dlist_t woken;
	k_spinlock_key_t key;

	if (eg == NULL) {
		return 0;
	}

	sys_dlist_init(&woken);
	key = k_spin_lock(&eg->lock);
	bits = eg->bits | uxBitsToSet;
	event_set_locked(eg, uxBitsToSet, &woken);

	if ((bits & uxBitsToWaitFor) == uxBitsToWaitFor) {
		eg->bits &= ~uxBitsToWaitFor;
	} else if (K_TIMEOUT_EQ(timeout, K_NO_WAIT)) {
		bits = eg->bits;
	} else {
		return event_block(eg, key, &woken, uxBitsToWaitFor, true, true, timeout);
	}
	k_spin_unlock(&eg->lock, key);
	event_wake(&woken);

	return bits;
}
