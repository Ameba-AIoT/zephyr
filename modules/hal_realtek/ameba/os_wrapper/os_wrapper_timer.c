/*
 * Copyright (c) 2024 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "ameba.h"
#include "os_wrapper.h"
#include <zephyr/kernel.h>
#include <zephyr/sys/dlist.h>
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(os_if_timer);

/*
 * A timer service thread: one thread owns every timer, API calls only post commands to it, and
 * callbacks run in it one at a time and may block.
 */

/* Same as main: time slicing keeps main from starving the daemon. */
#define TIMER_THREAD_PRIO 0

struct timer {
	sys_dnode_t active_node; /* on active_list, sorted by expiry */
	sys_dnode_t live_node;   /* on live_list from create to delete */
	k_ticks_t expiry;
	k_ticks_t period;
	uint32_t timer_id;
	void (*user_cb)(void *p);
	uint8_t reload;
	atomic_t active;
};

enum cmd_op {
	CMD_START,
	CMD_STOP,
	CMD_CHANGE_PERIOD,
	CMD_DELETE,
	CMD_PEND,
};

struct cmd {
	uint8_t op;
	union {
		struct {
			struct timer *timer;
			k_ticks_t value; /* START: when it was called, CHANGE_PERIOD: new period */
		};
		struct {
			void (*func)(void *p1, uint32_t p2);
			void *p1;
			uint32_t p2;
		};
	};
};

static void timer_daemon(void *p1, void *p2, void *p3);

K_MSGQ_DEFINE(cmd_q, sizeof(struct cmd), CONFIG_REALTEK_AMEBA_OS_WRAPPER_TIMER_QUEUE_LEN, 8);
K_THREAD_DEFINE(rtos_timer_tid, CONFIG_REALTEK_AMEBA_OS_WRAPPER_TIMER_STACK_SIZE, timer_daemon,
		NULL, NULL, NULL, TIMER_THREAD_PRIO, 0, 0);

/* Nobody takes commands off the queue before the daemon runs, so a caller must not wait for it. */
static atomic_t daemon_up;

/* Only the daemon touches active_list. */
static sys_dlist_t active_list = SYS_DLIST_STATIC_INIT(&active_list);

/*
 * A command can still reach the daemon after the DELETE of its timer, and would then work on
 * freed memory. Such a command is dropped.
 */
static sys_dlist_t live_list = SYS_DLIST_STATIC_INIT(&live_list);
static struct k_spinlock live_lock;

static bool timer_is_live(const struct timer *w)
{
	struct timer *pos;
	bool found = false;

	K_SPINLOCK(&live_lock) {
		SYS_DLIST_FOR_EACH_CONTAINER(&live_list, pos, live_node) {
			if (pos == w) {
				found = true;
				break;
			}
		}
	}
	return found;
}

static inline k_ticks_t ms_to_ticks(uint32_t ms)
{
	return k_ms_to_ticks_ceil64(ms);
}

static void active_insert(struct timer *w, k_ticks_t expiry)
{
	struct timer *pos;

	w->expiry = expiry;
	SYS_DLIST_FOR_EACH_CONTAINER(&active_list, pos, active_node) {
		if (pos->expiry > expiry) {
			sys_dlist_insert(&pos->active_node, &w->active_node);
			return;
		}
	}
	sys_dlist_append(&active_list, &w->active_node);
}

static void active_remove(struct timer *w)
{
	if (sys_dnode_is_linked(&w->active_node)) {
		sys_dlist_remove(&w->active_node);
	}
}

/* A reload timer is queued again before its callback runs. */
static void process_expired(struct timer *w)
{
	active_remove(w);
	if (w->reload && w->period != 0) {
		active_insert(w, w->expiry + w->period);
	} else {
		atomic_clear(&w->active);
	}
	w->user_cb(w);
}

/*
 * A command applied by the daemon from inside a callback must not run another callback at once,
 * or a zero period would recurse: process_now is false then, and the main loop picks the timer up.
 */
static void apply_cmd(const struct cmd *cmd, bool process_now)
{
	struct timer *w;

	if (cmd->op == CMD_PEND) {
		cmd->func(cmd->p1, cmd->p2);
		return;
	}

	w = cmd->timer;
	if (!timer_is_live(w)) {
		LOG_ERR_RATELIMIT("cmd %u for deleted timer %p dropped", cmd->op, (void *)w);
		return;
	}

	active_remove(w);
	switch (cmd->op) {
	case CMD_START:
		atomic_set(&w->active, 1);
		active_insert(w, cmd->value + w->period);
		if (process_now && w->expiry <= k_uptime_ticks()) {
			process_expired(w);
		}
		break;
	case CMD_STOP:
		atomic_clear(&w->active);
		break;
	case CMD_CHANGE_PERIOD:
		atomic_set(&w->active, 1);
		w->period = cmd->value;
		active_insert(w, k_uptime_ticks() + w->period);
		if (process_now && w->period == 0) {
			process_expired(w);
		}
		break;
	case CMD_DELETE:
		K_SPINLOCK(&live_lock) {
			sys_dlist_remove(&w->live_node);
		}
		k_free(w);
		break;
	default:
		break;
	}
}

static void timer_daemon(void *p1, void *p2, void *p3)
{
	struct cmd cmd;
	struct timer *head;
	k_timeout_t wait;
	k_ticks_t now;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	atomic_set(&daemon_up, 1);

	/* One expired timer or a command, then the whole command queue. */
	for (;;) {
		head = SYS_DLIST_PEEK_HEAD_CONTAINER(&active_list, head, active_node);
		now = k_uptime_ticks();
		if (head != NULL && head->expiry <= now) {
			process_expired(head);
		} else {
			wait = (head != NULL) ? K_TIMEOUT_ABS_TICKS(head->expiry) : K_FOREVER;
			if (k_msgq_get(&cmd_q, &cmd, wait) == 0) {
				apply_cmd(&cmd, true);
			}
		}

		while (k_msgq_get(&cmd_q, &cmd, K_NO_WAIT) == 0) {
			apply_cmd(&cmd, true);
		}
	}
}

/*
 * Wait for room only if the caller may sleep and is not the daemon, which would wait for itself.
 * STOP and CHANGE_PERIOD from the daemon itself are applied at once.
 */
static int post_cmd(const struct cmd *cmd, uint32_t wait_ms)
{
	k_timeout_t timeout = K_NO_WAIT;

	if (!k_is_pre_kernel() && k_current_get() == rtos_timer_tid) {
		if (cmd->op == CMD_STOP || cmd->op == CMD_CHANGE_PERIOD) {
			apply_cmd(cmd, false);
			return RTK_SUCCESS;
		}
	} else if (atomic_get(&daemon_up) && !rtos_critical_is_in_interrupt() &&
		   rtos_get_critical_state() == 0 && rtos_sched_get_state() == RTOS_SCHED_RUNNING) {
		timeout = (wait_ms == RTOS_TIMER_MAX_DELAY) ? K_FOREVER : K_MSEC(wait_ms);
	}

	if (k_msgq_put(&cmd_q, cmd, timeout) != 0) {
		LOG_ERR_RATELIMIT("timer command queue full (cmd %u)", cmd->op);
		return RTK_FAIL;
	}
	return RTK_SUCCESS;
}

static int post_timer_cmd(rtos_timer_t p_handle, uint8_t op, k_ticks_t value, uint32_t wait_ms)
{
	struct cmd cmd = {.op = op, .timer = p_handle, .value = value};

	if (p_handle == NULL) {
		return RTK_FAIL;
	}
	return post_cmd(&cmd, wait_ms);
}

int rtos_timer_create(rtos_timer_t *pp_handle, const char *p_timer_name, uint32_t timer_id,
		      uint32_t interval_ms, uint8_t reload, void (*p_timer_callback)(void *))
{
	struct timer *t;

	ARG_UNUSED(p_timer_name);
	if (pp_handle == NULL || p_timer_callback == NULL) {
		return RTK_FAIL;
	}

#if (CONFIG_HEAP_MEM_POOL_SIZE > 0)
	t = k_calloc(1, sizeof(*t));
	if (t == NULL) {
		return RTK_FAIL;
	}
#else
	LOG_ERR("%s <<< k_malloc not support. >>>", __func__);
	return RTK_FAIL;
#endif

	sys_dnode_init(&t->active_node);
	t->period = ms_to_ticks(interval_ms);
	t->timer_id = timer_id;
	t->reload = reload;
	t->user_cb = p_timer_callback;

	K_SPINLOCK(&live_lock) {
		sys_dlist_append(&live_list, &t->live_node);
	}

	*pp_handle = t;
	return RTK_SUCCESS;
}

int rtos_timer_create_static(rtos_timer_t *pp_handle, const char *p_timer_name, uint32_t timer_id,
			     uint32_t interval_ms, uint8_t reload, void (*p_timer_callback)(void *))
{
	return rtos_timer_create(pp_handle, p_timer_name, timer_id, interval_ms, reload,
				 p_timer_callback);
}

int rtos_timer_delete(rtos_timer_t p_handle, uint32_t wait_ms)
{
	return post_timer_cmd(p_handle, CMD_DELETE, 0, wait_ms);
}

int rtos_timer_delete_static(rtos_timer_t p_handle, uint32_t wait_ms)
{
	return rtos_timer_delete(p_handle, wait_ms);
}

int rtos_timer_start(rtos_timer_t p_handle, uint32_t wait_ms)
{
	return post_timer_cmd(p_handle, CMD_START, k_uptime_ticks(), wait_ms);
}

int rtos_timer_stop(rtos_timer_t p_handle, uint32_t wait_ms)
{
	return post_timer_cmd(p_handle, CMD_STOP, 0, wait_ms);
}

int rtos_timer_change_period(rtos_timer_t p_handle, uint32_t interval_ms, uint32_t wait_ms)
{
	return post_timer_cmd(p_handle, CMD_CHANGE_PERIOD, ms_to_ticks(interval_ms), wait_ms);
}

uint32_t rtos_timer_is_timer_active(rtos_timer_t p_handle)
{
	struct timer *t = p_handle;

	if (p_handle == NULL) {
		return 0;
	}

	return atomic_get(&t->active) ? TRUE : FALSE;
}

uint32_t rtos_timer_get_id(rtos_timer_t p_handle)
{
	struct timer *t = p_handle;

	if (p_handle == NULL) {
		return 0;
	}

	return t->timer_id;
}

_WEAK void init_timer_wrapper(void)
{
	LOG_ERR("%s Not Support", __func__);
}

int rtos_timer_pend_function_call(void (*p_func)(void *, uint32_t), void *pv_p1, uint32_t ul_p2,
				  uint32_t wait_ms)
{
	struct cmd cmd = {.op = CMD_PEND, .func = p_func, .p1 = pv_p1, .p2 = ul_p2};

	if (p_func == NULL) {
		return RTK_FAIL;
	}
	return post_cmd(&cmd, wait_ms);
}
