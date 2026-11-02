/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "ameba.h"
#include "os_wrapper.h"
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(os_if_static);

/* The Zephyr port allocates mutexes, semaphores and timers from the heap and
 * keeps no static pools. Zero the counters so callers print nothing stale.
 */
void rtos_static_get_component_status(struct component_status *comp_status)
{
	LOG_WRN("%s Not Support", __func__);
	if (comp_status != NULL) {
		memset(comp_status, 0, sizeof(*comp_status));
	}
}
