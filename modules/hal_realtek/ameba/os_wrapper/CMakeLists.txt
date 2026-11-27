# Copyright (c) 2026 Realtek Semiconductor Corp.
# SPDX-License-Identifier: Apache-2.0

zephyr_library_sources(
  os_wrapper_deferred.c
  os_wrapper_memory.c
  os_wrapper_mutex.c
  os_wrapper_queue.c
  os_wrapper_semaphore.c
  os_wrapper_task.c
  os_wrapper_time.c
  os_wrapper_critical.c
  os_wrapper_static_functions.c
  os_wrapper_event_groups.c
)

# The timer thread shares priority 0 with main and needs time slicing to run.
zephyr_library_sources_ifdef(CONFIG_TIMESLICING os_wrapper_timer.c)
