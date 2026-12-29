/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* IPC channel table, read by ipc_table_init(). */
. = ALIGN(4);
__ipc_table_start__ = .;
KEEP(*(*.ipc.table.data*))
__ipc_table_end__ = .;
