/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <platform_autoconf.h>

SECTION_PROLOGUE(.ram_image2.entry,,SUBALIGN(32))
{
	__image2_entry_func__ = .;
	KEEP(*(SORT(.image2.entry.data*)))
	__image2_entry_func_end__ = .;
	. = ALIGN(32);
} GROUP_DATA_LINK_IN(RAMABLE_REGION, ROMABLE_REGION)
ASSERT(__image2_entry_func__ == ORIGIN(RAM), "put the entry function at the start of RAM")

SECTION_PROLOGUE(.psram_image2.text.data,,)
{
	__image2_backtrace_start__ = .;

	. = ALIGN(4);
	__ipc_table_start__ = .;
	KEEP(*(*.ipc.table.data*))
	__ipc_table_end__ = .;

	/*-----------------*/
	__image2_backtrace_end__ = .;

	. = ALIGN(32);
} GROUP_LINK_IN(ROMABLE_REGION)
__image2_entry_func_load_start__ = LOADADDR(.ram_image2.entry);

/* Start of the KM55NS image at the top of SRAM */
__ipc_memory_start__ = 0x20080000 - CONFIG_SRAM_KM55NS_IMG2_KB * 1024;
ASSERT(ORIGIN(RAM) + LENGTH(RAM) <= __ipc_memory_start__, "KM55TZ RAM overlaps the KM55NS image")
