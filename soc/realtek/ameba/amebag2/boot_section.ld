/*
 * Copyright (c) 2024 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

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
		*(*.sramdram.only.text*)
		*(.wlan.critical.text*)

		. = ALIGN (4);
		__ipc_table_start__ = .;
		KEEP(*(*.ipc.table.data*))
		__ipc_table_end__ = .;
	/*-----------------*/
	__image2_backtrace_end__ = .;

	. = ALIGN (32);
} GROUP_LINK_IN(ROMABLE_REGION)
__image2_entry_func_load_start__ = LOADADDR(.ram_image2.entry);

/* KM4TZ NS MSP stack region limit, required by lib_pmc.a for PMC_BK address */
PROVIDE(__km4tz_msp_ram_ns_limit__ = 0x20002400);
/* KM4TZ NS MSP stack top, the bootloader sets MSP_NS to it */
PROVIDE(__km4tz_msp_ram_ns__ = 0x20003000);
