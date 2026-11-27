/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* z_interrupt_stacks is the third .noinit object in kernel/init.c */
SECTION_PROLOGUE(.rom_stack_noinit,(NOLOAD),)
{
	KEEP(*libkernel.a:init.c.obj(.noinit.*init.c.2))
} GROUP_NOLOAD_LINK_IN(ROM_STACK, ROM_STACK)

ASSERT(z_interrupt_stacks == ORIGIN(ROM_STACK) &&
       ADDR(.rom_stack_noinit) + SIZEOF(.rom_stack_noinit) <=
       ORIGIN(ROM_STACK) + LENGTH(ROM_STACK),
       "z_interrupt_stacks is not in ROM_STACK")
