/*
 * Copyright (c) 2024 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * KM0 IPC SRAM ring base.  Used by HAL ameba_ipc_api.c.
 * Mirrors SDK's ameba_layout.ld:73 (`__km0_ipc_memory_start__ = ORIGIN(KM0_IPC_RAM)`),
 * but Zephyr does not consume that ld file as a linker script (it is image
 * post-processing metadata only -- see merge_bin.py / image_process/context.py),
 * so the symbol must be provided here for the Zephyr link to resolve.
 * Address is fixed by silicon layout and matches ATF platform_def.h::KM0_IPC_RAM.
 */
__km0_ipc_memory_start__ = 0x2301FD00;

SECTION_PROLOGUE(.psram_image2.text.data,,)
{
	*(*.sramdram.only.data)
	/*
	 * Pad to 4 KB so the executable block below starts on a fresh MMU
	 * page.  mmu_regions.c maps __image2_backtrace_start__ ..
	 * __image2_backtrace_end__ as R+X; this alignment is what lets that
	 * 4 KB-granular L2 override sit cleanly on top of the surrounding
	 * R+W mapping.
	 */
	. = ALIGN(4096);
	__image2_backtrace_start__ = .;
	*(*.sramdram.only.text*)
	*(.wlan.critical.text*)

	/* lib_pmc.a a32_pm.o (cpu_suspend/cpu_resume/vPortBackupRegs/...) is in a
	 * .boot section; place it in this R+X, flat-mapped, DRAM-retained block
	 * (REGION_PSRAM_IMAGE2) so it executes and cpu_resume's warm-boot entry
	 * resolves to its physical link address with the MMU off.
	 */
	KEEP(*(.boot))

	. = ALIGN(4);
	__ipc_table_start__ = .;
	KEEP(*(*.ipc.table.data*))
	__ipc_table_end__ = .;
	__image2_backtrace_end__ = .;

	/* Pad to 4 KB so the next section (data/BSS) starts on a fresh page. */
	. = ALIGN(4096);
} GROUP_DATA_LINK_IN(RAMABLE_REGION, ROMABLE_REGION)

/* MMU region sizes for mmu_regions.c. */
__amebasmart_psram_image2_size = __image2_backtrace_end__ - __image2_backtrace_start__;
__amebasmart_dram_beyond_size = (DT_REG_ADDR(DT_CHOSEN(zephyr_sram)) +
				 DT_REG_SIZE(DT_CHOSEN(zephyr_sram))) - _image_ram_end;
ASSERT((__image2_backtrace_start__ & 0xfff) == 0,
       "__image2_backtrace_start__ must be 4 KB aligned")
ASSERT(__image2_backtrace_end__ > __image2_backtrace_start__,
       "__image2_backtrace_end__ must be above __image2_backtrace_start__")
ASSERT((_image_ram_end & 0xfff) == 0, "_image_ram_end must be 4 KB aligned")
ASSERT(_image_ram_end < (DT_REG_ADDR(DT_CHOSEN(zephyr_sram)) +
			 DT_REG_SIZE(DT_CHOSEN(zephyr_sram))),
       "_image_ram_end must be below the end of zephyr,sram")

#ifdef CONFIG_XIP
/* Flash above the MBs holding the XIP image. */
__amebasmart_xip_flash_hi_start = ALIGN(LOADADDR(.last_section) + SIZEOF(.last_section),
					0x100000);
__amebasmart_xip_flash_hi_size = 0x10000000 - __amebasmart_xip_flash_hi_start;
/* The BL33 objcopy (modules/trusted-firmware-a) places it at SRAM base + 4 KB. */
ASSERT(ADDR(.psram_image2.text.data) == ADDR(rom_start) + 0x1000,
       "XIP: .psram_image2.text.data must start 4 KB after rom_start")
#endif
