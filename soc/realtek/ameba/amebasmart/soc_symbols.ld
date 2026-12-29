/*
 * Copyright (c) 2024 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* KM0_IPC_RAM in the SDK ameba_layout.ld, used by ameba_ipc_api.c. */
__km0_ipc_memory_start__ = 0x2301FD00;

/* MMU region sizes for mmu_regions.c. */
__amebasmart_dram_beyond_size = (DT_REG_ADDR(DT_CHOSEN(zephyr_sram)) +
				 DT_REG_SIZE(DT_CHOSEN(zephyr_sram))) - _image_ram_end;

#ifdef CONFIG_XIP
/* Flash above the MBs holding the XIP image. */
__amebasmart_xip_flash_hi_start = ALIGN(LOADADDR(.last_section) + SIZEOF(.last_section),
					0x100000);
__amebasmart_xip_flash_hi_size = 0x10000000 - __amebasmart_xip_flash_hi_start;
/* TF-A enters BL33 at PRELOADED_BL33_BASE = CONFIG_FLASH_BASE_ADDRESS. */
ASSERT(_vector_start == CONFIG_FLASH_BASE_ADDRESS,
       "XIP: _vector_start must be at CONFIG_FLASH_BASE_ADDRESS")
#endif
