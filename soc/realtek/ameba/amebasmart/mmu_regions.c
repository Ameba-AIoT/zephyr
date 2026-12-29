/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/arch/arm/mmu/arm_mmu.h>
#include <zephyr/linker/linker-defs.h>
#include <zephyr/sys/util.h>
#include <zephyr/toolchain.h>

#include "mmu_regions.h"

/* Sizes from soc_symbols.ld: with XIP, arch_data_copy() would undo a runtime patch. */
extern char __amebasmart_dram_beyond_size[];
#ifdef CONFIG_XIP
extern char __amebasmart_xip_flash_hi_start[];
extern char __amebasmart_xip_flash_hi_size[];
#endif

enum amebasmart_mmu_region_idx {
	REGION_FLASH = 0,
#ifdef CONFIG_XIP
	REGION_FLASH_HIGH,
#endif
	REGION_SRAM,
	REGION_IPC_RING,
	REGION_PERIPHERAL,
	REGION_DRAM_BELOW,
	REGION_VECTOR_TABLE,
	REGION_RAMFUNC,
	REGION_DRAM_BEYOND,
	REGION_HIGH_PERIPHERAL,
	REGION_COUNT,
};

static struct arm_mmu_region amebasmart_mmu_regions[REGION_COUNT] = {
#ifndef CONFIG_XIP
	/* Flash XIP 0x08000000 (128 MB), Normal Cacheable R. */
	[REGION_FLASH] = MMU_REGION_FLAT_ENTRY(
		"flash", 0x08000000, MB(128),
		MT_NORMAL | MATTR_SHARED | MATTR_CACHE_OUTER_WB_WA |
			MATTR_CACHE_INNER_WB_WA | MPERM_R |
			MATTR_MAY_MAP_L1_SECTION),
#else
	/* Skip the XIP image MBs: a 1 MB section would replace their 4 KB L2 table. */
	[REGION_FLASH] = MMU_REGION_FLAT_ENTRY(
		"flash", 0x08000000, 0x0E000000 - 0x08000000,
		MT_NORMAL | MATTR_SHARED | MATTR_CACHE_OUTER_WB_WA |
			MATTR_CACHE_INNER_WB_WA | MPERM_R |
			MATTR_MAY_MAP_L1_SECTION),

	[REGION_FLASH_HIGH] = MMU_REGION_FLAT_ENTRY(
		"flash_high", POINTER_TO_UINT(__amebasmart_xip_flash_hi_start),
		POINTER_TO_UINT(__amebasmart_xip_flash_hi_size),
		MT_NORMAL | MATTR_SHARED | MATTR_CACHE_OUTER_WB_WA |
			MATTR_CACHE_INNER_WB_WA | MPERM_R |
			MATTR_MAY_MAP_L1_SECTION),
#endif

	/* Internal SRAM 0x20000000–0x40000000 (512 MB), Normal Cacheable RW.
	 * IPC ring (8 KB) inside this range is overridden below.
	 */
	[REGION_SRAM] = MMU_REGION_FLAT_ENTRY(
		"sram", 0x20000000, MB(512),
		MT_NORMAL | MATTR_SHARED | MATTR_CACHE_OUTER_WB_WA |
			MATTR_CACHE_INNER_WB_WA | MPERM_R | MPERM_W |
			MATTR_MAY_MAP_L1_SECTION),

	/* KM0<->CA32 IPC ring @0x2301F000 (8 KB), strongly-ordered RW. */
	[REGION_IPC_RING] = MMU_REGION_FLAT_ENTRY(
		"ipc_ring", 0x2301F000, KB(8),
		MT_STRONGLY_ORDERED | MATTR_SHARED | MPERM_R | MPERM_W),

	/* Peripheral bus 0x40000000 (512 MB): RCC, LogUART, PMC, etc. */
	[REGION_PERIPHERAL] = MMU_REGION_FLAT_ENTRY(
		"peripheral", 0x40000000, MB(512),
		MT_DEVICE | MATTR_SHARED | MPERM_R | MPERM_W |
			MATTR_MAY_MAP_L1_SECTION),

	/* 0x60000000–0x60300000 (3 MB) — KM4 DRAM + ATF secure area. */
	[REGION_DRAM_BELOW] = MMU_REGION_FLAT_ENTRY(
		"dram_below", 0x60000000, AMEBASMART_DRAM0_BASE - 0x60000000,
		MT_NORMAL | MATTR_SHARED | MATTR_CACHE_OUTER_WB_WA |
			MATTR_CACHE_INNER_WB_WA | MPERM_R | MPERM_W |
			MATTR_MAY_MAP_L1_SECTION),

#ifndef CONFIG_XIP
	/* ARMv7-A vector table page (rom_start), 4 KB, strongly-ordered R+X. */
	[REGION_VECTOR_TABLE] = MMU_REGION_FLAT_ENTRY(
		"vector_table", POINTER_TO_UINT(_vector_start), KB(4),
		MT_STRONGLY_ORDERED | MPERM_R | MPERM_X),
#else
	/* Flash page of rom_start, below __text_region_start (zephyr_code). */
	[REGION_VECTOR_TABLE] = MMU_REGION_FLAT_ENTRY(
		"vector_table", ROUND_DOWN(CONFIG_FLASH_BASE_ADDRESS, KB(4)), KB(4),
		MT_NORMAL | MATTR_SHARED | MATTR_CACHE_OUTER_WB_nWA |
			MATTR_CACHE_INNER_WB_nWA | MPERM_R | MPERM_X),
#endif

	/* .ramfunc: code that must not run from flash. */
	[REGION_RAMFUNC] = MMU_REGION_FLAT_ENTRY(
		"ramfunc", POINTER_TO_UINT(__ramfunc_start), POINTER_TO_UINT(__ramfunc_size),
		MT_NORMAL | MATTR_SHARED | MATTR_CACHE_OUTER_WB_nWA |
			MATTR_CACHE_INNER_WB_nWA | MPERM_R | MPERM_X),

	/* _image_ram_end - AMEBASMART_DRAM_END. */
	[REGION_DRAM_BEYOND] = MMU_REGION_FLAT_ENTRY(
		"dram_beyond", POINTER_TO_UINT(_image_ram_end),
		POINTER_TO_UINT(__amebasmart_dram_beyond_size),
		MT_NORMAL | MATTR_SHARED | MATTR_CACHE_OUTER_WB_WA |
			MATTR_CACHE_INNER_WB_WA | MPERM_R | MPERM_W),

	/* High device window 0x80000000 (1 GB): GIC, debug, secure mirrors. */
	[REGION_HIGH_PERIPHERAL] = MMU_REGION_FLAT_ENTRY(
		"high_peripheral", 0x80000000, GB(1),
		MT_DEVICE | MATTR_SHARED | MPERM_R | MPERM_W |
			MATTR_MAY_MAP_L1_SECTION),
};

const struct arm_mmu_config mmu_config = {
	.num_regions = ARRAY_SIZE(amebasmart_mmu_regions),
	.mmu_regions = amebasmart_mmu_regions,
};
