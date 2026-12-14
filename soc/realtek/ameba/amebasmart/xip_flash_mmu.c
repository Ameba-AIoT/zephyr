/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <ameba_soc.h>
#include <cmsis_core.h>
#include <zephyr/sys/util.h>

/* Called by the HAL FLASH_Write_Lock()/FLASH_Write_Unlock() around erase/program. */
#ifdef CONFIG_XIP
/* Patch the flash L1 sections from RAM: arch_mem_map() itself runs from flash. */
#define XLAT_FLASH_L1_FIRST (0x08000000U >> 20)
#define XLAT_FLASH_L1_COUNT ((0x10000000U - 0x08000000U) >> 20)

/* Short-descriptor section: Device (TEX=0,C=0,B=1), XN, domain 1, PL1 RO. */
#define XLAT_L1_SECT_DEVICE_RO_XN                                              \
	((0x2U) | BIT(2) | BIT(4) | (1U << 5) | (1U << 10) | BIT(15))

static uint32_t xlat_flash_saved_l1[XLAT_FLASH_L1_COUNT];

SRAMDRAM_ONLY_TEXT_SECTION
static inline volatile uint32_t *xlat_l1_table(void)
{
	return (volatile uint32_t *)(__get_TTBR0() & ~0x3FFFU);
}

SRAMDRAM_ONLY_TEXT_SECTION
static inline void xlat_flash_sync(volatile uint32_t *l1)
{
	uintptr_t start = (uintptr_t)&l1[XLAT_FLASH_L1_FIRST];
	uintptr_t end = start + XLAT_FLASH_L1_COUNT * sizeof(uint32_t);

	for (uintptr_t a = start & ~63U; a < end; a += 64U) {
		__set_DCCMVAC(a);
	}
	__DSB();
	__set_CP(15, 0, 0, 8, 3, 0); /* TLBIALLIS */
	__set_CP(15, 0, 0, 7, 1, 6); /* BPIALLIS */
	__DSB();
	__ISB();
}

SRAMDRAM_ONLY_TEXT_SECTION
void xlat_flash_region_device(void)
{
	volatile uint32_t *l1 = xlat_l1_table();

	for (uint32_t i = 0; i < XLAT_FLASH_L1_COUNT; i++) {
		uint32_t idx = XLAT_FLASH_L1_FIRST + i;

		xlat_flash_saved_l1[i] = l1[idx];
		l1[idx] = (idx << 20) | XLAT_L1_SECT_DEVICE_RO_XN;
	}
	xlat_flash_sync(l1);
}

SRAMDRAM_ONLY_TEXT_SECTION
void xlat_flash_region_xip(void)
{
	volatile uint32_t *l1 = xlat_l1_table();

	for (uint32_t i = 0; i < XLAT_FLASH_L1_COUNT; i++) {
		l1[XLAT_FLASH_L1_FIRST + i] = xlat_flash_saved_l1[i];
	}
	xlat_flash_sync(l1);
}
#else
/* Code runs from PSRAM: the flash window can stay mapped as it is. */
void xlat_flash_region_device(void)
{
}

void xlat_flash_region_xip(void)
{
}
#endif /* CONFIG_XIP */
