/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_SOC_REALTEK_AMEBA_AMEBASMART_MMU_REGIONS_H_
#define ZEPHYR_SOC_REALTEK_AMEBA_AMEBASMART_MMU_REGIONS_H_

#include <stddef.h>
#include <stdint.h>
#include <zephyr/devicetree.h>

/* CA32 NS DRAM: the zephyr,sram node (= TF-A NS_DRAM0), ending at 0x60800000. */
#define AMEBASMART_DRAM0_BASE  DT_REG_ADDR(DT_CHOSEN(zephyr_sram))
#define AMEBASMART_DRAM0_SIZE  DT_REG_SIZE(DT_CHOSEN(zephyr_sram))
#define AMEBASMART_DRAM_END    (AMEBASMART_DRAM0_BASE + AMEBASMART_DRAM0_SIZE)

#endif /* ZEPHYR_SOC_REALTEK_AMEBA_AMEBASMART_MMU_REGIONS_H_ */
