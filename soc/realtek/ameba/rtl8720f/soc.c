/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <soc.h>
#include <ameba_soc.h>

#include <zephyr/device.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/cache.h>

extern void z_arm_reset(void);

/* The ameba bootloader jumps to RamStartFun and, on a wake from PG, to RamWakeupFun.
 * VectorNS is read only by a TrustZone SDK bootloader, which is not used here.
 */
IMAGE2_ENTRY_SECTION
RAM_START_FUNCTION __used Img2EntryFun0 = {z_arm_reset, z_arm_reset, 0};

/* Boot ROM leaves MSPLIM set; clear it before any push. Naked: no stack yet. */
__attribute__((naked)) void soc_early_reset_hook(void)
{
	__asm__ volatile("movs r0, #0\n"
			 "msr msplim, r0\n"
			 "msr psplim, r0\n"
			 "bx lr\n");
}

void soc_early_init_hook(void)
{
	/*
	 * Cache is enabled by default at reset, disable it before
	 * sys_cache*-functions can enable them.
	 */
	Cache_Enable(DISABLE);
	sys_cache_instr_enable();
	sys_cache_data_enable();

	/* Clocks are set up by the bootloader. */
	SystemCoreClockUpdate();

	if (SYSCFG_CHIPType_Get() == CHIP_TYPE_ASIC) {
		OSC2M_Calibration(30000);
	}

	/*
	 * Start the system timer (TIM0). SYSTIMER_* comes from lib_rom.a rather
	 * than the ROM, and the flash and PMU code read it.
	 */
	SYSTIMER_Init();

#ifdef CONFIG_REALTEK_AMEBA_OS_WRAPPER
	IPC_patch_function(rtos_critical_enter, rtos_critical_exit, RTOS_CRITICAL_SEMA);
	IPC_SEMDelayStub(rtos_time_delay_ms);
#endif

	/* IPC table initialization */
	ipc_table_init(IPCAP_DEV);
	IRQ_CONNECT(IPC_KM4TZ_IRQ, INT_PRI_MIDDLE, IPC_INTHandler, (uint32_t)IPCAP_DEV, 0);
	irq_enable(IPC_KM4TZ_IRQ);

#ifdef CONFIG_AMEBA_PSRAM
	ameba_init_psram();
#endif
}
