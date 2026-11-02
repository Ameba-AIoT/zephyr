/*
 * Copyright (c) 2025 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <soc.h>
#include <ameba_soc.h>

#include <zephyr/device.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/cache.h>

extern void SOCPS_WakeFromPG_AP(void);
extern void z_arm_reset(void);

/* Load z_arm_reset to Img2EntryFun0 is only required by ameba bootloader.
 * In mcuboot z_arm_reset is accessed througth flash layout
 * (refer to bootloader/mcuboot/boot/zephyr/main.c)
 */
IMAGE2_ENTRY_SECTION
RAM_START_FUNCTION __used Img2EntryFun0 = {
	z_arm_reset,
#if defined(CONFIG_PM) && !defined(CONFIG_BOOTLOADER_MCUBOOT)
	/* For ameba loader wake from PG, BOOT_WakeFromPG jump to SOCPS_WakeFromPG_AP */
	SOCPS_WakeFromPG_AP,
#else
	/* For mcuboot wake from PG, BOOT_WakeFromPG jump to app's z_arm_reset */
	z_arm_reset,
#endif
	(uint32_t)RomVectorTable};

u32 SOC_OSC131_Enable(void)
{
	u32 temp;

	/*
	 * The RTC clock is already on when this image did not come up from a cold
	 * boot: a reset that leaves the always-on domain standing (the watchdog, a
	 * software reset) keeps it enabled. Everything below has been done once and
	 * must not be repeated -- but the system timer (TIM0, which SYSTIMER_TickGet()
	 * and the PM code's sleep-time recovery read) lives in the AP domain and comes
	 * out of such a reset stopped, so it does have to be started again. Left to
	 * the shortcut alone it stays at 0 for the rest of the boot, and since nothing
	 * else starts it, the kernel clock silently stops advancing across every
	 * sleep.
	 *
	 * This mirrors what the SDK does with two branches rather than one function:
	 * ameba_app_start.c starts the system timer from app_start() when OSC131 is
	 * already up (RTC_BIT_FIRST_PON set), and from the RTC_DET_IRQ handler
	 * rtc_irq_init() on a cold boot, where it is not.
	 */
	if (RCC_PeriphClockEnableChk(APBPeriph_RTC_CLOCK)) {
		SDM32K_Enable();
		SYSTIMER_Init();
		return 0;
	}

	while (0 == RTC_GetDetintr()) {
	}
	RTC_ClearDetINT();

	SDM32K_Enable(); /* SDK32 shall enable after RTC_DET_IRQ irq, which means osc131 is ready */
	SYSTIMER_Init(); /* 0.2ms */
	RCC_PeriphClockCmd(APBPeriph_NULL, APBPeriph_RTC_CLOCK, ENABLE);

	temp = Get_OSC131_STATE();
	if ((temp & RTC_BIT_FIRST_PON) == 0) {
		/*set first_pon to 1, this indicate RTC first pon state*/
		Set_OSC131_STATE(temp | RTC_BIT_FIRST_PON);

		/*before 131k calibratopn, cke_rtc should be enabled*/
		if (SYSCFG_CHIPType_Get() == CHIP_TYPE_ASIC_POSTSIM) {
			OSC131K_Calibration(30000); /* PPM=30000=3% */ /* 7.5ms */
		}
	}

	RTC_ClkSource_Select(SDM32K);

	return 0;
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
	memset((void *)__rom_bss_start_ns__, 0, (__rom_bss_end_ns__ - __rom_bss_start_ns__));

#ifdef CONFIG_BOOTLOADER_MCUBOOT
	/* Copy Img2EntryFun0 from flash to ram when using mcuboot. */
	extern u8 __image2_entry_func_end__[];
	extern u8 __image2_entry_func_load_start__[];

	memcpy(&__image2_entry_func__, &__image2_entry_func_load_start__,
	       __image2_entry_func_end__ - __image2_entry_func__);
#endif

	RBSS_UDELAY_DIV = 5;

	XTAL_INIT();

	if ((EFUSE_GetChipVersion()) >= SYSCFG_CUT_VERSION_B) {
		if (SYSCFG_CHIPType_Get() == CHIP_TYPE_ASIC_POSTSIM) {
			OSC4M_Init();
			OSC4M_Calibration(30000);
		}
	} else {
		assert_param(FALSE);
	}

	SOC_OSC131_Enable();

#ifdef CONFIG_REALTEK_AMEBA_OS_WRAPPER
	IPC_patch_function(rtos_critical_enter, rtos_critical_exit);
	IPC_SEMDelayStub(rtos_time_delay_ms);
#endif

	/* IPC table initialization */
	ipc_table_init(IPCAP_DEV);
	IRQ_CONNECT(IPC_CPU0_IRQ, INT_PRI_MIDDLE, IPC_INTHandler, (uint32_t)IPCAP_DEV, 0);
	irq_enable(IPC_CPU0_IRQ);

#ifdef CONFIG_AMEBA_PSRAM
	ameba_init_psram();
#endif

#ifdef CONFIG_PM
	/* PMC init */
	SOCPS_SleepInit();
	pmu_init_wakeup_timer();
	pmu_set_sleep_type(SLEEP_PG);

	/* Clear SENONPEND bit otherwise WFE would be wake up by pending interrupts.
	 * The AP is designed to be wake up by sev from NP
	 */
	SCB->SCR &= ~SCB_SCR_SEVONPEND_Msk;

	/* In zephyr, whether enter sleep is decided by policy like power-state, custom policy
	 * instead of user api control, so keep OS lock released and no need to acuqire it again.
	 */
	pmu_release_wakelock(PMU_OS);
#endif
}
