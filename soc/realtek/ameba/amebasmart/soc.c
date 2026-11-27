/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <soc.h>
#include <ameba_soc.h>

#include <zephyr/init.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/irq.h>
#include <zephyr/drivers/interrupt_controller/gic.h>
#include <zephyr/drivers/timer/arm_arch_timer.h>
#include <zephyr/linker/linker-defs.h>
#include <cmsis_core.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/spinlock.h>

#include "mmu_regions.h"

#define VECTOR_ADDRESS ((uintptr_t)_vector_start)

/* Set runtime MMU region sizes (linker symbols cannot be used in static initialisers). */
extern char _image_ram_end[];

void soc_prep_hook(void)
{
	uintptr_t start = (uintptr_t)__image2_backtrace_start__;
	uintptr_t end = (uintptr_t)__image2_backtrace_end__;

	__ASSERT_NO_MSG((start & 0xfff) == 0);
	__ASSERT_NO_MSG(end > start);

	if ((start & 0xfff) != 0 || end <= start) {
		return;
	}

	amebasmart_mmu_set_psram_image2_size((size_t)(end - start));

	uintptr_t img_end = (uintptr_t)_image_ram_end;

	__ASSERT_NO_MSG((img_end & 0xfff) == 0);
	__ASSERT_NO_MSG(img_end < AMEBASMART_DRAM_END);

	if ((img_end & 0xfff) != 0 || img_end >= AMEBASMART_DRAM_END) {
		return;
	}

	amebasmart_mmu_set_dram_beyond_size(img_end);
}

uint64_t vGetGenericTimerFreq(void)
{
	extern unsigned int z_clock_hw_cycles_per_sec;

	return (uint64_t)z_clock_hw_cycles_per_sec;
}

/* Flash-programming IPI (SGI#2): quiesce Core1 during XIP flash erase/write.
 * Only built when the kernel runs more than one CPU; with a single CPU the
 * HAL's own interrupt lock in FLASH_Write_Lock() is enough.
 */

#if defined(CONFIG_SMP) && (CONFIG_MP_MAX_NUM_CPUS > 1)

/* SGI#2: flash IPI (SGI#0 = sched, SGI#1 = mmcfg, SGI#2 = flash). */
#define FLASH_PG_SGI 2U

static volatile uint32_t flash_pg_flag;
static struct k_spinlock flash_pg_lock;
static k_spinlock_key_t flash_pg_lock_key;

/* SGI#2 handler: spin in WFE until Core0 clears flash_pg_flag. */
static void flash_pg_ipi_handler(const void *arg)
{
	ARG_UNUSED(arg);

#if defined(CONFIG_XIP)
	/* Flush stale XIP TLB/BTAC entries (only needed when XIP remaps flash). */
	__set_TLBIALL(0);
	__set_BPIALL(0);
	barrier_dsync_fence_full();
#endif

	while (flash_pg_flag) {
		__WFE();
	}
}

/* Core1 stays isolated until soc_cpu_power_on() in z_smp_init(), i.e. after
 * POST_KERNEL flash users such as the FatFs fstab automount, and again after
 * cluster PG until CPU0 restarts it. An isolated core can neither take SGI#2
 * nor report WFE standby, so there is nothing to gate.
 */
static bool flash_pg_core_isolated(unsigned int cpu)
{
	uint32_t iso = HAL_READ32(SYSTEM_CTRL_BASE_HP, REG_HSYS_HP_ISO);

	return (HSYS_GET_ISO_HP_AP_CORE(iso) & BIT(cpu)) != 0U;
}

void vPortGateOtherCore(void)
{
	/* Acquire flash lock; key saved globally for vPortWakeOtherCore. */
	flash_pg_lock_key = k_spin_lock(&flash_pg_lock);
	CA32_TypeDef *ca32 = CA32_BASE;

#if defined(CONFIG_XIP)
	/* Flush local TLB/BTAC (only needed when XIP remapping is active). */
	__set_TLBIALL(0);
	__set_BPIALL(0);
#endif

	flash_pg_flag = 1U;
	barrier_dsync_fence_full();

	/* Send SGI#2 to the other core. */
	unsigned int this_cpu = arch_curr_cpu()->id;
	unsigned int other_cpu = (this_cpu + 1U) % arch_num_cpus();

	if (flash_pg_core_isolated(other_cpu)) {
		return;
	}

	gic_raise_sgi(FLASH_PG_SGI, 0ULL, (uint16_t)BIT(other_cpu));

	while (!(CA32_GET_STANDBYWFE(ca32->CA32_C0_CPU_STATUS) & BIT(other_cpu))) {
	}
}

void vPortWakeOtherCore(void)
{
	flash_pg_flag = 0U;
	barrier_dsync_fence_full();
	__SEV(); /* wake Core1 from WFE */
	k_spin_unlock(&flash_pg_lock, flash_pg_lock_key);
}

#else /* no other core to gate: empty stubs so the HAL section links */

void vPortGateOtherCore(void)
{
}

void vPortWakeOtherCore(void)
{
}

#endif /* CONFIG_SMP && CONFIG_MP_MAX_NUM_CPUS > 1 */

void xlat_flash_region_device(void)
{
#if defined(CONFIG_ARM_MMU) && defined(CONFIG_XIP)
	arch_mem_map((void *)0x08000000U, 0x08000000U, 0x10000000U - 0x08000000U,
		     K_MEM_CACHE_NONE | K_MEM_DIRECT_MAP);
#endif
}

void xlat_flash_region_xip(void)
{
#if defined(CONFIG_ARM_MMU) && defined(CONFIG_XIP)
	arch_mem_map((void *)0x08000000U, 0x08000000U, 0x10000000U - 0x08000000U,
		     K_MEM_CACHE_WB | K_MEM_PERM_EXEC | K_MEM_DIRECT_MAP);
#endif
}

void relocate_vector_table(void)
{
	__set_VBAR(VECTOR_ADDRESS & ~0x1f);
	__ISB();
}

/*
 * The Cortex-A/R arch layer's default sys_arch_reboot() (arch/arm/core/
 * cortex_a_r/reboot.c) is a no-op __weak stub, unlike Cortex-M's
 * NVIC_SystemReset(). Without this override sys_reboot() silently never
 * resets on CA32. System_Reset() is the same Ameba fwlib warm-reset trigger
 * common/reset_ameba_shell.c's "reboot uartburn" command already uses.
 */
void sys_arch_reboot(int type)
{
	ARG_UNUSED(type);

	System_Reset();
}

/* IPC AP interrupt bring-up must run at PRE_KERNEL_2, after the GIC driver's
 * PRE_KERNEL_1 init.  gic_dist_init() writes 0xffffffff to GICD_ICENABLERn for
 * every SPI, so a GIC enable done earlier (e.g. in soc_early_init_hook) would
 * be wiped.  ipc_table_init() only programs IPCAP_IMR (peripheral MMIO), but is
 * kept together with the IRQ wiring so the whole IPC bring-up lives in one
 * place and is ordered like the vendor SDK (connect/enable, then table init).
 */
static int soc_pre_kernel_init(void)
{
	rtk_log_mutex_init();

	ipc_table_init(IPCAP_DEV);
	IRQ_CONNECT(IPC_AP_IRQ, INT_PRI_MIDDLE, IPC_INTHandler, (uint32_t)IPCAP_DEV, 0);
	irq_enable(IPC_AP_IRQ);

#if defined(CONFIG_SMP) && (CONFIG_MP_MAX_NUM_CPUS > 1)
	IRQ_CONNECT(FLASH_PG_SGI, INT_PRI_MIDDLE, flash_pg_ipi_handler, NULL, 0);
	irq_enable(FLASH_PG_SGI);
#endif

	return 0;
}
SYS_INIT(soc_pre_kernel_init, PRE_KERNEL_2, 0);

#if CONFIG_MP_MAX_NUM_CPUS > 1
/* Pin all SPI IRQs to Core0 (SGI/PPI target bytes are read-only in GICv2). */
static int soc_pin_spi_irqs_to_core0(void)
{
	const uint32_t gic_irqs_field = sys_read32(GICD_TYPER) & 0x1f;
	const unsigned int gic_irqs = MIN((gic_irqs_field + 1) * 32U, 1020U);
	/* ITARGETSRn is byte-per-IRQ, word-accessible.  SGI/PPI target
	 * bytes (IRQ 0..31) are read-only in v2, so we start writing from
	 * SPI base (IRQ 32) — write in 32-bit words, four IRQs per word.
	 */
	const uint32_t core0_mask = BIT(0) | (BIT(0) << 8) | (BIT(0) << 16) | (BIT(0) << 24);
	for (unsigned int i = GIC_SPI_INT_BASE; i < gic_irqs; i += 4) {
		sys_write32(core0_mask, GICD_ITARGETSRn + i);
	}
	barrier_dmem_fence_full();

	return 0;
}
/* prio 1: after soc_pre_kernel_init (prio 0), before any POST_KERNEL IRQ enable. */
SYS_INIT(soc_pin_spi_irqs_to_core0, PRE_KERNEL_2, 1);
#endif /* CONFIG_MP_MAX_NUM_CPUS > 1 */

void soc_early_init_hook(void)
{
	/* Set timer frequency from live PLL. */
	extern unsigned int z_clock_hw_cycles_per_sec;

	z_clock_hw_cycles_per_sec = PLL_GetHBUSClk() / 2;

#ifdef CONFIG_REALTEK_AMEBA_OS_WRAPPER
	IPC_patch_function(rtos_critical_enter, rtos_critical_exit);
	IPC_SEMDelayStub(DelayMs);
#endif

	uint32_t flash_para_addr = HAL_READ32(SYSTEM_CTRL_BASE_LP, REG_LSYS_FLASH_PARA_ADDR);

	if (flash_para_addr == 0U) {
		return;
	}

	DCache_Invalidate(flash_para_addr, sizeof(FLASH_InitTypeDef));
	_memcpy(&flash_init_para, (const void *)flash_para_addr, sizeof(FLASH_InitTypeDef));
}

#ifdef CONFIG_SMP
/* Power on Core1; must complete before PSCI CPU_ON is invoked. */
void soc_cpu_power_on(uint32_t cpu_mpid)
{
	uint32_t val;
	CA32_TypeDef *ca32 = CA32_BASE;

	/* Already powered on? (isolation released = cores running) */
	if ((HSYS_GET_ISO_HP_AP_CORE(HAL_READ32(SYSTEM_CTRL_BASE_HP, REG_HSYS_HP_ISO)) == 0)) {
		return;
	}

	/* 1. Assert Core1 reset */
	ca32->CA32_C0_RST_CTRL &= ~(CA32_NCOREPORESET(0x2) | CA32_NCORERESET(0x2));

	/* 2. Set isolation for Core1 power domains */
	val = HAL_READ32(SYSTEM_CTRL_BASE_HP, REG_HSYS_HP_ISO);
	val |= HSYS_ISO_HP_AP_CORE(0x2);
	HAL_WRITE32(SYSTEM_CTRL_BASE_HP, REG_HSYS_HP_ISO, val);
	DelayUs(50);

	/* 3a. Power on Core1 primary power switch */
	val = HAL_READ32(SYSTEM_CTRL_BASE_HP, REG_HSYS_HP_PWC);
	val |= HSYS_PSW_HP_AP_CORE(0x3);
	HAL_WRITE32(SYSTEM_CTRL_BASE_HP, REG_HSYS_HP_PWC, val);
	DelayUs(50);

	/* 3b. Power on Core1 secondary power switch */
	val = HAL_READ32(SYSTEM_CTRL_BASE_HP, REG_HSYS_HP_PWC);
	val |= HSYS_PSW_HP_AP_CORE_2ND(0x3);
	HAL_WRITE32(SYSTEM_CTRL_BASE_HP, REG_HSYS_HP_PWC, val);
	DelayUs(500);

	/* 4. Release isolation */
	val = HAL_READ32(SYSTEM_CTRL_BASE_HP, REG_HSYS_HP_ISO);
	val &= ~HSYS_ISO_HP_AP_CORE(0x3);
	HAL_WRITE32(SYSTEM_CTRL_BASE_HP, REG_HSYS_HP_ISO, val);
	DelayUs(50);

	/* 5. De-assert Core1 resets */
	ca32->CA32_C0_RST_CTRL |= (CA32_NCOREPORESET(0x2) | CA32_NCORERESET(0x2));

	/* Wait for Core1 to reach ATF WFE hold-loop (~7 µs DRAM; 40 µs margin). */
	DelayUs(40);
}

/* Per-CPU interrupt setup on secondary cores.  PPI priorities are banked per CPU and
 * IRQ_CONNECT() only programs the boot CPU, so the tick priority is set here too.
 */
void soc_per_core_init_hook(void)
{
#if CONFIG_MP_MAX_NUM_CPUS > 1
	irq_enable(FLASH_PG_SGI);
	arm_gic_irq_set_priority(ARM_ARCH_TIMER_IRQ, ARM_ARCH_TIMER_PRIO, ARM_ARCH_TIMER_FLAGS);
#endif
#ifdef CONFIG_PM
	/*
	 * If this secondary core is warm-booting after cluster power-gating
	 * (CPU1 hotplug), longjmp back into the PM sleep path to resume its
	 * pre-sleep context instead of continuing as a fresh secondary CPU.
	 * Returns (falls through to a normal bring-up) if not a PG resume.
	 */
	extern bool amebasmart_cpu1_pg_resume_if_needed(void);

	(void)amebasmart_cpu1_pg_resume_if_needed();
#endif
}
#endif /* CONFIG_SMP */
