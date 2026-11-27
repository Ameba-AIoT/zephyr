/*
 * Copyright (c) 2025 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* Include <soc.h> before <ameba_soc.h> to avoid redefining unlikely() macro */
#include <soc.h>
#include <ameba_soc.h>
#include <zephyr/kernel.h>

bool irq_register(IRQ_FUN IrqFun, IRQn_Type IrqNum, u32 Data, u32 Priority)
{
#ifdef CONFIG_CPU_CORTEX_M
	/* INT_PRI_LOWEST is above what Zephyr accepts and would wrap to the highest priority. */
	Priority = MIN(Priority, IRQ_PRIO_LOWEST);
#endif
	irq_connect_dynamic((unsigned int)(IrqNum), (unsigned int)(Priority),
			    (void (*)(const void *))(IrqFun), (const void *)(Data), (uint32_t)0);
	return TRUE;
}

/*
 * Zephyr defines irq_enable()/irq_disable() as macros expanding to
 * arch_irq_enable()/arch_irq_disable().  #undef them here so we can define
 * the real exported function symbols that prebuilt HAL blobs link against.
 */
#undef irq_enable
void irq_enable(IRQn_Type IrqNum)
{
	arm_irq_enable((unsigned int)(IrqNum));
}

#undef irq_disable
void irq_disable(IRQn_Type IrqNum)
{
	arm_irq_disable((unsigned int)(IrqNum));
}

bool irq_unregister(IRQn_Type IrqNum)
{
	arm_irq_disable((unsigned int)(IrqNum));
	return TRUE;
}
