# Copyright (c) 2024 Realtek Semiconductor Corp.
# SPDX-License-Identifier: Apache-2.0

zephyr_include_directories(.)

zephyr_sources(ameba_irq.c)

if(CONFIG_AMEBA_SECTION_RENAME)
  include(${CMAKE_CURRENT_LIST_DIR}/section_rename.cmake)
endif()

# MCUboot does not use the table, and KEEP would hold its entries and their callbacks in RAM.
if(NOT CONFIG_MCUBOOT)
  zephyr_linker_sources(RODATA ipc_table.ld)
endif()

if(CONFIG_CPU_CORTEX_M)
zephyr_sources_ifdef(CONFIG_AMEBA_PSRAM ameba_psram.c)
# reset_ameba_shell.c registers a `reboot uartburn` SHELL command; excluded for
# KM4 MCUboot because CONFIG_SHELL is not enabled in the bootloader domain.
if(NOT CONFIG_MCUBOOT)
  zephyr_sources(reset_ameba_shell.c)
endif()

# Put the ISR stack in the boot ROM stack if it fits (secure app only).
# USERSPACE shifts the init.c section index that isr_stack_rom.ld matches.
dt_nodelabel(rom_stack NODELABEL rom_stack)
if(rom_stack AND NOT CONFIG_MCUBOOT AND NOT CONFIG_TRUSTED_EXECUTION_NONSECURE
   AND NOT CONFIG_USERSPACE)
  dt_reg_size(rom_stack_size PATH ${rom_stack})
  math(EXPR rom_stack_size "${rom_stack_size}")
  # K_KERNEL_STACK_LEN() rounds the stack up to 8 bytes
  math(EXPR isr_stack_len "(${CONFIG_ISR_STACK_SIZE} + 7) & ~7")
  if(isr_stack_len LESS_EQUAL rom_stack_size)
    zephyr_linker_sources(RAM_SECTIONS SORT_KEY 0x0 isr_stack_rom.ld)
  endif()
endif()
endif()
