# Copyright (c) 2026 Realtek Semiconductor Corp.
# SPDX-License-Identifier: Apache-2.0

include_guard(GLOBAL)

# Preprocess the SDK ameba_layout.ld for this layout: the image tools take the
# first match. -dD keeps SECURE_ADDR_OFFSET, which they read.
if(CONFIG_SOC_SERIES_AMEBASMART)
  if(CONFIG_AMEBASMART_IMG2_FLASH)
    set(_ameba_layout_mode CONFIG_IMG2_FLASH)
  else()
    set(_ameba_layout_mode CONFIG_IMG2_PSRAM)
  endif()
  set(_ameba_layout_dir ${CMAKE_BINARY_DIR}/ameba_layout)
  set(AMEBA_LAYOUT_FILE ${_ameba_layout_dir}/ameba_layout.ld CACHE INTERNAL "")
  # Empty stub for the SDK menuconfig include.
  file(WRITE ${_ameba_layout_dir}/include/project_hp/platform_autoconf.h
       "/* Empty: see soc/realtek/ameba/common/ameba_layout.cmake */\n")
  execute_process(COMMAND_ERROR_IS_FATAL ANY
    COMMAND ${CMAKE_C_COMPILER} -E -P -dD -undef -nostdinc -x c
            -D${_ameba_layout_mode}=1 -I ${_ameba_layout_dir}/include
            ${ZEPHYR_HAL_REALTEK_MODULE_DIR}/ameba/amebasmart/ameba_layout.ld
            -o ${AMEBA_LAYOUT_FILE}
  )
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
               ${ZEPHYR_HAL_REALTEK_MODULE_DIR}/ameba/amebasmart/ameba_layout.ld)

  # Devicetree (Zephyr link) and this layout (image tools) must agree on the CA32 DRAM base.
  if(CONFIG_SOC_RTL8730E_CA32)
    file(STRINGS ${AMEBA_LAYOUT_FILE} _ns_dram REGEX "CA32_BL3_DRAM_NS .*ORIGIN")
    string(REGEX MATCH "0x[0-9A-Fa-f]+" _ns_dram_base "${_ns_dram}")
    math(EXPR _ns_dram_base "${_ns_dram_base}" OUTPUT_FORMAT HEXADECIMAL)
    math(EXPR _sram_base "${CONFIG_SRAM_BASE_ADDRESS}" OUTPUT_FORMAT HEXADECIMAL)
    if(NOT _ns_dram_base STREQUAL _sram_base)
      message(FATAL_ERROR "zephyr,sram base ${_sram_base} != CA32_BL3_DRAM_NS ${_ns_dram_base}")
    endif()
  endif()
else()
  set(AMEBA_LAYOUT_FILE ${ZEPHYR_HAL_REALTEK_MODULE_DIR}/ameba/${SOC_SERIES}/ameba_layout.ld
      CACHE INTERNAL "")
endif()
