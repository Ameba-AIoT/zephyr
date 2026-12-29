# Copyright (c) 2026 Realtek Semiconductor Corp.
# SPDX-License-Identifier: Apache-2.0

# MCUboot runs on KM4, the application on CA32: same board target, different devicetree.
if(TARGET mcuboot)
  set(mcuboot_DTS_SOURCE ${CMAKE_CURRENT_LIST_DIR}/rtl8730e_evb_mcuboot_km4.dts
      CACHE INTERNAL "KM4 devicetree for the MCUboot image")
endif()
