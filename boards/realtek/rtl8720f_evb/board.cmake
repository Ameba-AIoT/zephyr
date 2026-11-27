# Copyright (c) 2026 Realtek Semiconductor Corp.
# SPDX-License-Identifier: Apache-2.0

dt_chosen(shelluart PROPERTY "zephyr,shell-uart")
if(shelluart)
  dt_prop(shelluart_baudrate PATH ${shelluart} PROPERTY "current-speed")
  board_runner_args(amebaflash "--baudrate=${shelluart_baudrate}")
endif()

board_runner_args(amebaflash "--image-dir=${ZEPHYR_BINARY_DIR}/../images" "--device=${CONFIG_SOC_SERIES}")
board_set_flasher_ifnset(amebaflash)
board_finalize_runner_args(amebaflash)
