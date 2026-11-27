/*
 * Copyright (c) 2025 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

. = ALIGN(32);
*(.non.dram.text*)
*(.sram.only.text*)
/* Code that must not run from flash XIP, e.g. flash/clock routines and WLAN TRX hot path */
*(*.sramdram.only.text*)
*(.wlan.critical.text*)
*(.sram.only.data*)
. = ALIGN(32);
