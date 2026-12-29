/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* Entries checked by TF-A: __start, and cpu_resume in lib_pmc.a. */
KEEP(*(.text._reset_section))
KEEP(*(.boot))
