#pragma once

/*
 * C2000 exports — called from C# via [Import].
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */

#include <stdint.h>

/* Bus address of the next instruction (2 x word address). */
void tlib_set_entry_point(uint32_t entry_point);
void tlib_clear_wfi(void);
void tlib_set_wfi(void);
/* Latch CPU interrupt flags: bit n-1 = INTn (1..14), bit 14 DLOGINT, bit 15 RTOSINT. */
void tlib_c2000_raise(uint32_t ifr_mask);
/* Non-maskable interrupt (XNMI / NMI watchdog). */
void tlib_c2000_nmi(void);
/* Current ST1 (EALLOW, INTM, VMAP, ...) for the peripherals. */
uint32_t tlib_c2000_get_st1(void);
