#pragma once

/*
 * RL78 exports - called from C# via [Import].
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */

#include <stdint.h>

void tlib_clear_wfi(void);
void tlib_set_wfi(void);
/* The interrupt controller's highest pending, unmasked request: vector table address and priority level, or
 * vector < 0 for none. */
void tlib_rl78_set_irq(int32_t vector, int32_t level);
/* The flash mirror [lo, hi] (0, 0: none): reads there come from flash at address - 0xF0000 (+0x10000 with MAA). */
void tlib_rl78_set_mirror(uint32_t lo, uint32_t hi);
/* Reset the core's registers (the register banks, PSW 0x06, ES 0x0F) and start at `pc`. */
void tlib_rl78_reset(uint32_t pc);
