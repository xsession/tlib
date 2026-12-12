#pragma once

/*
 * DSP56300 exports - called from C# via [Import].
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */

#include <stdint.h>

void tlib_clear_wfi(void);
void tlib_set_wfi(void);
/* The interrupt controller's highest pending request: vector offset from VBA (in words) and priority level 0..3,
 * or vector < 0 for none. */
void tlib_dsp563_set_irq(int32_t vector, int32_t level);
/* Reset the core's registers and start at P:pc (a word address). */
void tlib_dsp563_reset(uint32_t pc);
