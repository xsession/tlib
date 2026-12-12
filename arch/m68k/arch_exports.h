#pragma once

/*
 * CPU32 exports - called from C# via [Import].
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */

#include <stdint.h>

void tlib_clear_wfi(void);
void tlib_set_wfi(void);
/* The interrupt request level 0..7 (IRQ7 is edge triggered: a change to 7 requests the non-maskable interrupt). */
void tlib_cpu32_set_irq_level(int32_t level);
