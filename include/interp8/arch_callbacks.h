/* Callbacks of the interp8 cores into C#.
 * Copyright (c) 2026 embeddyn contributors; MIT License. */
#pragma once
#include <stdint.h>

void tlib_on_cpu_power_down(void);
/* The CPU entered interrupt `vector`. */
void tlib_acknowledge_interrupt(int32_t vector);
/* The core's own events (bits from 0x100 on: return from interrupt, watchdog cleared, software reset...). */
void tlib_core_event(uint32_t events);
void tlib_core_undefined(uint32_t pc, uint32_t opcode);
