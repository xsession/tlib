#pragma once

/*
 * RL78 callbacks into C#.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */

#include <stdint.h>

/* HALT or STOP executed (stop: 1): the CPU waits for an interrupt request. */
void tlib_on_cpu_halted(void);
void tlib_rl78_standby(int32_t stop);
/* The CPU took the interrupt whose vector table address is `vector`: the controller clears its request flag. */
void tlib_rl78_acknowledge(int32_t vector);
