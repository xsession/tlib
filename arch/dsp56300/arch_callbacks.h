#pragma once

/*
 * DSP56300 callbacks into C#.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */

#include <stdint.h>

/* WAIT or STOP executed (stop: 1): the CPU waits for an interrupt request. */
void tlib_on_cpu_halted(void);
void tlib_dsp563_standby(int32_t stop);
/* The CPU took the interrupt with this vector offset: the controller clears its request. */
void tlib_dsp563_acknowledge(int32_t vector);
