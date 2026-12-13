#pragma once

/*
 * C2000 callbacks into C#.
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */

#include <stdint.h>

/* IDLE executed: the CPU waits for an enabled interrupt (the low-power mode is LPMCR0's). */
void tlib_on_cpu_halted(void);
void tlib_on_cpu_power_down(void);
/* The CPU left IDLE. */
void tlib_c2000_wake(void);
/* Interrupt acknowledge: vector address for vector `vec` (1..14 INT1..INT14, 18 NMI, 19
 * ILLEGAL, ...), from the PIE when enabled; < 0: use the CPU vector table in memory. */
int32_t tlib_c2000_vector(int32_t vec);
/* ESTOP0 (0) / ESTOP1 (1): emulation stop (a no-op without a debugger). */
void tlib_c2000_estop(int32_t which);
/* IACK #value (starts CLA tasks when MCTL.IACKE is set). */
void tlib_c2000_iack(int32_t value);
/* RESET instruction (not used on the F2806x). */
void tlib_c2000_reset_request(void);
