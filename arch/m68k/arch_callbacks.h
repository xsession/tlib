#pragma once

/*
 * CPU32 callbacks into C#.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */

#include <stdint.h>

/* STOP or LPSTOP (or a double bus fault): the CPU waits for an interrupt. */
void tlib_on_cpu_halted(void);
void tlib_cpu32_stopped(int32_t lowPower);
/* The interrupt acknowledge cycle for `level`: the vector number, or -1 for the autovector. */
int32_t tlib_cpu32_acknowledge(int32_t level);
/* The RESET instruction. */
void tlib_cpu32_reset_instruction(void);
/* ColdFire: MOVEC wrote a control register (0x801 VBR, 0xC04 RAMBAR, 0xC0F MBAR ...). */
void tlib_cpu32_control_register(uint32_t reg, uint32_t value);
