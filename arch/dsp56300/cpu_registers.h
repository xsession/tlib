#pragma once

/*
 * DSP56300 register indices (must match DSP56300Registers.cs).
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */

#include "cpu-defs.h"

typedef enum {
    PC = 0,                     /* bus address (4 x WPC) */
    WPC = 1,                    /* the architectural program counter (P word address) */
    SR = 2, OMR = 3, SP = 4, SC = 5, SZ = 6, LA = 7, LC = 8, VBA = 9, EP = 10,
    X0 = 11, X1 = 12, Y0 = 13, Y1 = 14,
    A2 = 15, A1 = 16, A0 = 17, B2 = 18, B1 = 19, B0 = 20,
    R0 = 21,                    /* R0..R7 = 21..28 */
    N0 = 29,                    /* N0..N7 = 29..36 */
    M0 = 37,                    /* M0..M7 = 37..44 */
    SSH = 45, SSL = 46,         /* the top of the system stack (reading here does not pop) */
} Registers;

#define SP_REG SP
#define RA                    SSH
#define RETURN_ADDRESS_OFFSET 0
