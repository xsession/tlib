#pragma once

/*
 * CPU32 register indices (must match CPU32Registers.cs): the GDB m68k order (d0-d7, a0-a7, ps, pc), then the
 * supervisor registers.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */

#include "cpu-defs.h"

typedef enum {
    D0 = 0,                     /* D0..D7 = 0..7 */
    A0 = 8,                     /* A0..A7 = 8..15; A7 is the active stack pointer */
    SR = 16,
    PC = 17,
    USP = 18,
    SSP = 19,
    VBR = 20,
    SFC = 21,
    DFC = 22,
} Registers;

#define SP_REG 15
#define RA                    0
#define RETURN_ADDRESS_OFFSET 0
