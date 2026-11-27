#pragma once

/*
 * AVR register indices (must match AVRRegisters.cs).
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */

#include "cpu-defs.h"

typedef enum {
    R0 = 0, R1, R2, R3, R4, R5, R6, R7, R8, R9, R10, R11, R12, R13, R14, R15,
    R16, R17, R18, R19, R20, R21, R22, R23, R24, R25, R26, R27, R28, R29, R30, R31,
    PC = 32,        /* byte address */
    SREG = 33,
    SP = 34,
    RAMPZ = 35,
    EIND = 36,
} Registers;

#define SP_REG                SP
#define RA                    SP
#define RETURN_ADDRESS_OFFSET 0
