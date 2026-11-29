#pragma once

/*
 * RL78 register indices (must match RL78Registers.cs).
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */

#include "cpu-defs.h"

typedef enum {
    PC = 0, SP = 1, PSW = 2, CS = 3, ES = 4, PMC = 5, MEM = 6,
    AX = 7, BC = 8, DE = 9, HL = 10,           /* the current bank */
} Registers;

#define SP_REG SP
#define RA                    SP
#define RETURN_ADDRESS_OFFSET 0
