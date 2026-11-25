#pragma once

/*
 * C2000 register indices (must match C2000Registers.cs).
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */

#include "cpu-defs.h"

typedef enum {
    XAR0 = 0, XAR1, XAR2, XAR3, XAR4, XAR5, XAR6, XAR7,
    ACC = 8, P = 9, XT = 10, SP = 11, DP = 12, ST0 = 13, ST1 = 14, IER = 15, IFR = 16, DBGIER = 17,
    PC = 18,        /* bus address (2 x word address) */
    RPC = 19,       /* word address */
    R0H = 20,       /* .. R7H = 27 */
    STF = 28, RB = 29,
    VR0 = 30,       /* .. VR8 = 38 */
    VSTATUS = 39, VCRC = 40, VT0 = 41, VT1 = 42,
    WPC = 43,       /* the architectural PC (word address) */
} Registers;

#define SP_REG SP
#define RA                    SP
#define RETURN_ADDRESS_OFFSET 0
