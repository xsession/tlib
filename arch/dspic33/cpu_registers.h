#pragma once

/*
 * dsPIC register indices (must match dsPIC33Registers.cs).
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */

#include "cpu-defs.h"

typedef enum {
    W0 = 0, W1, W2, W3, W4, W5, W6, W7, W8, W9, W10, W11, W12, W13, W14, W15,
    PC = 16,        /* bus address: DSPIC_PROG_BASE + 2 * ISA PC */
    STATUS = 17,    /* SR */
    TBLPAG = 18,
    PSVPAG = 19,
    RCOUNT = 20,
    DCOUNT = 21,
    CORCON = 22,
    DISICNT = 23,
    SPLIM = 24,
    INTCON1 = 25,
    ISAPC = 26,     /* the architectural PC (program-space address) */
    MODCON = 27,
} Registers;

#define SP_REG W15
#define FP_REG W14
#define RA                    W15
#define RETURN_ADDRESS_OFFSET 0
