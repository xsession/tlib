/* Copyright (c) 2026 embeddyn contributors; MIT License. */
#pragma once

#include "cpu-defs.h"

/* the order of the C# class */
enum {
    REG_W,
    REG_PC,
    REG_STATUS,
    REG_BSR,
    REG_FSR0,
    REG_FSR1,
    REG_FSR2,
    REG_PROD,
    REG_TBLPTR,
    REG_TABLAT,
    REG_STKPTR,
};

#define SP_REG                0
#define RA                    0
#define RETURN_ADDRESS_OFFSET 0
