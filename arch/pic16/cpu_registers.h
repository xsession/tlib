/* Copyright (c) 2026 embeddyn contributors; MIT License. */
#pragma once

#include "cpu-defs.h"

/* the order of the C# class */
enum {
    REG_W,
    REG_PC,
    REG_STATUS,
    REG_FSR0,
    REG_FSR1,
    REG_BSR,
    REG_PCLATH,
    REG_STKPTR,
};

#define SP_REG                0
#define RA                    0
#define RETURN_ADDRESS_OFFSET 0
