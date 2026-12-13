/* Copyright (c) 2026 embeddyn contributors; MIT License. */
#pragma once

#include "cpu-defs.h"

/* the order of the C# class */
enum {
    REG_PC,
    REG_A,
    REG_X,
    REG_Y,
    REG_SP,
    REG_CC,
};

#define SP_REG                0
#define RA                    0
#define RETURN_ADDRESS_OFFSET 0
