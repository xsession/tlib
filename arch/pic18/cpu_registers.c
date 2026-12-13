/* Copyright (c) 2026 embeddyn contributors; MIT License. */
#include <stdint.h>

#include "cpu.h"
#include "unwind.h"

uint32_t tlib_get_register_value_32(int reg)
{
    pic18_state *s = &cpu->core;
    switch(reg) {
    case REG_W: return s->w;
    case REG_PC: return cpu->pc;
    case REG_STATUS: return s->status;
    case REG_BSR: return s->bsr;
    case REG_FSR0: return s->fsr[0];
    case REG_FSR1: return s->fsr[1];
    case REG_FSR2: return s->fsr[2];
    case REG_PROD: return s->prod;
    case REG_TBLPTR: return s->tblptr;
    case REG_TABLAT: return s->tablat;
    case REG_STKPTR: return s->stkptr;
    default:
        tlib_abortf("Read from undefined CPU register number %d detected", reg);
        return 0;
    }
}
EXC_INT_1(uint32_t, tlib_get_register_value_32, int, reg)

void tlib_set_register_value_32(int reg, uint32_t value)
{
    pic18_state *s = &cpu->core;
    switch(reg) {
    case REG_W: s->w = value & 0xFF; break;
    case REG_PC: cpu->pc = value & ~1u; break;
    case REG_STATUS: s->status = value & 0x1F; break;
    case REG_BSR: s->bsr = value & 0xF; break;
    case REG_FSR0: s->fsr[0] = value & 0xFFF; break;
    case REG_FSR1: s->fsr[1] = value & 0xFFF; break;
    case REG_FSR2: s->fsr[2] = value & 0xFFF; break;
    case REG_PROD: s->prod = value & 0xFFFF; break;
    case REG_TBLPTR: s->tblptr = value & 0x3FFFFF; break;
    case REG_TABLAT: s->tablat = value & 0xFF; break;
    case REG_STKPTR: s->stkptr = value & 0xFF; break;
    default:
        tlib_abortf("Write to undefined CPU register number %d detected", reg);
    }
}
EXC_VOID_2(tlib_set_register_value_32, int, reg, uint32_t, value)
