/* Copyright (c) 2026 embeddyn contributors; MIT License. */
#include <stdint.h>

#include "cpu.h"
#include "unwind.h"

uint32_t tlib_get_register_value_32(int reg)
{
    mcs51_state *s = &cpu->core;
    switch(reg) {
    case REG_A: return s->a;
    case REG_B: return s->b;
    case REG_PSW: return s->psw;
    case REG_SP: return s->sp;
    case REG_DPTR: return mcs51_dptr(s);
    case REG_PC: return cpu->pc;
    default:
        tlib_abortf("Read from undefined CPU register number %d detected", reg);
        return 0;
    }
}
EXC_INT_1(uint32_t, tlib_get_register_value_32, int, reg)

void tlib_set_register_value_32(int reg, uint32_t value)
{
    mcs51_state *s = &cpu->core;
    switch(reg) {
    case REG_A: s->a = value & 0xFF; break;
    case REG_B: s->b = value & 0xFF; break;
    case REG_PSW: s->psw = value & 0xFF; break;
    case REG_SP: s->sp = value & 0xFF; break;
    case REG_DPTR: mcs51_set_dptr(s, value); break;
    case REG_PC: cpu->pc = value & 0xFFFF; break;
    default:
        tlib_abortf("Write to undefined CPU register number %d detected", reg);
    }
}
EXC_VOID_2(tlib_set_register_value_32, int, reg, uint32_t, value)
