/* Copyright (c) 2026 embeddyn contributors; MIT License. */
#include <stdint.h>

#include "cpu.h"
#include "unwind.h"

uint32_t tlib_get_register_value_32(int reg)
{
    stm8_state *s = &cpu->core;
    switch(reg) {
    case REG_PC: return cpu->pc;
    case REG_A: return s->a;
    case REG_X: return s->x;
    case REG_Y: return s->y;
    case REG_SP: return s->sp;
    case REG_CC: return s->cc;
    default:
        tlib_abortf("Read from undefined CPU register number %d detected", reg);
        return 0;
    }
}
EXC_INT_1(uint32_t, tlib_get_register_value_32, int, reg)

void tlib_set_register_value_32(int reg, uint32_t value)
{
    stm8_state *s = &cpu->core;
    switch(reg) {
    case REG_PC: cpu->pc = value & 0xFFFFFF; break;
    case REG_A: s->a = value & 0xFF; break;
    case REG_X: s->x = value & 0xFFFF; break;
    case REG_Y: s->y = value & 0xFFFF; break;
    case REG_SP: s->sp = value & 0xFFFF; break;
    case REG_CC: s->cc = value & 0xFF; break;
    default:
        tlib_abortf("Write to undefined CPU register number %d detected", reg);
    }
}
EXC_VOID_2(tlib_set_register_value_32, int, reg, uint32_t, value)
