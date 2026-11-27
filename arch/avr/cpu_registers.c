/*
 * AVR register access for C#.
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <stdint.h>

#include "cpu.h"
#include "cpu_registers.h"
#include "unwind.h"

uint32_t tlib_get_register_value_32(int reg)
{
    avr_state *s = &cpu->a;
    switch(reg) {
    case R0 ... R31: return s->r[reg];
    case PC: return cpu->pc;
    case SREG: return s->sreg;
    case SP: return s->sp;
    case RAMPZ: return s->rampz;
    case EIND: return s->eind;
    default:
        tlib_abortf("Read from undefined CPU register number %d detected", reg);
        return 0;
    }
}
EXC_INT_1(uint32_t, tlib_get_register_value_32, int, reg)

void tlib_set_register_value_32(int reg, uint32_t value)
{
    avr_state *s = &cpu->a;
    switch(reg) {
    case R0 ... R31: s->r[reg] = value & 0xFF; break;
    case PC: cpu->pc = s->pc = value & ~1u; break;
    case SREG: s->sreg = value & 0xFF; break;
    case SP: s->sp = value & 0xFFFF; break;
    case RAMPZ: s->rampz = value & 0xFF; break;
    case EIND: s->eind = value & 0xFF; break;
    default:
        tlib_abortf("Write to undefined CPU register number %d detected", reg);
    }
}
EXC_VOID_2(tlib_set_register_value_32, int, reg, uint32_t, value)
