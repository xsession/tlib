/*
 * dsPIC register access for C#: 32-bit views of the core's 16-bit state.
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <stdint.h>

#include "cpu.h"
#include "cpu_registers.h"
#include "unwind.h"

static int reg_get(int reg, uint32_t *value)
{
    dspic30_state *s = &cpu->d30;
    switch(reg) {
    case W0 ... W15: *value = s->w[reg]; return 1;
    case PC: *value = cpu->pc; return 1;
    case ISAPC: *value = dspic_isa_pc(cpu->pc); return 1;
    case STATUS: *value = s->sr; return 1;
    case TBLPAG: *value = s->tblpag; return 1;
    case PSVPAG: *value = s->psvpag; return 1;
    case RCOUNT: *value = s->rcount; return 1;
    case DCOUNT: *value = s->dcount; return 1;
    case CORCON: *value = s->corcon; return 1;
    case DISICNT: *value = s->disicnt; return 1;
    case SPLIM: *value = s->splim; return 1;
    case INTCON1: *value = s->intcon1; return 1;
    case MODCON: *value = s->modcon; return 1;
    default: return 0;
    }
}

uint32_t tlib_get_register_value_32(int reg)
{
    uint32_t v = 0;
    if(!reg_get(reg, &v)) {
        tlib_abortf("Read from undefined CPU register number %d detected", reg);
    }
    return v;
}
EXC_INT_1(uint32_t, tlib_get_register_value_32, int, reg)

void tlib_set_register_value_32(int reg, uint32_t value)
{
    dspic30_state *s = &cpu->d30;
    switch(reg) {
    case W0 ... W15: s->w[reg] = (uint16_t)value; break;
    case PC: cpu->pc = value & ~1u; s->pc = dspic_isa_pc(cpu->pc); break;
    case ISAPC: s->pc = value & 0xFFFFFEu; cpu->pc = dspic_bus_pc(s->pc); break;
    case STATUS: s->sr = (uint16_t)value; break;
    case INTCON1: s->intcon1 = (uint16_t)value; break;
    case TBLPAG: case PSVPAG: case RCOUNT: case DCOUNT: case CORCON: case DISICNT: case SPLIM: case MODCON: {
        static const uint16_t addr[] = { [TBLPAG] = 0x32, [PSVPAG] = 0x34, [RCOUNT] = 0x36, [DCOUNT] = 0x38,
                                         [CORCON] = 0x44, [DISICNT] = 0x52, [SPLIM] = 0x20, [MODCON] = 0x46 };
        dspic30_core_write16(s, addr[reg], (uint16_t)value);
        break;
    }
    default:
        tlib_abortf("Write to undefined CPU register number %d detected", reg);
    }
}
EXC_VOID_2(tlib_set_register_value_32, int, reg, uint32_t, value)
