/*
 * C2000 register access for C#.
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <stdint.h>

#include "cpu.h"
#include "cpu_registers.h"
#include "unwind.h"

static uint32_t *reg_ptr32(int reg)
{
    c28_state *s = &cpu->c28;
    switch(reg) {
    case XAR0 ... XAR7: return &s->xar[reg - XAR0];
    case ACC: return &s->acc;
    case P: return &s->p;
    case XT: return &s->xt;
    case RPC: return &s->rpc;
    case R0H ... R0H + 7: return &s->rh[reg - R0H];
    case STF: return &s->stf;
    case RB: return &s->rb;
    case VR0 ... VR0 + 8: return &s->vr[reg - VR0];
    case VSTATUS: return &s->vstatus;
    case VCRC: return &s->vcrc;
    case VT0: return &s->vt[0];
    case VT1: return &s->vt[1];
    default: return NULL;
    }
}

static uint16_t *reg_ptr16(int reg)
{
    c28_state *s = &cpu->c28;
    switch(reg) {
    case SP: return &s->sp;
    case DP: return &s->dp;
    case ST0: return &s->st0;
    case ST1: return &s->st1;
    case IER: return &s->ier;
    case IFR: return &s->ifr;
    case DBGIER: return &s->dbgier;
    default: return NULL;
    }
}

uint32_t tlib_get_register_value_32(int reg)
{
    if(reg == PC) {
        return cpu->pc;
    }
    if(reg == WPC) {
        return c2000_word_pc(cpu->pc);
    }
    uint32_t *p32 = reg_ptr32(reg);
    if(p32) {
        return *p32;
    }
    uint16_t *p16 = reg_ptr16(reg);
    if(p16) {
        return *p16;
    }
    tlib_abortf("Read from undefined CPU register number %d detected", reg);
    return 0;
}
EXC_INT_1(uint32_t, tlib_get_register_value_32, int, reg)

void tlib_set_register_value_32(int reg, uint32_t value)
{
    if(reg == PC) {
        cpu->pc = value & ~1u;
        cpu->c28.pc = c2000_word_pc(cpu->pc);
        return;
    }
    if(reg == WPC) {
        cpu->c28.pc = value & 0x3FFFFF;
        cpu->pc = c2000_bus_pc(value);
        return;
    }
    uint32_t *p32 = reg_ptr32(reg);
    if(p32) {
        *p32 = value;
        return;
    }
    uint16_t *p16 = reg_ptr16(reg);
    if(p16) {
        *p16 = (uint16_t)value;
        if(reg == IFR || reg == IER || reg == ST1) {
            c2000_update_irq(cpu);
        }
        return;
    }
    tlib_abortf("Write to undefined CPU register number %d detected", reg);
}
EXC_VOID_2(tlib_set_register_value_32, int, reg, uint32_t, value)
