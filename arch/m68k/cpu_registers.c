/*
 * CPU32 register access for C#.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <stdint.h>

#include "cpu.h"
#include "cpu_registers.h"
#include "unwind.h"

uint32_t tlib_get_register_value_32(int reg)
{
    cpu32_state *s = &cpu->core;
    int sup = (s->sr & CPU32_SR_S) != 0;
    if(reg >= D0 && reg < D0 + 8) return s->d[reg - D0];
    if(reg >= A0 && reg < A0 + 8) return s->a[reg - A0];
    switch(reg) {
    case SR: return s->sr;
    case PC: return cpu->pc;
    case USP: return sup ? s->osp : s->a[7];
    case SSP: return sup ? s->a[7] : s->osp;
    case VBR: return s->vbr;
    case SFC: return s->sfc;
    case DFC: return s->dfc;
    }
    tlib_abortf("Read from undefined CPU register number %d detected", reg);
    return 0;
}
EXC_INT_1(uint32_t, tlib_get_register_value_32, int, reg)

void tlib_set_register_value_32(int reg, uint32_t value)
{
    cpu32_state *s = &cpu->core;
    int sup = (s->sr & CPU32_SR_S) != 0;
    if(reg >= D0 && reg < D0 + 8) { s->d[reg - D0] = value; return; }
    if(reg >= A0 && reg < A0 + 8) { s->a[reg - A0] = value; return; }
    switch(reg) {
    case SR: cpu32_set_sr(s, (uint16_t)value); cpu32_update_irq(cpu); return;
    case PC: cpu->pc = value; s->pc = value; cpu->pc_written = 1; return;
    case USP: if(sup) s->osp = value; else s->a[7] = value; return;
    case SSP: if(sup) s->a[7] = value; else s->osp = value; cpu->reset_pending = 0; return;
    case VBR: s->vbr = value; return;
    case SFC: s->sfc = value & 7; return;
    case DFC: s->dfc = value & 7; return;
    }
    tlib_abortf("Write to undefined CPU register number %d detected", reg);
}
EXC_VOID_2(tlib_set_register_value_32, int, reg, uint32_t, value)
