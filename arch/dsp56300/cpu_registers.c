/*
 * DSP56300 register access for C#.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <stdint.h>

#include "cpu.h"
#include "cpu_registers.h"
#include "unwind.h"

#define M24 0xFFFFFFu

static uint32_t acc_part(int64_t v, int part)
{
    switch(part) {
    case 2: return (uint32_t)((int32_t)(int8_t)(v >> 48)) & M24;
    case 1: return (uint32_t)(v >> 24) & M24;
    default: return (uint32_t)v & M24;
    }
}

static int64_t set_acc_part(int64_t v, int part, uint32_t value)
{
    uint64_t u = (uint64_t)v & 0xFFFFFFFFFFFFFFull;
    switch(part) {
    case 2: u = (u & 0xFFFFFFFFFFFFull) | ((uint64_t)(value & 0xFF) << 48); break;
    case 1: u = (u & ~(0xFFFFFFull << 24)) | ((uint64_t)(value & M24) << 24); break;
    default: u = (u & ~0xFFFFFFull) | (value & M24); break;
    }
    return (int64_t)(u << 8) >> 8;
}

uint32_t tlib_get_register_value_32(int reg)
{
    dsp563_state *s = &cpu->core;
    if(reg >= R0 && reg < R0 + 8) return s->r[reg - R0];
    if(reg >= N0 && reg < N0 + 8) return s->n[reg - N0];
    if(reg >= M0 && reg < M0 + 8) return s->m[reg - M0];
    switch(reg) {
    case PC: return cpu->pc;
    case WPC: return cpu->pc >> 2;
    case SR: return s->sr;
    case OMR: return s->omr;
    case SP: return s->sp;
    case SC: return s->sc;
    case SZ: return s->sz;
    case LA: return s->la;
    case LC: return s->lc;
    case VBA: return s->vba;
    case EP: return s->ep;
    case X0: return s->x0;
    case X1: return s->x1;
    case Y0: return s->y0;
    case Y1: return s->y1;
    case A2: return acc_part(s->a, 2);
    case A1: return acc_part(s->a, 1);
    case A0: return acc_part(s->a, 0);
    case B2: return acc_part(s->b, 2);
    case B1: return acc_part(s->b, 1);
    case B0: return acc_part(s->b, 0);
    case SSH: return s->ssh[s->sp & 15];
    case SSL: return s->ssl[s->sp & 15];
    }
    tlib_abortf("Read from undefined CPU register number %d detected", reg);
    return 0;
}
EXC_INT_1(uint32_t, tlib_get_register_value_32, int, reg)

void tlib_set_register_value_32(int reg, uint32_t value)
{
    dsp563_state *s = &cpu->core;
    uint32_t v = value & M24;
    if(reg >= R0 && reg < R0 + 8) { s->r[reg - R0] = v; return; }
    if(reg >= N0 && reg < N0 + 8) { s->n[reg - N0] = v; return; }
    if(reg >= M0 && reg < M0 + 8) { s->m[reg - M0] = v; return; }
    switch(reg) {
    case PC: cpu->pc = value & ~3u & (M24 << 2); s->pc = cpu->pc >> 2; return;
    case WPC: s->pc = v; cpu->pc = v << 2; return;
    case SR: s->sr = v; dsp563_update_irq(cpu); return;
    case OMR: s->omr = v; return;
    case SP: s->sp = v & 0x3F; return;
    case SC: s->sc = v & 0x1F; return;
    case SZ: s->sz = v; return;
    case LA: s->la = v; return;
    case LC: s->lc = v; return;
    case VBA: s->vba = v & ~0xFFu; return;
    case EP: s->ep = v; return;
    case X0: s->x0 = v; return;
    case X1: s->x1 = v; return;
    case Y0: s->y0 = v; return;
    case Y1: s->y1 = v; return;
    case A2: s->a = set_acc_part(s->a, 2, v); return;
    case A1: s->a = set_acc_part(s->a, 1, v); return;
    case A0: s->a = set_acc_part(s->a, 0, v); return;
    case B2: s->b = set_acc_part(s->b, 2, v); return;
    case B1: s->b = set_acc_part(s->b, 1, v); return;
    case B0: s->b = set_acc_part(s->b, 0, v); return;
    case SSH: s->ssh[s->sp & 15] = v; return;
    case SSL: s->ssl[s->sp & 15] = v; return;
    }
    tlib_abortf("Write to undefined CPU register number %d detected", reg);
}
EXC_VOID_2(tlib_set_register_value_32, int, reg, uint32_t, value)
