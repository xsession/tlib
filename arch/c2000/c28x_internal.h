/*
 * TMS320C28x core internals shared by c28x_core.c, c28x_fpu.c and c28x_vcu.c.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#pragma once

#include "c28x_core.h"

#define C28_ADDR_MASK 0x3FFFFFu      /* 22-bit address space (F2806x) */

typedef struct c28_loc {
    int kind;                         /* 0 memory, 1 register */
    uint32_t addr;
    int reg;
    int byte_hi;
} c28_loc;

void c28_resolve(c28_state *s, uint32_t loc, int size, c28_loc *l, int byte);
uint16_t c28_ld16(c28_state *s, const c28_bus *b, const c28_loc *l);
int c28_st16(c28_state *s, const c28_bus *b, const c28_loc *l, uint16_t v);
uint32_t c28_ld32(c28_state *s, const c28_bus *b, const c28_loc *l);
int c28_st32(c28_state *s, const c28_bus *b, const c28_loc *l, uint32_t v);
uint16_t c28_rd16(c28_state *s, const c28_bus *b, uint32_t a);
void c28_wr16(c28_state *s, const c28_bus *b, uint32_t a, uint16_t v);
uint32_t c28_rd32(c28_state *s, const c28_bus *b, uint32_t a);
void c28_wr32(c28_state *s, const c28_bus *b, uint32_t a, uint32_t v);
void c28_push16(c28_state *s, const c28_bus *b, uint16_t v);
uint16_t c28_pop16(c28_state *s, const c28_bus *b);
void c28_push32(c28_state *s, const c28_bus *b, uint32_t v);
uint32_t c28_pop32(c28_state *s, const c28_bus *b);
void c28_nz32(c28_state *s, uint32_t v);
void c28_nz16(c28_state *s, uint16_t v);
uint32_t c28_p_shifted(const c28_state *s, uint32_t p);
int c28_cond(c28_state *s, int c);
int c28_repeatable(int op);

/* FPU (c28x_fpu.c) */
void c28_exec_fpu(c28_state *s, const c28_bus *b, c28_insn *d, uint32_t pc, uint32_t *next, uint32_t *ev, int ri);
void c28_movst0(c28_state *s, uint8_t mask);
void c28_vmov32_abs(c28_state *s, const c28_bus *b, c28_insn *d);

/* VCU (c28x_vcu.c) */
void c28_exec_vcu(c28_state *s, const c28_bus *b, c28_insn *d, uint32_t pc, uint32_t *next, uint32_t *ev, int ri);

static inline int c28_is_fpu_op(int op)
{
    return op >= OP_FIRST_FPU && op < OP_FIRST_VCU;
}

static inline int c28_is_tmu_op(int op)
{
    return op >= OP_MPY2PIF32 && op <= OP_QUADF32;
}

static inline int c28_is_vcu_op(int op)
{
    return op >= OP_FIRST_VCU && op < OP_COUNT;
}
