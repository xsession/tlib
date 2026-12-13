/*
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <string.h>

#include "stm8_core.h"

#define EV_SLEEP 0x01u
#define EV_UNDEF 0x04u

/* how an operand is addressed */
enum { IMMEDIATE, SHORT, LONG, INDEXED, INDEXED_SHORT, INDEXED_LONG, STACK, POINTER_SHORT, POINTER_LONG, POINTER_SHORT_INDEXED, POINTER_LONG_INDEXED };

static uint32_t rd(stm8_state *s, uint32_t a)
{
    a &= 0xFFFFFF;
    if(a < s->ram_size) {
        return core_ram_read(a) & 0xFF;
    }
    if(a >= 0x8000) {
        return core_fetch8(a) & 0xFF;
    }
    if(a >= 0x7F00 && a <= 0x7F0A) {
        switch(a & 15) {
        case 0: return s->a;
        case 1: return s->pc >> 16 & 0xFF;
        case 2: return s->pc >> 8 & 0xFF;
        case 3: return s->pc & 0xFF;
        case 4: return s->x >> 8;
        case 5: return s->x & 0xFF;
        case 6: return s->y >> 8;
        case 7: return s->y & 0xFF;
        case 8: return s->sp >> 8;
        case 9: return s->sp & 0xFF;
        default: return s->cc;
        }
    }
    return core_bus_read(a) & 0xFF;
}

static void wr(stm8_state *s, uint32_t a, uint32_t v)
{
    a &= 0xFFFFFF;
    v &= 0xFF;
    if(a < s->ram_size) {
        core_ram_write(a, v);
    } else if(a >= 0x8000 || (a >= 0x4000 && a < 0x5000)) {
        core_bus_write(STM8_NVM_WRITE | a, v);
    } else {
        core_bus_write(a, v);
    }
}

static uint32_t rd16(stm8_state *s, uint32_t a)
{
    uint32_t h = rd(s, a);
    return h << 8 | rd(s, a + 1);
}

static void wr16(stm8_state *s, uint32_t a, uint32_t v)
{
    wr(s, a, v >> 8);
    wr(s, a + 1, v);
}

static uint32_t next8(stm8_state *s)
{
    uint32_t v = core_fetch8(s->pc) & 0xFF;
    s->pc++;
    return v;
}

static uint32_t next16(stm8_state *s)
{
    uint32_t h = next8(s);
    return h << 8 | next8(s);
}

static uint32_t next24(stm8_state *s)
{
    uint32_t h = next8(s);
    return h << 16 | next16(s);
}

static void push(stm8_state *s, uint32_t v)
{
    wr(s, s->sp, v);
    s->sp = (s->sp - 1) & 0xFFFF;
}

static uint32_t pop(stm8_state *s)
{
    s->sp = (s->sp + 1) & 0xFFFF;
    return rd(s, s->sp);
}

static void push16(stm8_state *s, uint32_t v)
{
    push(s, v);
    push(s, v >> 8);
}

static uint32_t pop16(stm8_state *s)
{
    uint32_t h = pop(s);
    return h << 8 | pop(s);
}

static void flags(stm8_state *s, uint32_t mask, uint32_t value)
{
    s->cc = (s->cc & ~mask) | (value & mask);
}

static uint32_t nz8(uint32_t v)
{
    return (v & 0x80 ? STM8_N : 0) | (v & 0xFF ? 0 : STM8_Z);
}

static uint32_t nz16(uint32_t v)
{
    return (v & 0x8000 ? STM8_N : 0) | (v & 0xFFFF ? 0 : STM8_Z);
}

/* the address of the operand (for #byte and #word: where it stands in the program) */
static uint32_t address(stm8_state *s, int mode, uint32_t index, int size)
{
    uint32_t a;
    switch(mode) {
    case IMMEDIATE: a = s->pc; s->pc += size; return a;
    case SHORT: return next8(s);
    case LONG: return next16(s);
    case INDEXED: return index;
    case INDEXED_SHORT: return (index + next8(s)) & 0xFFFF;
    case INDEXED_LONG: return (index + next16(s)) & 0xFFFF;
    case STACK: return (s->sp + next8(s)) & 0xFFFF;
    case POINTER_SHORT: return rd16(s, next8(s));
    case POINTER_LONG: return rd16(s, next16(s));
    case POINTER_SHORT_INDEXED: return (index + rd16(s, next8(s))) & 0xFFFF;
    default: return (index + rd16(s, next16(s))) & 0xFFFF;
    }
}

static uint32_t sub8(stm8_state *s, uint32_t a, uint32_t b, uint32_t c)
{
    uint32_t r = a - b - c;
    flags(s, STM8_V | STM8_N | STM8_Z | STM8_C, nz8(r) | (r & 0x100 ? STM8_C : 0) | ((a ^ b) & (a ^ r) & 0x80 ? STM8_V : 0));
    return r & 0xFF;
}

static uint32_t add8(stm8_state *s, uint32_t a, uint32_t b, uint32_t c)
{
    uint32_t r = a + b + c;
    flags(s, STM8_V | STM8_H | STM8_N | STM8_Z | STM8_C, nz8(r) | (r & 0x100 ? STM8_C : 0) | (~(a ^ b) & (a ^ r) & 0x80 ? STM8_V : 0)
          | ((a ^ b ^ r) & 0x10 ? STM8_H : 0));
    return r & 0xFF;
}

static uint32_t sub16(stm8_state *s, uint32_t a, uint32_t b, uint32_t half)
{
    uint32_t r = a - b;
    flags(s, STM8_V | STM8_N | STM8_Z | STM8_C | half, nz16(r) | (r & 0x10000 ? STM8_C : 0) | ((a ^ b) & (a ^ r) & 0x8000 ? STM8_V : 0)
          | ((a ^ b ^ r) & 0x100 ? STM8_H : 0));
    return r & 0xFFFF;
}

static uint32_t add16(stm8_state *s, uint32_t a, uint32_t b)
{
    uint32_t r = a + b;
    flags(s, STM8_V | STM8_H | STM8_N | STM8_Z | STM8_C, nz16(r) | (r & 0x10000 ? STM8_C : 0) | (~(a ^ b) & (a ^ r) & 0x8000 ? STM8_V : 0)
          | ((a ^ b ^ r) & 0x100 ? STM8_H : 0));
    return r & 0xFFFF;
}

/* the operations of one operand: bits is 8 or 16 */
static uint32_t unary(stm8_state *s, uint32_t op, uint32_t v, int bits)
{
    uint32_t top = 1u << (bits - 1), full = (top << 1) - 1, c = s->cc & STM8_C, r, f = 0, m = STM8_N | STM8_Z;
    switch(op) {
    case 0x0: r = (0 - v) & full; m |= STM8_V | STM8_C; f = (v == top ? STM8_V : 0) | (r ? STM8_C : 0); break;       /* NEG */
    case 0x3: r = ~v & full; m |= STM8_C; f = STM8_C; break;                                                         /* CPL */
    case 0x4: r = v >> 1; m |= STM8_C; f = v & 1; break;                                                             /* SRL */
    case 0x6: r = v >> 1 | (c ? top : 0); m |= STM8_C; f = v & 1; break;                                             /* RRC */
    case 0x7: r = v >> 1 | (v & top); m |= STM8_C; f = v & 1; break;                                                 /* SRA */
    case 0x8: r = v << 1 & full; m |= STM8_C; f = v & top ? STM8_C : 0; break;                                       /* SLL */
    case 0x9: r = (v << 1 | c) & full; m |= STM8_C; f = v & top ? STM8_C : 0; break;                                 /* RLC */
    case 0xA: r = (v - 1) & full; m |= STM8_V; f = v == top ? STM8_V : 0; break;                                     /* DEC */
    case 0xC: r = (v + 1) & full; m |= STM8_V; f = r == top ? STM8_V : 0; break;                                     /* INC */
    case 0xD: r = v; break;                                                                                          /* TNZ */
    case 0xE: r = (v << bits / 2 | v >> bits / 2) & full; break;                                                     /* SWAP */
    default: r = 0; break;                                                                                           /* CLR */
    }
    f |= bits == 8 ? nz8(r) : nz16(r);
    flags(s, m, f);
    return r;
}

static void modify(stm8_state *s, uint32_t op, int mode, uint32_t index)
{
    uint32_t a = address(s, mode, index, 0);
    if(mode >= POINTER_SHORT) {
        s->cycles = 4;
    }
    uint32_t v = op == 0xF ? 0 : rd(s, a);
    uint32_t r = unary(s, op, v, 8);
    if(op != 0xD) {
        wr(s, a, r);
    }
}

static void jump_relative(stm8_state *s, uint32_t taken)
{
    uint32_t offset = next8(s);
    if(taken) {
        s->pc += (int8_t)offset;
        s->cycles++;
    }
}

static uint32_t condition(stm8_state *s, uint32_t n)
{
    uint32_t c = s->cc, z = (c & STM8_Z) != 0, carry = c & STM8_C, v = (c & STM8_V) != 0, neg = (c & STM8_N) != 0, r;
    switch(n >> 1) {
    case 0: r = 1; break;
    case 1: r = !(z | carry); break;
    case 2: r = !carry; break;
    case 3: r = !z; break;
    case 4: r = !v; break;
    case 5: r = !neg; break;
    case 6: r = !(z | (neg ^ v)); break;
    default: r = !(neg ^ v); break;
    }
    return r ^ (n & 1);
}

/* index and register: with the prefixes 90 and 91 Y for X */
static void alu(stm8_state *s, uint32_t op, int mode, int y)
{
    uint32_t index = y ? s->y : s->x, v, a;
    int indexed = mode == INDEXED || mode == INDEXED_SHORT || mode == INDEXED_LONG || mode >= POINTER_SHORT_INDEXED;
    int word = op == 3 || op >= 14;
    a = address(s, mode, index, word ? 2 : 1);
    s->cycles = (mode >= POINTER_SHORT ? 4 : 1) + (word ? 1 : 0);
    /* CPW and the stores name the register that is not the index */
    uint32_t *other = indexed ? (y ? &s->x : &s->y) : (y ? &s->y : &s->x);
    switch(op) {
    case 0x7: wr(s, a, s->a); flags(s, STM8_N | STM8_Z, nz8(s->a)); return;
    case 0x3: sub16(s, *other, rd16(s, a), 0); return;
    case 0xC:
        s->cycles = mode >= POINTER_SHORT ? 5 : y && mode != INDEXED ? 2 : 1;
        s->pc = (s->pc & 0xFF0000) | a;
        return;
    case 0xD:
        s->cycles = mode >= POINTER_SHORT ? 6 : 4;
        push16(s, s->pc);
        s->pc = (s->pc & 0xFF0000) | a;
        return;
    case 0xE:
        v = rd16(s, a);
        if(y) {
            s->y = v;
        } else {
            s->x = v;
        }
        flags(s, STM8_N | STM8_Z, nz16(v));
        return;
    case 0xF:
        v = *other;
        wr16(s, a, v);
        flags(s, STM8_N | STM8_Z, nz16(v));
        return;
    }
    v = rd(s, a);
    switch(op) {
    case 0x0: s->a = sub8(s, s->a, v, 0); return;
    case 0x1: sub8(s, s->a, v, 0); return;
    case 0x2: s->a = sub8(s, s->a, v, s->cc & STM8_C); return;
    case 0x4: s->a &= v; break;
    case 0x5: flags(s, STM8_N | STM8_Z, nz8(s->a & v)); return;
    case 0x6: s->a = v; break;
    case 0x8: s->a ^= v; break;
    case 0x9: s->a = add8(s, s->a, v, s->cc & STM8_C); return;
    case 0xA: s->a |= v; break;
    case 0xB: s->a = add8(s, s->a, v, 0); return;
    }
    flags(s, STM8_N | STM8_Z, nz8(s->a));
}

static void divide(stm8_state *s, uint32_t *r, uint32_t divisor, int word)
{
    uint32_t q;
    if(divisor == 0) {
        flags(s, STM8_V | STM8_H | STM8_N | STM8_Z | STM8_C, STM8_C);
        s->cycles = 2;
        return;
    }
    q = *r / divisor;
    if(word) {
        s->y = *r % divisor;
    } else {
        s->a = *r % divisor;
    }
    *r = q;
    flags(s, STM8_V | STM8_H | STM8_N | STM8_Z | STM8_C, q ? 0 : STM8_Z);
    s->cycles = 17;
}

static void undefined(stm8_state *s)
{
    s->events |= EV_UNDEF;
}

static void interrupt(stm8_state *s, uint32_t vector, uint32_t priority)
{
    push16(s, s->pc);
    push(s, s->pc >> 16);
    push16(s, s->y);
    push16(s, s->x);
    push(s, s->a);
    push(s, s->cc);
    s->cc = (s->cc & ~(STM8_I0 | STM8_I1)) | priority;
    s->pc = (core_fetch8(vector + 1) & 0xFF) << 16 | (core_fetch8(vector + 2) & 0xFF) << 8 | (core_fetch8(vector + 3) & 0xFF);
    s->cycles = 9;
}

/* 80-8F, 93-9F: without prefix on X, with 90 on Y */
static void inherent(stm8_state *s, uint32_t op, int y)
{
    uint32_t *r = y ? &s->y : &s->x, v;
    if(y && op != 0x85 && op != 0x89 && (op < 0x93 || (op >= 0x98 && op <= 0x9D))) {
        undefined(s);
        return;
    }
    switch(op) {
    case 0x80:                                  /* IRET */
        s->cycles = 11;
        s->cc = pop(s);
        s->a = pop(s);
        s->x = pop16(s);
        s->y = pop16(s);
        v = pop(s) << 16;
        s->pc = v | pop16(s);
        s->events |= STM8_EV_IRET;
        return;
    case 0x81: s->cycles = 4; s->pc = (s->pc & 0xFF0000) | pop16(s); return;
    case 0x82: s->cycles = 2; s->pc = next24(s); return;
    case 0x83: interrupt(s, 0x8004, STM8_I0 | STM8_I1); return;
    case 0x84: s->a = pop(s); return;
    case 0x85: s->cycles = 2; *r = pop16(s); return;
    case 0x86: s->cc = pop(s) & 0xBF; return;
    case 0x87: s->cycles = 5; v = pop(s) << 16; s->pc = v | pop16(s); return;
    case 0x88: push(s, s->a); return;
    case 0x89: s->cycles = 2; push16(s, *r); return;
    case 0x8A: push(s, s->cc); return;
    case 0x8B: return;                          /* BREAK */
    case 0x8C: s->cc ^= STM8_C; return;
    case 0x8D:
        s->cycles = 5;
        v = next24(s);
        push16(s, s->pc);
        push(s, s->pc >> 16);
        s->pc = v;
        return;
    case 0x8E:
    case 0x8F:
        s->cycles = 10;
        s->cc = (s->cc & ~STM8_I0) | STM8_I1;
        s->events |= EV_SLEEP | (op == 0x8E ? STM8_EV_HALT : STM8_EV_WFI);
        return;
    case 0x93: if(y) { s->y = s->x; } else { s->x = s->y; } return;
    case 0x94: s->sp = *r; return;
    case 0x95: *r = (*r & 0xFF) | s->a << 8; return;
    case 0x96: *r = s->sp; return;
    case 0x97: *r = (*r & 0xFF00) | s->a; return;
    case 0x98: s->cc &= ~STM8_C; return;
    case 0x99: s->cc |= STM8_C; return;
    case 0x9A: s->cc = (s->cc & ~STM8_I0) | STM8_I1; return;
    case 0x9B: s->cc |= STM8_I0 | STM8_I1; return;
    case 0x9C: s->cc &= ~STM8_V; return;
    case 0x9D: return;
    case 0x9E: s->a = *r >> 8; return;
    case 0x9F: s->a = *r & 0xFF; return;
    default: undefined(s); return;
    }
}

/* the columns 1, 2, 5 and B of the rows 0-7, which are not operations of one operand */
static void special(stm8_state *s, uint32_t op, int y)
{
    uint32_t *r = y ? &s->y : &s->x, v, a;
    switch(op) {
    case 0x01: v = s->a; s->a = *r & 0xFF; *r = *r >> 8 | v << 8; flags(s, STM8_N | STM8_Z, nz16(*r)); return;          /* RRWA */
    case 0x02: v = s->a; s->a = *r >> 8; *r = (*r << 8 | v) & 0xFFFF; flags(s, STM8_N | STM8_Z, nz16(*r)); return;      /* RLWA */
    case 0x42: s->cycles = 4; *r = (*r & 0xFF) * s->a; flags(s, STM8_H | STM8_C, 0); return;                            /* MUL */
    case 0x62: divide(s, r, s->a, 0); return;
    }
    if(y) {
        undefined(s);
        return;
    }
    switch(op) {
    case 0x31: s->cycles = 3; a = next16(s); v = rd(s, a); wr(s, a, s->a); s->a = v; return;                            /* EXG */
    case 0x32: a = next16(s); wr(s, a, pop(s)); return;
    case 0x35: v = next8(s); wr(s, next16(s), v); return;                                                               /* MOV */
    case 0x3B: push(s, rd(s, next16(s))); return;
    case 0x41: v = s->a; s->a = s->x & 0xFF; s->x = (s->x & 0xFF00) | v; return;
    case 0x45: v = rd(s, next8(s)); wr(s, next8(s), v); return;
    case 0x4B: push(s, next8(s)); return;
    case 0x51: v = s->x; s->x = s->y; s->y = v; return;
    case 0x52: s->sp = (s->sp - next8(s)) & 0xFFFF; return;
    case 0x55: v = rd(s, next16(s)); wr(s, next16(s), v); return;
    case 0x5B: s->cycles = 2; s->sp = (s->sp + next8(s)) & 0xFFFF; return;
    case 0x61: v = s->a; s->a = s->y & 0xFF; s->y = (s->y & 0xFF00) | v; return;
    case 0x65: divide(s, &s->x, s->y, 1); return;
    case 0x6B: wr(s, address(s, STACK, 0, 0), s->a); flags(s, STM8_N | STM8_Z, nz8(s->a)); return;
    case 0x7B: s->a = rd(s, address(s, STACK, 0, 0)); flags(s, STM8_N | STM8_Z, nz8(s->a)); return;
    default: undefined(s); return;
    }
}

static int is_unary(uint32_t op)
{
    uint32_t n = op & 15;
    return n != 1 && n != 2 && n != 5 && n != 11;
}

static void load_far(stm8_state *s, uint32_t a, int store)
{
    if(store) {
        wr(s, a, s->a);
    } else {
        s->a = rd(s, a);
    }
    flags(s, STM8_N | STM8_Z, nz8(s->a));
}

static uint32_t pointer24(stm8_state *s)
{
    uint32_t p = next16(s), h = rd(s, p);
    return h << 16 | rd16(s, p + 1);
}

static void plain(stm8_state *s, uint32_t op)
{
    static const uint8_t modes[6] = { IMMEDIATE, SHORT, LONG, INDEXED_LONG, INDEXED_SHORT, INDEXED };
    uint32_t v;
    switch(op >> 4) {
    case 0x0:
        if(is_unary(op)) { modify(s, op & 15, STACK, 0); } else { special(s, op, 0); }
        return;
    case 0x1:
        switch(op) {
        case 0x16: s->cycles = 2; s->y = rd16(s, address(s, STACK, 0, 0)); flags(s, STM8_N | STM8_Z, nz16(s->y)); return;
        case 0x17: s->cycles = 2; wr16(s, address(s, STACK, 0, 0), s->y); flags(s, STM8_N | STM8_Z, nz16(s->y)); return;
        case 0x1C: s->cycles = 2; s->x = add16(s, s->x, next16(s)); return;
        case 0x1D: s->cycles = 2; s->x = sub16(s, s->x, next16(s), STM8_H); return;
        default: alu(s, op & 15, STACK, 0); return;
        }
    case 0x2: jump_relative(s, condition(s, op & 15)); return;
    case 0x3: if(is_unary(op)) { modify(s, op & 15, SHORT, 0); } else { special(s, op, 0); } return;
    case 0x4: if(is_unary(op)) { s->a = unary(s, op & 15, s->a, 8); } else { special(s, op, 0); } return;
    case 0x5:
        if(is_unary(op)) {
            s->cycles = (op & 15) == 10 || (op & 15) == 12 || (op & 15) >= 14 ? 1 : 2;
            s->x = unary(s, op & 15, s->x, 16);
        } else {
            special(s, op, 0);
        }
        return;
    case 0x6: if(is_unary(op)) { modify(s, op & 15, INDEXED_SHORT, s->x); } else { special(s, op, 0); } return;
    case 0x7: if(is_unary(op)) { modify(s, op & 15, INDEXED, s->x); } else { special(s, op, 0); } return;
    case 0x8:
    case 0x9: inherent(s, op, 0); return;
    }
    switch(op) {
    case 0xA7: load_far(s, (next24(s) + s->x) & 0xFFFFFF, 1); return;
    case 0xAF: load_far(s, (next24(s) + s->x) & 0xFFFFFF, 0); return;
    case 0xAC: s->cycles = 2; s->pc = next24(s); return;
    case 0xAD:
        s->cycles = 4;
        v = next8(s);
        push16(s, s->pc);
        s->pc += (int8_t)v;
        return;
    case 0xBC: load_far(s, next24(s), 0); return;
    case 0xBD: load_far(s, next24(s), 1); return;
    }
    alu(s, op & 15, modes[(op >> 4) - 10], 0);
}

static void prefix72(stm8_state *s, uint32_t op)
{
    uint32_t a, v, bit = 1u << (op >> 1 & 7);
    switch(op >> 4) {
    case 0x0:                                   /* BTJT, BTJF */
        s->cycles = 2;
        v = (rd(s, next16(s)) & bit) != 0;
        flags(s, STM8_C, v);
        jump_relative(s, v ^ (op & 1));
        return;
    case 0x1:                                   /* BSET, BRES */
        a = next16(s);
        v = rd(s, a);
        wr(s, a, op & 1 ? v & ~bit : v | bit);
        return;
    case 0x3: case 0x4: case 0x5: case 0x6:
        if(is_unary(op)) {
            static const uint8_t modes[4] = { POINTER_LONG, INDEXED_LONG, LONG, POINTER_LONG_INDEXED };
            modify(s, op & 15, modes[(op >> 4) - 3], s->x);
        } else {
            undefined(s);
        }
        return;
    case 0xC: alu(s, op & 15, POINTER_LONG, 0); return;
    case 0xD: alu(s, op & 15, POINTER_LONG_INDEXED, 0); return;
    }
    s->cycles = 2;
    switch(op) {
    case 0x8F: s->cycles = 1; s->events |= EV_SLEEP | STM8_EV_WFE; return;
    case 0xA2: s->y = sub16(s, s->y, next16(s), STM8_H); return;
    case 0xA9: s->y = add16(s, s->y, next16(s)); return;
    case 0xB0: s->x = sub16(s, s->x, rd16(s, next16(s)), STM8_H); return;
    case 0xB2: s->y = sub16(s, s->y, rd16(s, next16(s)), STM8_H); return;
    case 0xB9: s->y = add16(s, s->y, rd16(s, next16(s))); return;
    case 0xBB: s->x = add16(s, s->x, rd16(s, next16(s))); return;
    case 0xF0: s->x = sub16(s, s->x, rd16(s, address(s, STACK, 0, 0)), STM8_H); return;
    case 0xF2: s->y = sub16(s, s->y, rd16(s, address(s, STACK, 0, 0)), STM8_H); return;
    case 0xF9: s->y = add16(s, s->y, rd16(s, address(s, STACK, 0, 0))); return;
    case 0xFB: s->x = add16(s, s->x, rd16(s, address(s, STACK, 0, 0))); return;
    default: undefined(s); return;
    }
}

static void prefix90(stm8_state *s, uint32_t op)
{
    static const uint8_t modes[6] = { IMMEDIATE, SHORT, LONG, INDEXED_LONG, INDEXED_SHORT, INDEXED };
    uint32_t a, v, bit = 1u << (op >> 1 & 7);
    switch(op >> 4) {
    case 0x0: special(s, op, 1); return;
    case 0x1:                                   /* BCPL, BCCM */
        a = next16(s);
        v = rd(s, a);
        wr(s, a, op & 1 ? (s->cc & STM8_C ? v | bit : v & ~bit) : v ^ bit);
        return;
    case 0x2:
        switch(op & 15) {
        case 0x8: v = !(s->cc & STM8_H); break;
        case 0x9: v = (s->cc & STM8_H) != 0; break;
        case 0xC: v = (s->cc & (STM8_I0 | STM8_I1)) != (STM8_I0 | STM8_I1); break;
        case 0xD: v = (s->cc & (STM8_I0 | STM8_I1)) == (STM8_I0 | STM8_I1); break;
        case 0xE: v = !s->interrupt_line; break;
        case 0xF: v = s->interrupt_line != 0; break;
        default: undefined(s); v = 0; break;
        }
        jump_relative(s, v);
        return;
    case 0x4: if(is_unary(op)) { modify(s, op & 15, INDEXED_LONG, s->y); } else { special(s, op, 1); } return;
    case 0x5:
        if(is_unary(op)) {
            s->cycles = (op & 15) == 10 || (op & 15) == 12 || (op & 15) >= 14 ? 1 : 2;
            s->y = unary(s, op & 15, s->y, 16);
        } else {
            undefined(s);
        }
        return;
    case 0x6: if(is_unary(op)) { modify(s, op & 15, INDEXED_SHORT, s->y); } else { special(s, op, 1); } return;
    case 0x7: if(is_unary(op)) { modify(s, op & 15, INDEXED, s->y); } else { undefined(s); } return;
    case 0x8:
    case 0x9: inherent(s, op, 1); return;
    case 0xA:
    case 0xB:
    case 0xC:
        if(op == 0xA7 || op == 0xAF) {
            load_far(s, (next24(s) + s->y) & 0xFFFFFF, op == 0xA7);
            return;
        }
        if((op & 15) != 3 && (op & 15) < 14) {
            undefined(s);
            return;
        }
        break;
    case 0x3: undefined(s); return;
    }
    alu(s, op & 15, modes[(op >> 4) - 10], 1);
}

static void prefix9192(stm8_state *s, uint32_t op, int y)
{
    uint32_t v, index = y ? s->y : s->x;
    switch(op >> 4) {
    case 0x3: if(is_unary(op) && !y) { modify(s, op & 15, POINTER_SHORT, 0); } else { undefined(s); } return;
    case 0x6: if(is_unary(op)) { modify(s, op & 15, POINTER_SHORT_INDEXED, index); } else { undefined(s); } return;
    case 0xC: alu(s, op & 15, POINTER_SHORT, y); return;
    case 0xD: alu(s, op & 15, POINTER_SHORT_INDEXED, y); return;
    }
    switch(op) {
    case 0x8D:
        s->cycles = 8;
        v = pointer24(s);
        push16(s, s->pc);
        push(s, s->pc >> 16);
        s->pc = v;
        return;
    case 0xAC: s->cycles = 6; s->pc = pointer24(s); return;
    case 0xA7: s->cycles = 4; load_far(s, (pointer24(s) + index) & 0xFFFFFF, 1); return;
    case 0xAF: s->cycles = 5; load_far(s, (pointer24(s) + index) & 0xFFFFFF, 0); return;
    case 0xBC: s->cycles = 5; load_far(s, pointer24(s), 0); return;
    case 0xBD: s->cycles = 4; load_far(s, pointer24(s), 1); return;
    default: undefined(s); return;
    }
}

void core_init(stm8_state *s, const char *model)
{
    (void)model;
    memset(s, 0, sizeof(*s));
    s->ram_size = 0x400;
    s->stack_top = 0x3FF;
}

void core_reset(stm8_state *s)
{
    s->a = s->x = s->y = 0;
    s->sp = s->stack_top;
    s->cc = STM8_I0 | STM8_I1;
}

uint32_t core_execute(stm8_state *s, uint32_t pc, uint32_t *next, uint32_t *cycles)
{
    uint32_t op;
    s->pc = pc;
    s->cycles = 1;
    s->events = 0;
    op = next8(s);
    s->opcode = op;
    if(op == 0x72 || (op >= 0x90 && op <= 0x92)) {
        uint32_t prefix = op;
        op = next8(s);
        s->opcode = prefix << 8 | op;
        if(prefix == 0x72) {
            prefix72(s, op);
        } else if(prefix == 0x90) {
            prefix90(s, op);
        } else {
            prefix9192(s, op, prefix == 0x91);
        }
    } else {
        plain(s, op);
    }
    s->pc &= 0xFFFFFF;
    *next = s->pc;
    *cycles = s->cycles;
    return s->events;
}

/* bytes after the opcode, by its row and column; the address modes decide it */
static int operand_bytes(uint32_t prefix, uint32_t op)
{
    uint32_t row = op >> 4, n = op & 15;
    if(prefix == 0x72) {
        switch(row) {
        case 0x0: return 3;
        case 0x1: case 0x3: case 0x4: case 0x5: case 0x6: case 0xA: case 0xB: case 0xC: case 0xD: return 2;
        case 0xF: return 1;
        default: return 0;
        }
    }
    if(prefix == 0x91 || prefix == 0x92) {
        return row == 0x8 || row == 0xA || row == 0xB ? 2 : 1;
    }
    if(prefix == 0x90) {
        switch(row) {
        case 0x1: return 2;
        case 0x2: return 1;
        case 0x4: return is_unary(op) ? 2 : 0;
        case 0x6: return is_unary(op) ? 1 : 0;
        case 0xA: return op == 0xA7 || op == 0xAF ? 3 : 2;
        case 0xB: return 1;
        case 0xC: return 2;
        case 0xD: return 2;
        case 0xE: return 1;
        default: return 0;
        }
    }
    switch(row) {
    case 0x0: return n == 1 || n == 2 ? 0 : 1;
    case 0x1: return n == 12 || n == 13 ? 2 : 1;
    case 0x2: return 1;
    case 0x3: return n == 1 || n == 2 || n == 11 ? 2 : n == 5 ? 3 : 1;
    case 0x4: return n == 5 ? 2 : n == 11 ? 1 : 0;
    case 0x5: return n == 5 ? 4 : n == 2 || n == 11 ? 1 : 0;
    case 0x6: return n == 1 || n == 2 || n == 5 ? 0 : 1;
    case 0x7: return n == 11 ? 1 : 0;
    case 0x8: return n == 2 || n == 13 ? 3 : 0;
    case 0x9: return 0;
    case 0xA: return n == 3 || n == 14 ? 2 : n == 7 || n == 12 || n == 15 ? 3 : 1;
    case 0xB: return n == 12 || n == 13 ? 3 : 1;
    case 0xC:
    case 0xD: return 2;
    case 0xE: return 1;
    default: return 0;
    }
}

int core_length(uint32_t pc, int *ends)
{
    uint32_t op = core_fetch8(pc) & 0xFF, prefix = 0;
    int length = 1;
    if(op == 0x72 || (op >= 0x90 && op <= 0x92)) {
        prefix = op;
        op = core_fetch8(pc + 1) & 0xFF;
        length = 2;
    }
    *ends = (op >= 0xC0 && ((op & 15) == 12 || (op & 15) == 13)) || (op >= 0x80 && op <= 0x83) || op == 0x87 || (op >= 0x8D && op <= 0x8F) || op == 0xAC
            || op == 0xAD || (!prefix && op == 0x20);
    return length + operand_bytes(prefix, op);
}

static int rank(uint32_t cc)
{
    uint32_t i = (cc & STM8_I1 ? 2 : 0) | (cc & STM8_I0 ? 1 : 0);
    return i == 3 ? 3 : i == 0 ? 2 : i == 1 ? 1 : 0;
}

/* level: 1 to 3, the software priority; 4 cannot be masked (TLI) */
int core_interrupt(stm8_state *s, int vector, uint32_t level, uint32_t pc, uint32_t *next, uint32_t *cycles)
{
    if((int)level <= rank(s->cc)) {
        return 0;
    }
    s->pc = pc;
    interrupt(s, 0x8000u + 4 * (uint32_t)vector, level >= 3 ? STM8_I0 | STM8_I1 : level == 2 ? 0 : STM8_I0);
    *next = s->pc;
    *cycles = s->cycles;
    return 1;
}

uint32_t core_peek(stm8_state *s, uint32_t address)
{
    (void)s;
    (void)address;
    return 0;
}

void core_poke(stm8_state *s, uint32_t address, uint32_t value)
{
    (void)s;
    (void)address;
    (void)value;
}

void core_set_option(stm8_state *s, uint32_t key, uint32_t value)
{
    if(key == 0) {
        s->ram_size = value;
    } else if(key == 1) {
        s->stack_top = value;
        s->sp = value;
    } else if(key == 2) {
        s->interrupt_line = value;
    }
}
