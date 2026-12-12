/*
 * Motorola/Freescale DSP56300 family core interpreter (see dsp563_core.h).
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include "dsp563_core.h"

#include <string.h>

#define M24 0xFFFFFFull
#define M48 0xFFFFFFFFFFFFull
#define M56 0xFFFFFFFFFFFFFFull

typedef struct ctx {
    dsp563_state *s;
    const dsp563_bus *bus;
    uint32_t op;        /* first word */
    uint32_t pc;        /* address of the instruction */
    uint32_t next;      /* address after the instruction (and its extension word) */
    int jumped;         /* control flow left the sequential path */
    int ext_used;       /* the extension word was consumed */
    uint32_t rsave[8];  /* R0-R7 at the start of the instruction: a stored Rn is the value before its own update */
} ctx;

/* ---------------------------------------------------------------------------------------------------- */
/* helpers */

static inline int32_t s24(uint32_t v) { v &= M24; return (int32_t)(v ^ 0x800000u) - 0x800000; }
static inline int64_t s48(uint64_t v) { v &= M48; return (int64_t)(v ^ 0x800000000000ull) - 0x800000000000ll; }
static inline int64_t s56(uint64_t v) { v &= M56; return (int64_t)(v ^ 0x80000000000000ull) - 0x80000000000000ll; }

static inline uint32_t rd(ctx *c, int space, uint32_t a) { return c->bus->read(c->bus->ctx, space, a & M24) & M24; }
static inline void wr(ctx *c, int space, uint32_t a, uint32_t v) { c->bus->write(c->bus->ctx, space, a & M24, v & M24); }

static uint32_t ext_word(ctx *c)
{
    c->ext_used = 1;
    return rd(c, DSP563_P, c->pc + 1);
}

static inline uint32_t bits(uint32_t op, int hi, int lo) { return (op >> lo) & ((1u << (hi - lo + 1)) - 1); }
static inline uint32_t bit(uint32_t op, int n) { return (op >> n) & 1; }

/* ---------------------------------------------------------------------------------------------------- */
/* accumulators */

static inline int64_t *acc(dsp563_state *s, int d) { return d ? &s->b : &s->a; }
static inline uint32_t acc0(int64_t v) { return (uint32_t)v & M24; }
static inline uint32_t acc1(int64_t v) { return (uint32_t)(v >> 24) & M24; }
static inline uint32_t acc2(int64_t v) { return (uint32_t)(s24((uint32_t)(v >> 48) & 0xFF) & 0xFF) ? (uint32_t)(((int32_t)((int8_t)(v >> 48))) & M24) : 0; }

static inline int64_t from24(uint32_t v) { return (int64_t)s24(v) * (1ll << 24); }          /* into A1, A0 = 0 */
static inline int64_t from48(uint32_t hi, uint32_t lo) { return s48(((uint64_t)(hi & M24) << 24) | (lo & M24)); }

static inline int scaling(dsp563_state *s) { return (s->sr >> 10) & 3; }

/* Data shifter/limiter: an accumulator read onto the XDB/YDB as one 24-bit word. */
static void update_s_bit(dsp563_state *s, int64_t v)
{
    int b;
    switch(scaling(s)) {
    case 0: b = 46; break;
    case 1: b = 47; break;
    case 2: b = 45; break;
    default: return;
    }
    if(((v >> b) ^ (v >> (b - 1))) & 1) {
        s->sr |= SR_S;
    }
}

static int64_t scaled(dsp563_state *s, int64_t v)
{
    switch(scaling(s)) {
    case 1: return v >> 1;
    case 2: return v * 2;
    default: return v;
    }
}

static uint32_t acc_read24(dsp563_state *s, int64_t v)
{
    update_s_bit(s, v);
    int64_t t = scaled(s, v);
    if(t > (int64_t)0x7FFFFFFFFFFFll) {
        s->sr |= SR_L;
        return 0x7FFFFF;
    }
    if(t < -(int64_t)0x800000000000ll) {
        s->sr |= SR_L;
        return 0x800000;
    }
    return (uint32_t)(t >> 24) & M24;
}

static void acc_read48(dsp563_state *s, int64_t v, uint32_t *hi, uint32_t *lo)
{
    update_s_bit(s, v);
    int64_t t = scaled(s, v);
    if(t > (int64_t)0x7FFFFFFFFFFFll) {
        s->sr |= SR_L;
        *hi = 0x7FFFFF; *lo = 0xFFFFFF;
        return;
    }
    if(t < -(int64_t)0x800000000000ll) {
        s->sr |= SR_L;
        *hi = 0x800000; *lo = 0;
        return;
    }
    *hi = (uint32_t)(t >> 24) & M24;
    *lo = (uint32_t)t & M24;
}

/* ---------------------------------------------------------------------------------------------------- */
/* condition codes */

static void set_flag(dsp563_state *s, uint32_t f, int on) { if(on) s->sr |= f; else s->sr &= ~f; }

static void flags_eunz(dsp563_state *s, int64_t r)
{
    int top, u_hi;
    switch(scaling(s)) {
    case 1: top = 48; u_hi = 48; break;
    case 2: top = 46; u_hi = 46; break;
    default: top = 47; u_hi = 47; break;
    }
    int64_t ext = r >> top;
    set_flag(s, SR_E, !(ext == 0 || ext == -1));
    set_flag(s, SR_U, !(((r >> u_hi) ^ (r >> (u_hi - 1))) & 1));
    set_flag(s, SR_N, r < 0);
    set_flag(s, SR_Z, (r & (int64_t)M56) == 0);
}

/* v: overflow out of 56 bits */
static void flags_v(dsp563_state *s, int v)
{
    set_flag(s, SR_V, v);
    if(v) {
        s->sr |= SR_L;
    }
}

/* the 24-bit logic results on D1 */
static void flags_logic(dsp563_state *s, uint32_t d1)
{
    set_flag(s, SR_N, (d1 >> 23) & 1);
    set_flag(s, SR_Z, (d1 & M24) == 0);
    s->sr &= ~SR_V;
}

static int cond(dsp563_state *s, uint32_t cc)
{
    uint32_t sr = s->sr;
    int c = sr & SR_C ? 1 : 0, v = sr & SR_V ? 1 : 0, z = sr & SR_Z ? 1 : 0, n = sr & SR_N ? 1 : 0;
    int u = sr & SR_U ? 1 : 0, e = sr & SR_E ? 1 : 0, l = sr & SR_L ? 1 : 0;
    int r;
    switch(cc & 7) {
    case 0: r = !c; break;                         /* CC / CS */
    case 1: r = !(n ^ v); break;                   /* GE / LT */
    case 2: r = !z; break;                         /* NE / EQ */
    case 3: r = !n; break;                         /* PL / MI */
    case 4: r = !(z | (!u & !e)); break;           /* NN / NR */
    case 5: r = !e; break;                         /* EC / ES */
    case 6: r = !l; break;                         /* LC / LS */
    default: r = !(z | (n ^ v)); break;            /* GT / LE */
    }
    return (cc & 8) ? !r : r;
}

/* ---------------------------------------------------------------------------------------------------- */
/* 56-bit arithmetic */

static int64_t add56(dsp563_state *s, int64_t d, int64_t src, int carry_in, int set_c)
{
    uint64_t ud = (uint64_t)d & M56, us = (uint64_t)src & M56;
    uint64_t sum = ud + us + (uint64_t)carry_in;
    int64_t r = s56(sum);
    int v = (int)((((ud ^ sum) & (us ^ sum)) >> 55) & 1);
    if(set_c) {
        set_flag(s, SR_C, (sum >> 56) & 1);
    }
    flags_v(s, v);
    flags_eunz(s, r);
    return r;
}

static int64_t sub56(dsp563_state *s, int64_t d, int64_t src, int borrow_in, int set_c)
{
    uint64_t ud = (uint64_t)d & M56, us = (uint64_t)src & M56;
    uint64_t diff = ud - us - (uint64_t)borrow_in;
    int64_t r = s56(diff);
    int v = (int)((((ud ^ us) & (ud ^ diff)) >> 55) & 1);
    if(set_c) {
        set_flag(s, SR_C, (diff >> 56) & 1);
    }
    flags_v(s, v);
    flags_eunz(s, r);
    return r;
}

static int64_t round56(dsp563_state *s, int64_t d)
{
    int pos;
    switch(scaling(s)) {
    case 1: pos = 24; break;
    case 2: pos = 22; break;
    default: pos = 23; break;
    }
    uint64_t ud = (uint64_t)d & M56;
    uint64_t half = 1ull << pos;
    uint64_t low_mask = (half << 1) - 1;          /* bits pos..0 */
    uint64_t r = ud + half;
    if(!(s->sr & SR_RM) && (ud & low_mask) == half) {
        r &= ~(half << 1);                         /* convergent: a tie rounds to even */
    }
    r &= ~low_mask;
    r &= M56;
    int v = (int)(((~ud & r) >> 55) & 1) && !((ud >> 55) & 1);
    flags_v(s, v);
    int64_t res = s56(r);
    flags_eunz(s, res);
    return res;
}

/* signed 24x24 fractional product, 48 bits in a 56-bit accumulator */
static int64_t product(uint32_t a, uint32_t b)
{
    return (int64_t)s24(a) * (int64_t)s24(b) * 2;
}

/* ---------------------------------------------------------------------------------------------------- */
/* registers by encoding */

/* six-bit encoding of all on-chip registers (Table 12-14); returns 0 when reserved */
static int reg_read(ctx *c, uint32_t code, uint32_t *out)
{
    dsp563_state *s = c->s;
    code &= 0x3F;
    switch(code >> 3) {
    case 0:
        switch(code) {
        case 4: *out = s->x0; return 1;
        case 5: *out = s->x1; return 1;
        case 6: *out = s->y0; return 1;
        case 7: *out = s->y1; return 1;
        }
        return 0;
    case 1:
        switch(code & 7) {
        case 0: *out = acc0(s->a); return 1;
        case 1: *out = acc0(s->b); return 1;
        case 2: *out = (uint32_t)((int32_t)(int8_t)(s->a >> 48)) & M24; return 1;
        case 3: *out = (uint32_t)((int32_t)(int8_t)(s->b >> 48)) & M24; return 1;
        case 4: *out = acc1(s->a); return 1;
        case 5: *out = acc1(s->b); return 1;
        case 6: *out = acc_read24(s, s->a); return 1;
        case 7: *out = acc_read24(s, s->b); return 1;
        }
        return 0;
    case 2: *out = c->rsave[code & 7]; return 1;
    case 3: *out = s->n[code & 7]; return 1;
    case 4: *out = s->m[code & 7]; return 1;
    case 5:
        if((code & 7) == 2) { *out = s->ep; return 1; }
        return 0;
    case 6:
        if((code & 7) == 0) { *out = s->vba; return 1; }
        if((code & 7) == 1) { *out = s->sc; return 1; }
        return 0;
    default:
        switch(code & 7) {
        case 0: *out = s->sz; return 1;
        case 1: *out = s->sr; return 1;
        case 2: *out = s->omr; return 1;
        case 3: *out = s->sp; return 1;
        case 4:                                    /* reading SSH pops the stack */
            *out = s->ssh[s->sp & 15];
            s->sp = (s->sp - 1) & 0x3F;
            return 1;
        case 5: *out = s->ssl[s->sp & 15]; return 1;
        case 6: *out = s->la; return 1;
        default: *out = s->lc; return 1;
        }
    }
}

static int reg_write(ctx *c, uint32_t code, uint32_t v)
{
    dsp563_state *s = c->s;
    v &= M24;
    code &= 0x3F;
    switch(code >> 3) {
    case 0:
        switch(code) {
        case 4: s->x0 = v; return 1;
        case 5: s->x1 = v; return 1;
        case 6: s->y0 = v; return 1;
        case 7: s->y1 = v; return 1;
        }
        return 0;
    case 1:
        switch(code & 7) {
        case 0: s->a = s56(((uint64_t)s->a & ~(uint64_t)M24) | v); return 1;
        case 1: s->b = s56(((uint64_t)s->b & ~(uint64_t)M24) | v); return 1;
        case 2: s->a = s56(((uint64_t)s->a & M48) | ((uint64_t)(v & 0xFF) << 48)); return 1;
        case 3: s->b = s56(((uint64_t)s->b & M48) | ((uint64_t)(v & 0xFF) << 48)); return 1;
        case 4: s->a = s56((((uint64_t)s->a & ~(M24 << 24)) | ((uint64_t)v << 24))); return 1;
        case 5: s->b = s56((((uint64_t)s->b & ~(M24 << 24)) | ((uint64_t)v << 24))); return 1;
        case 6: s->a = from24(v); return 1;
        case 7: s->b = from24(v); return 1;
        }
        return 0;
    case 2: s->r[code & 7] = v; return 1;
    case 3: s->n[code & 7] = v; return 1;
    case 4: s->m[code & 7] = v; return 1;
    case 5:
        if((code & 7) == 2) { s->ep = v; return 1; }
        return 0;
    case 6:
        if((code & 7) == 0) { s->vba = v & ~0xFFu; return 1; }
        if((code & 7) == 1) { s->sc = v & 0x1F; return 1; }
        return 0;
    default:
        switch(code & 7) {
        case 0: s->sz = v; return 1;
        case 1: s->sr = v; return 1;
        case 2: s->omr = v; return 1;
        case 3: s->sp = v & 0x3F; return 1;
        case 4:                                    /* writing SSH pushes */
            s->sp = (s->sp + 1) & 0x3F;
            s->ssh[s->sp & 15] = v;
            return 1;
        case 5: s->ssl[s->sp & 15] = v; return 1;
        case 6: s->la = v; return 1;
        default: s->lc = v; return 1;
        }
    }
}

/* five-bit register encoding 1 (parallel moves): X0..Y1, A0.., R, N */
static uint32_t five_to_six(uint32_t d)
{
    d &= 0x1F;
    if(d < 0x10) {
        return d;                                  /* 0001DD and 001DDD codes coincide with the six-bit ones */
    }
    return (d & 0x08) ? (0x18 | (d & 7)) : (0x10 | (d & 7));   /* 11nnn -> N, 10rrr -> R */
}

/* MOVEC five-bit encoding 2 */
static uint32_t movec_to_six(uint32_t d)
{
    d &= 0x1F;
    if(d < 8) return 0x20 | d;                     /* M0..M7 */
    switch(d) {
    case 0x0A: return 0x2A;                        /* EP */
    case 0x10: return 0x30;                        /* VBA */
    case 0x11: return 0x31;                        /* SC */
    default:
        if(d >= 0x18) return 0x38 | (d & 7);       /* SZ SR OMR SP SSH SSL LA LC */
        return 0xFF;
    }
}

/* data ALU source registers in their alignment, as a 56-bit value */
static int64_t src_jj(dsp563_state *s, uint32_t jj)     /* X0 Y0 X1 Y1 */
{
    switch(jj & 3) {
    case 0: return from24(s->x0);
    case 1: return from24(s->y0);
    case 2: return from24(s->x1);
    default: return from24(s->y1);
    }
}

static uint32_t reg_jj24(dsp563_state *s, uint32_t jj)
{
    switch(jj & 3) {
    case 0: return s->x0;
    case 1: return s->y0;
    case 2: return s->x1;
    default: return s->y1;
    }
}

static uint32_t reg_qq(dsp563_state *s, uint32_t qq)     /* X0 Y0 X1 Y1 (multiply operand encoding 3) */
{
    return reg_jj24(s, qq);
}

static uint32_t reg_QQ(dsp563_state *s, uint32_t qq)     /* Y1 X0 Y0 X1 */
{
    switch(qq & 3) {
    case 0: return s->y1;
    case 1: return s->x0;
    case 2: return s->y0;
    default: return s->x1;
    }
}

static void mul_QQQ(dsp563_state *s, uint32_t q, uint32_t *a, uint32_t *b)
{
    switch(q & 7) {
    case 0: *a = s->x0; *b = s->x0; break;
    case 1: *a = s->y0; *b = s->y0; break;
    case 2: *a = s->x1; *b = s->x0; break;
    case 3: *a = s->y1; *b = s->y0; break;
    case 4: *a = s->x0; *b = s->y1; break;
    case 5: *a = s->y0; *b = s->x0; break;
    case 6: *a = s->x1; *b = s->y0; break;
    default: *a = s->y1; *b = s->x1; break;
    }
}

static void mul_QQQQ(dsp563_state *s, uint32_t q, uint32_t *a, uint32_t *b)
{
    static const uint8_t pairs[16][2] = {
        {0, 0}, {1, 1}, {2, 0}, {3, 1}, {0, 3}, {1, 0}, {2, 1}, {3, 2},
        {2, 2}, {3, 3}, {0, 2}, {1, 3}, {3, 0}, {0, 1}, {1, 2}, {2, 3},
    };                                             /* 0 X0, 1 Y0, 2 X1, 3 Y1 */
    uint32_t r[4] = { s->x0, s->y0, s->x1, s->y1 };
    *a = r[pairs[q & 15][0]];
    *b = r[pairs[q & 15][1]];
}

/* ---------------------------------------------------------------------------------------------------- */
/* address generation unit */

static uint32_t reverse24(uint32_t v)
{
    uint32_t out = 0;
    for(int i = 0; i < 24; i++) {
        out |= ((v >> i) & 1) << (23 - i);
    }
    return out;
}

/* Rn update by delta (+-1 or +-Nn) under the modifier Mn */
static uint32_t agu_add(dsp563_state *s, int rn, uint32_t r, int32_t delta, int by_n)
{
    uint32_t m = s->m[rn] & M24;
    r &= M24;
    if(m == M24) {
        return (r + (uint32_t)delta) & M24;
    }
    if(m == 0) {                                   /* reverse-carry: add or subtract Nn (as a raw word) bit-reversed */
        int sub;
        uint32_t mag;
        if(by_n == 2) {                            /* a displacement: reverse-carry add, or subtract its magnitude */
            sub = delta < 0;
            mag = (uint32_t)(sub ? -(int64_t)delta : delta) & M24;
        } else if(by_n) {
            sub = by_n < 0;
            mag = s->n[rn] & M24;
        } else {
            sub = delta < 0;
            mag = 1;
        }
        uint32_t rr = reverse24(r), nn = reverse24(mag);
        return reverse24((sub ? rr - nn : rr + nn) & M24);
    }
    if((m & 0xFF8000) == 0) {                      /* modulo M+1: one wrap correction */
        uint32_t modulus = m + 1;
        uint32_t size = 1;
        while(size < modulus) size <<= 1;
        uint32_t base = r & ~(size - 1) & M24;
        if(by_n && delta != 0 && ((uint32_t)(delta < 0 ? -delta : delta) % size) == 0) {
            return (r + (uint32_t)delta) & M24;    /* Nn a multiple of the block size: linear */
        }
        if(delta == 0) {
            return r;
        }
        int64_t off = (int64_t)(r - base) + delta;
        if(off >= (int64_t)modulus) off -= modulus;
        else if(off < 0) off += modulus;
        return (base + (uint32_t)off) & M24;
    }
    if((m & 0xFFC000) == 0x008000) {               /* multiple wrap-around modulo 2^k */
        uint32_t mask = m & 0x3FFF;
        return ((r & ~mask) | ((r + (uint32_t)delta) & mask)) & M24;
    }
    return (r + (uint32_t)delta) & M24;            /* reserved modifiers: linear */
}

/* effective address of MMMRRR (Encoding 1); sets *imm when the mode is immediate data */
static uint32_t ea(ctx *c, uint32_t mmmrrr, int *imm)
{
    dsp563_state *s = c->s;
    uint32_t mode = (mmmrrr >> 3) & 7, rn = mmmrrr & 7;
    uint32_t r = s->r[rn];
    int32_t n = s24(s->n[rn]);
    if(imm) *imm = 0;
    switch(mode) {
    case 0: s->r[rn] = agu_add(s, rn, r, -n, -1); return r;
    case 1: s->r[rn] = agu_add(s, rn, r, n, 1); return r;
    case 2: s->r[rn] = agu_add(s, rn, r, -1, 0); return r;
    case 3: s->r[rn] = agu_add(s, rn, r, 1, 0); return r;
    case 4: return r;
    case 5: return agu_add(s, rn, r, n, 1);
    case 7: s->r[rn] = agu_add(s, rn, r, -1, 0); return s->r[rn];
    default:
        if(rn == 4) {
            if(imm) *imm = 1;
        }
        return ext_word(c);                        /* 110000 absolute, 110100 immediate */
    }
}

/* ---------------------------------------------------------------------------------------------------- */
/* system stack */

static void push(dsp563_state *s, uint32_t hi, uint32_t lo)
{
    s->sp = (s->sp + 1) & 0x3F;
    if((s->sp & 0x1F) == 0x10) {
        s->sp |= 0x20;                             /* UF/SE: stack overflow */
        s->exception = DSP563_EXC_STACK;
    }
    s->ssh[s->sp & 15] = hi & M24;
    s->ssl[s->sp & 15] = lo & M24;
    s->sz = s->sz;
}

static void pop(dsp563_state *s, uint32_t *hi, uint32_t *lo)
{
    if(hi) *hi = s->ssh[s->sp & 15];
    if(lo) *lo = s->ssl[s->sp & 15];
    if((s->sp & 0xF) == 0) {
        s->exception = DSP563_EXC_STACK;
    }
    s->sp = (s->sp - 1) & 0x3F;
}

/* ---------------------------------------------------------------------------------------------------- */
/* parallel moves: sources are read first, the ALU runs, then destinations are written */

typedef struct pmove {
    int count;
    struct {
        int kind;          /* 1 register (six-bit code), 2 memory, 3 long register pair, 4 accumulator AB/BA */
        uint32_t code;
        int space;
        uint32_t addr;
        uint32_t v, v2;
    } w[2];
} pmove;

static void pm_reg(pmove *p, uint32_t code, uint32_t v)
{
    p->w[p->count].kind = 1;
    p->w[p->count].code = code;
    p->w[p->count].v = v;
    p->w[p->count].v2 = 0;
    p->count++;
}

static void pm_mem(pmove *p, int space, uint32_t addr, uint32_t v)
{
    p->w[p->count].kind = 2;
    p->w[p->count].space = space;
    p->w[p->count].addr = addr;
    p->w[p->count].v = v;
    p->w[p->count].v2 = 0;
    p->count++;
}

/* immediate short data placement: left-aligned for the data ALU, right-aligned elsewhere */
static uint32_t imm8_for(uint32_t code, uint32_t i)
{
    i &= 0xFF;
    if(code >= 4 && code <= 7) return i << 16;               /* X0 X1 Y0 Y1 */
    if(code == 0x0E || code == 0x0F) return i << 16;         /* A, B */
    return i;
}

static int long_read(ctx *c, uint32_t lll, uint32_t *hi, uint32_t *lo)
{
    dsp563_state *s = c->s;
    switch(lll & 7) {
    case 0: *hi = acc1(s->a); *lo = acc0(s->a); return 1;    /* A10 */
    case 1: *hi = acc1(s->b); *lo = acc0(s->b); return 1;    /* B10 */
    case 2: *hi = s->x1; *lo = s->x0; return 1;               /* X */
    case 3: *hi = s->y1; *lo = s->y0; return 1;               /* Y */
    case 4: acc_read48(s, s->a, hi, lo); return 1;            /* A */
    case 5: acc_read48(s, s->b, hi, lo); return 1;            /* B */
    case 6: *hi = acc_read24(s, s->a); *lo = acc_read24(s, s->b); return 1;   /* AB */
    default: *hi = acc_read24(s, s->b); *lo = acc_read24(s, s->a); return 1;  /* BA */
    }
}

static void long_write(dsp563_state *s, uint32_t lll, uint32_t hi, uint32_t lo)
{
    switch(lll & 7) {
    case 0: s->a = s56(((uint64_t)s->a & ~M48) | ((uint64_t)hi << 24) | lo); break;
    case 1: s->b = s56(((uint64_t)s->b & ~M48) | ((uint64_t)hi << 24) | lo); break;
    case 2: s->x1 = hi; s->x0 = lo; break;
    case 3: s->y1 = hi; s->y0 = lo; break;
    case 4: s->a = from48(hi, lo); break;
    case 5: s->b = from48(hi, lo); break;
    case 6: s->a = from24(hi); s->b = from24(lo); break;
    default: s->b = from24(hi); s->a = from24(lo); break;
    }
}

/* Decode the move field (bits 23..8) and perform the reads; returns 0 for an illegal encoding. */
static int pmove_prepare(ctx *c, pmove *p)
{
    dsp563_state *s = c->s;
    uint32_t op = c->op;
    uint32_t f = op >> 8;            /* 16-bit move field */
    p->count = 0;

    if((op & 0xFE4000) == 0x080000) {             /* X:R class II (bit 15 = 0) and R:Y class II */
        int d = bit(op, 16);
        int ry = bit(op, 15);
        int imm;
        uint32_t a = ea(c, bits(op, 13, 8), &imm);
        uint32_t accv = acc_read24(s, *acc(s, d));
        if(!ry) {                                   /* A -> X:ea, X0 -> A */
            pm_mem(p, DSP563_X, a, accv);
            pm_reg(p, d ? 0x0F : 0x0E, s->x0);
        } else {                                    /* Y0 -> A, A -> Y:ea */
            pm_reg(p, d ? 0x0F : 0x0E, s->y0);
            pm_mem(p, DSP563_Y, a, accv);
        }
        return 1;
    }
    uint32_t top = f >> 12;
    if(top >= 8) {                                  /* XY: 1wmm eeff WrrM MRRR */
        uint32_t ee = bits(op, 19, 18), ff = bits(op, 17, 16);
        int wx = bit(op, 15), wy = bit(op, 22);
        uint32_t xmm = bits(op, 12, 11), xrn = bits(op, 10, 8);
        uint32_t ymm = bits(op, 21, 20), yrn = bits(op, 14, 13) | ((xrn & 4) ? 0 : 4);
        static const uint8_t xm_mode[4] = { 4, 1, 2, 3 };    /* (Rn) (Rn)+Nn (Rn)- (Rn)+ */
        uint32_t xa = ea(c, (xm_mode[xmm] << 3) | xrn, NULL);
        uint32_t ya = ea(c, (xm_mode[ymm] << 3) | yrn, NULL);
        static const uint8_t xregs[4] = { 0x04, 0x05, 0x0E, 0x0F };   /* X0 X1 A B */
        static const uint8_t yregs[4] = { 0x06, 0x07, 0x0E, 0x0F };   /* Y0 Y1 A B */
        if(wx) {
            pm_reg(p, xregs[ee], rd(c, DSP563_X, xa));
        } else {
            uint32_t v; reg_read(c, xregs[ee], &v);
            pm_mem(p, DSP563_X, xa, v);
        }
        if(wy) {
            pm_reg(p, yregs[ff], rd(c, DSP563_Y, ya));
        } else {
            uint32_t v; reg_read(c, yregs[ff], &v);
            pm_mem(p, DSP563_Y, ya, v);
        }
        return 1;
    }
    switch(top) {
    case 0:
        if((f & 0xFF00) == 0x0000) {
            return 1;                                /* only when bits 15..8 are a non-parallel opcode */
        }
        return 0;
    case 1: {                                       /* X:R class I (0001 ffdF W0) and R:Y class I (0001 deff W1) */
        int w = bit(op, 15);
        int imm;
        uint32_t a = ea(c, bits(op, 13, 8), &imm);
        if(!bit(op, 14)) {                          /* X:R: S1/D1 (ff) with X:ea; S2 (d: A/B) -> D2 (F: Y0/Y1) */
            static const uint8_t xr[4] = { 0x04, 0x05, 0x0E, 0x0F };
            uint32_t ff = bits(op, 19, 18);
            int d = bit(op, 17), F = bit(op, 16);
            uint32_t s2 = acc_read24(s, *acc(s, d));
            if(w) {
                pm_reg(p, xr[ff], imm ? a : rd(c, DSP563_X, a));
            } else {
                uint32_t v; reg_read(c, xr[ff], &v);
                pm_mem(p, DSP563_X, a, v);
            }
            pm_reg(p, F ? 0x07 : 0x06, s2);
        } else {                                    /* R:Y: S1 (d: A/B) -> D1 (e: X0/X1); S2/D2 (ff) with Y:ea */
            static const uint8_t yr[4] = { 0x06, 0x07, 0x0E, 0x0F };
            int d = bit(op, 19), e = bit(op, 18);
            uint32_t ff = bits(op, 17, 16);
            uint32_t s1 = acc_read24(s, *acc(s, d));
            if(w) {
                pm_reg(p, yr[ff], imm ? a : rd(c, DSP563_Y, a));
            } else {
                uint32_t v; reg_read(c, yr[ff], &v);
                pm_mem(p, DSP563_Y, a, v);
            }
            pm_reg(p, e ? 0x05 : 0x04, s1);
        }
        return 1;
    }
    case 2: {
        if((f & 0xFFE0) == 0x2000) {                /* 0010 0000 000x xxxx: no move / IFcc forms handled outside */
            if((f & 0xFF) == 0) return 1;
            return 0;
        }
        if((f & 0xFFE0) == 0x2040) {                /* U: 0010 0000 010M MRRR */
            uint32_t mm = bits(op, 12, 11);
            static const uint8_t mode[4] = { 0, 1, 2, 3 };
            ea(c, (mode[mm] << 3) | bits(op, 10, 8), NULL);
            return 1;
        }
        if((f & 0xFC00) == 0x2000) {                /* R: 0010 00ee eeed dddd */
            uint32_t src = five_to_six(bits(op, 17, 13)), dst = five_to_six(bits(op, 12, 8));
            uint32_t v;
            if(!reg_read(c, src, &v)) return 0;
            pm_reg(p, dst, v);
            return 1;
        }
        /* I: 001d dddd iiii iiii */
        uint32_t dst = five_to_six(bits(op, 20, 16));
        pm_reg(p, dst, imm8_for(dst, bits(op, 15, 8)));
        return 1;
    }
    case 3: {                                       /* I with d4 = 1 */
        uint32_t dst = five_to_six(bits(op, 20, 16));
        pm_reg(p, dst, imm8_for(dst, bits(op, 15, 8)));
        return 1;
    }
    default: {                                      /* 01dd xddd: X/Y moves and L moves */
        int w = bit(op, 15);
        uint32_t a;
        int imm = 0;
        if(bit(op, 14)) {
            a = ea(c, bits(op, 13, 8), &imm);
        } else {
            a = bits(op, 13, 8);                    /* absolute short */
        }
        if((f & 0xF400) == 0x4000) {                /* L: 0100 L0LL */
            uint32_t lll = (bit(op, 19) << 2) | bits(op, 17, 16);
            if(imm) {
                return 0;                           /* L: only memory alterable modes */
            }
            if(w) {
                uint32_t hi = imm ? a : rd(c, DSP563_X, a);
                uint32_t lo = imm ? a : rd(c, DSP563_Y, a);
                p->w[p->count].kind = 3; p->w[p->count].code = lll;
                p->w[p->count].v = hi; p->w[p->count].v2 = lo; p->count++;
            } else {
                uint32_t hi, lo;
                long_read(c, lll, &hi, &lo);
                pm_mem(p, DSP563_X, a, hi);
                pm_mem(p, DSP563_Y, a, lo);
            }
            return 1;
        }
        uint32_t reg = five_to_six((bits(op, 21, 20) << 3) | bits(op, 18, 16));
        int space = bit(op, 19) ? DSP563_Y : DSP563_X;
        if(w) {
            pm_reg(p, reg, imm ? a : rd(c, space, a));
        } else {
            uint32_t v;
            if(!reg_read(c, reg, &v)) return 0;
            pm_mem(p, space, a, v);
        }
        return 1;
    }
    }
}

static void pmove_commit(ctx *c, pmove *p)
{
    for(int i = 0; i < p->count; i++) {
        switch(p->w[i].kind) {
        case 1: reg_write(c, p->w[i].code, p->w[i].v); break;
        case 2: wr(c, p->w[i].space, p->w[i].addr, p->w[i].v); break;
        case 3: long_write(c->s, p->w[i].code, p->w[i].v & M24, p->w[i].v2 & M24); break;
        }
    }
}

/* ---------------------------------------------------------------------------------------------------- */
/* data ALU operations of the parallel instructions (opcode byte = bits 7..0) */

static void alu_multiply(ctx *c, uint32_t opb)
{
    dsp563_state *s = c->s;
    uint32_t a, b;
    mul_QQQ(s, (opb >> 4) & 7, &a, &b);
    int d = (opb >> 3) & 1, neg = (opb >> 2) & 1, accum = (opb >> 1) & 1, rnd = opb & 1;
    int64_t p = product(a, b);
    if(neg) p = -p;
    int64_t *D = acc(s, d);
    int64_t r;
    if(accum) {
        uint32_t keepc = s->sr & SR_C;
        r = add56(s, *D, p, 0, 0);
        s->sr = (s->sr & ~SR_C) | keepc;
    } else {
        r = s56((uint64_t)p);
        flags_v(s, 0);
        flags_eunz(s, r);
    }
    if(rnd) {
        int v = (s->sr & SR_V) != 0;
        r = round56(s, r);
        if(v) flags_v(s, 1);
    }
    *D = r;
}

static int alu_parallel(ctx *c, uint32_t opb)
{
    dsp563_state *s = c->s;
    if(opb & 0x80) {
        alu_multiply(c, opb);
        return 1;
    }
    uint32_t jjj = (opb >> 4) & 7, kkk = opb & 7;
    int d = (opb >> 3) & 1;
    int64_t *D = acc(s, d);
    int64_t other = *acc(s, !d);
    if(jjj == 0) {
        switch(kkk) {
        case 0: return d == 0;                                        /* MOVE (00001000 reserved) */
        case 1: *D = other; return 1;                                 /* TFR B,A */
        case 2: *D = add56(s, *D >> 1, other, 0, 1); return 1;        /* ADDR */
        case 3: flags_eunz(s, *D); s->sr &= ~SR_V; return 1;          /* TST: C unchanged */
        case 5: sub56(s, *D, other, 0, 1); return 1;                  /* CMP */
        case 6: *D = sub56(s, *D >> 1, other, 0, 1); return 1;        /* SUBR */
        case 7: {                                                     /* CMPM */
            int64_t x = *D < 0 ? -*D : *D, y = other < 0 ? -other : other;
            sub56(s, s56((uint64_t)x), s56((uint64_t)y), 0, 1);
            return 1;
        }
        default: return 0;
        }
    }
    if(jjj == 1) {
        switch(kkk) {
        case 0: *D = add56(s, *D, other, 0, 1); return 1;             /* ADD */
        case 1: { uint32_t k = s->sr & SR_C; *D = round56(s, *D); s->sr = (s->sr & ~SR_C) | k; return 1; }
        case 2: {                                                     /* ADDL: 2D + S */
            int64_t two = s56((uint64_t)*D << 1);
            int vshift = ((*D >> 55) ^ (*D >> 54)) & 1;
            *D = add56(s, two, other, 0, 1);
            if(vshift) flags_v(s, 1);
            return 1;
        }
        case 3:                                                       /* CLR */
            *D = 0;
            s->sr &= ~(SR_E | SR_N | SR_V);
            s->sr |= SR_U | SR_Z;
            return 1;
        case 4: *D = sub56(s, *D, other, 0, 1); return 1;             /* SUB */
        case 5: {                                                     /* MAX (D=1) / MAXM (D=0): A vs B */
            int64_t A = s->a, B = s->b;
            int64_t ca = d ? A : (A < 0 ? -A : A), cb = d ? B : (B < 0 ? -B : B);
            int take = (cb - ca) <= 0;
            if(take) s->b = A;
            set_flag(s, SR_C, !take);
            return 1;
        }
        case 6: {                                                     /* SUBL: 2D - S */
            int64_t two = s56((uint64_t)*D << 1);
            int vshift = ((*D >> 55) ^ (*D >> 54)) & 1;
            *D = sub56(s, two, other, 0, 1);
            if(vshift) flags_v(s, 1);
            return 1;
        }
        default: {                                                    /* NOT */
            uint32_t d1 = ~acc1(*D) & M24;
            *D = s56(((uint64_t)*D & ~(M24 << 24)) | ((uint64_t)d1 << 24));
            flags_logic(s, d1);
            return 1;
        }
        }
    }
    if(jjj == 2 || jjj == 3) {
        int y = jjj == 3;
        if(kkk == 0 || kkk == 1 || kkk == 4 || kkk == 5) {             /* ADD/ADC/SUB/SBC with X or Y */
            int64_t src = y ? from48(s->y1, s->y0) : from48(s->x1, s->x0);
            int carry = (s->sr & SR_C) ? 1 : 0;
            switch(kkk) {
            case 0: *D = add56(s, *D, src, 0, 1); break;
            case 1: *D = add56(s, *D, src, carry, 1); break;
            case 4: *D = sub56(s, *D, src, 0, 1); break;
            default: *D = sub56(s, *D, src, carry, 1); break;
            }
            return 1;
        }
        switch(kkk) {
        case 2:
            if(!y) {                                                  /* ASR */
                set_flag(s, SR_C, *D & 1);
                *D = *D >> 1;
                flags_v(s, 0); s->sr &= ~SR_V;
                flags_eunz(s, *D);
            } else {                                                  /* ASL */
                set_flag(s, SR_C, (*D >> 55) & 1);
                int v = ((*D >> 55) ^ (*D >> 54)) & 1;
                *D = s56((uint64_t)*D << 1);
                flags_v(s, v);
                flags_eunz(s, *D);
            }
            return 1;
        case 3: {                                                     /* LSR / LSL on D1 */
            uint32_t d1 = acc1(*D);
            if(!y) {
                set_flag(s, SR_C, d1 & 1);
                d1 >>= 1;
            } else {
                set_flag(s, SR_C, (d1 >> 23) & 1);
                d1 = (d1 << 1) & M24;
            }
            *D = s56(((uint64_t)*D & ~(M24 << 24)) | ((uint64_t)d1 << 24));
            flags_logic(s, d1);
            return 1;
        }
        case 6:
            if(!y) {                                                  /* ABS */
                int64_t r = *D < 0 ? -*D : *D;
                int v = r == (int64_t)-0x80000000000000ll || s56((uint64_t)r) != r;
                *D = s56((uint64_t)r);
                flags_v(s, v);
                flags_eunz(s, *D);
            } else {                                                  /* NEG */
                *D = sub56(s, 0, *D, 0, 0);
            }
            return 1;
        default: {                                                    /* ROR / ROL on D1 through C */
            uint32_t d1 = acc1(*D), cin = (s->sr & SR_C) ? 1 : 0;
            if(!y) {
                set_flag(s, SR_C, d1 & 1);
                d1 = (d1 >> 1) | (cin << 23);
            } else {
                set_flag(s, SR_C, (d1 >> 23) & 1);
                d1 = ((d1 << 1) | cin) & M24;
            }
            *D = s56(((uint64_t)*D & ~(M24 << 24)) | ((uint64_t)d1 << 24));
            flags_logic(s, d1);
            return 1;
        }
        }
    }
    /* JJJ = 1xx: source X0 Y0 X1 Y1 */
    static const uint8_t jmap[4] = { 0, 1, 2, 3 };   /* 100 X0, 101 Y0, 110 X1, 111 Y1 */
    uint32_t jj = jmap[jjj & 3];
    int64_t src = src_jj(s, jj);
    uint32_t s24v = reg_jj24(s, jj);
    switch(kkk) {
    case 0: *D = add56(s, *D, src, 0, 1); return 1;                   /* ADD */
    case 1: *D = src; return 1;                                       /* TFR */
    case 2: case 3: case 6: {                                         /* OR EOR AND on D1 */
        uint32_t d1 = acc1(*D);
        d1 = kkk == 2 ? (d1 | s24v) : kkk == 3 ? (d1 ^ s24v) : (d1 & s24v);
        *D = s56(((uint64_t)*D & ~(M24 << 24)) | ((uint64_t)d1 << 24));
        flags_logic(s, d1);
        return 1;
    }
    case 4: *D = sub56(s, *D, src, 0, 1); return 1;                   /* SUB */
    case 5: sub56(s, *D, src, 0, 1); return 1;                        /* CMP */
    default: {                                                        /* CMPM */
        int64_t x = *D < 0 ? -*D : *D, y = src < 0 ? -src : src;
        sub56(s, s56((uint64_t)x), s56((uint64_t)y), 0, 1);
        return 1;
    }
    }
}

/* ---------------------------------------------------------------------------------------------------- */
/* non-parallel instruction table */

typedef int (*handler)(ctx *c);

typedef struct entry {
    const char *pattern;      /* 24 characters, MSB first: 0/1 fixed, letters are fields */
    const char *name;
    handler fn;
    uint32_t mask, value;
    int words;                /* 2 when the instruction always has an extension word */
} entry;

/* field extraction by letter */
static uint32_t fld(const entry *e, uint32_t op, char letter)
{
    uint32_t v = 0;
    for(int i = 0; i < 24; i++) {
        if(e->pattern[i] == letter) {
            v = (v << 1) | ((op >> (23 - i)) & 1);
        }
    }
    return v;
}

static const entry *current_entry;
#define F(ch) fld(current_entry, c->op, ch)

/* -- immediate data ALU forms -- */
static int op_imm_alu(ctx *c, int long_form, int kind)
{
    dsp563_state *s = c->s;
    int d = F('d');
    int64_t *D = acc(s, d);
    int64_t src;
    uint32_t v24;
    if(long_form) {
        v24 = ext_word(c);
        src = from24(v24);
    } else {
        v24 = F('i');                       /* 6-bit immediate, right-aligned in the 24-bit word */
        src = (int64_t)v24 << 24;
    }
    switch(kind) {
    case 0: *D = add56(s, *D, src, 0, 1); break;
    case 1: *D = sub56(s, *D, src, 0, 1); break;
    case 2: sub56(s, *D, src, 0, 1); break;
    default: {
        uint32_t d1 = acc1(*D);
        d1 = kind == 3 ? (d1 & v24) : kind == 4 ? (d1 | v24) : (d1 ^ v24);
        *D = s56(((uint64_t)*D & ~(M24 << 24)) | ((uint64_t)d1 << 24));
        flags_logic(s, d1);
        break;
    }
    }
    return 1;
}
static int h_add_i(ctx *c) { return op_imm_alu(c, 0, 0); }
static int h_add_l(ctx *c) { return op_imm_alu(c, 1, 0); }
static int h_sub_i(ctx *c) { return op_imm_alu(c, 0, 1); }
static int h_sub_l(ctx *c) { return op_imm_alu(c, 1, 1); }
static int h_cmp_i(ctx *c) { return op_imm_alu(c, 0, 2); }
static int h_cmp_l(ctx *c) { return op_imm_alu(c, 1, 2); }
static int h_and_i(ctx *c) { return op_imm_alu(c, 0, 3); }
static int h_and_l(ctx *c) { return op_imm_alu(c, 1, 3); }
static int h_or_i(ctx *c) { return op_imm_alu(c, 0, 4); }
static int h_or_l(ctx *c) { return op_imm_alu(c, 1, 4); }
static int h_eor_i(ctx *c) { return op_imm_alu(c, 0, 5); }
static int h_eor_l(ctx *c) { return op_imm_alu(c, 1, 5); }

static int h_andi_ori(ctx *c, int is_or)
{
    dsp563_state *s = c->s;
    uint32_t i = F('i'), ee = F('E');
    switch(ee) {
    case 0: s->sr = is_or ? (s->sr | (i << 8)) : (s->sr & ((i << 8) | 0xFF00FF)); break;   /* MR */
    case 1: s->sr = is_or ? (s->sr | i) : (s->sr & (i | 0xFFFF00)); break;                 /* CCR */
    case 2: s->omr = is_or ? (s->omr | i) : (s->omr & (i | 0xFFFF00)); break;              /* COM */
    default: s->omr = is_or ? (s->omr | (i << 8)) : (s->omr & ((i << 8) | 0xFF00FF)); break; /* EOM */
    }
    return 1;
}
static int h_andi(ctx *c) { return h_andi_ori(c, 0); }
static int h_ori(ctx *c) { return h_andi_ori(c, 1); }

/* -- multi-bit shifts -- */
static int shift_asx(ctx *c, int left, uint32_t count, int src, int d)
{
    dsp563_state *s = c->s;
    int64_t v = *acc(s, src);
    count &= 0x3F;
    int64_t r;
    if(count > 55) count = 56;
    if(left) {
        uint64_t u = (uint64_t)v & M56;
        int carry = count ? (int)((u >> (56 - count)) & 1) : 0;
        r = count >= 56 ? 0 : s56(u << count);
        /* V: any of the shifted-out bits and the result's sign differ */
        int v_flag = 0;
        if(count) {
            int64_t back = count >= 56 ? 0 : (r >> count);
            v_flag = back != s56(u) || (count >= 56 && v != 0);
        }
        set_flag(s, SR_C, count ? carry : 0);
        flags_v(s, v_flag);
    } else {
        int carry = count ? (int)((count >= 56 ? (v < 0) : ((v >> (count - 1)) & 1))) : 0;
        r = count >= 56 ? (v < 0 ? -1 : 0) : (v >> count);
        set_flag(s, SR_C, count ? carry : 0);
        s->sr &= ~SR_V;
    }
    *acc(s, d) = r;
    flags_eunz(s, r);
    return 1;
}
static int h_asl_imm(ctx *c) { return shift_asx(c, 1, F('i'), F('S'), F('D')); }
static int h_asr_imm(ctx *c) { return shift_asx(c, 0, F('i'), F('S'), F('D')); }

static uint32_t reg_sss(dsp563_state *s, uint32_t sss)
{
    switch(sss & 7) {
    case 2: return acc1(s->a);
    case 3: return acc1(s->b);
    case 4: return s->x0;
    case 5: return s->y0;
    case 6: return s->x1;
    case 7: return s->y1;
    default: return 0;
    }
}

static int h_asl_reg(ctx *c) { if(F('s') < 2) return 0; return shift_asx(c, 1, reg_sss(c->s, F('s')) & 0x3F, F('S'), F('D')); }
static int h_asr_reg(ctx *c) { if(F('s') < 2) return 0; return shift_asx(c, 0, reg_sss(c->s, F('s')) & 0x3F, F('S'), F('D')); }

static int shift_lsx(ctx *c, int left, uint32_t count, int d)
{
    dsp563_state *s = c->s;
    int64_t *D = acc(s, d);
    uint32_t d1 = acc1(*D);
    count &= 0x1F;
    if(count) {
        if(left) {
            set_flag(s, SR_C, count <= 24 ? (d1 >> (24 - count)) & 1 : 0);
            d1 = count >= 24 ? 0 : (d1 << count) & M24;
        } else {
            set_flag(s, SR_C, count <= 24 ? (d1 >> (count - 1)) & 1 : 0);
            d1 = count >= 24 ? 0 : d1 >> count;
        }
    } else {
        s->sr &= ~SR_C;
    }
    *D = s56(((uint64_t)*D & ~(M24 << 24)) | ((uint64_t)d1 << 24));
    flags_logic(s, d1);
    return 1;
}
static int h_lsl_imm(ctx *c) { return shift_lsx(c, 1, F('i'), F('D')); }
static int h_lsr_imm(ctx *c) { return shift_lsx(c, 0, F('i'), F('D')); }
static int h_lsl_reg(ctx *c) { if(F('s') < 2) return 0; return shift_lsx(c, 1, reg_sss(c->s, F('s')), F('D')); }
static int h_lsr_reg(ctx *c) { if(F('s') < 2) return 0; return shift_lsx(c, 0, reg_sss(c->s, F('s')), F('D')); }

/* -- single-operand ops -- */
static int h_inc_dec(ctx *c, int dec)
{
    dsp563_state *s = c->s;
    int64_t *D = acc(s, F('d'));
    *D = dec ? sub56(s, *D, 1, 0, 1) : add56(s, *D, 1, 0, 1);
    return 1;
}
static int h_inc(ctx *c) { return h_inc_dec(c, 0); }
static int h_dec(ctx *c) { return h_inc_dec(c, 1); }

static int h_div(ctx *c)
{
    dsp563_state *s = c->s;
    int64_t *D = acc(s, F('d'));
    uint32_t sv = reg_jj24(s, F('J'));
    int64_t src = from24(sv);
    int64_t v = *D;
    int sign_d = (v >> 55) & 1;
    int same = sign_d == (int)((sv >> 23) & 1);
    int c_in = (s->sr & SR_C) ? 1 : 0;
    /* shift D left one bit, the carry from the previous step entering at bit 0 */
    uint64_t sh = (((uint64_t)v & M56) << 1) | (uint64_t)c_in;
    int64_t shifted = s56(sh);
    int64_t r = same ? (int64_t)(((uint64_t)shifted - (uint64_t)src) & M56) : (int64_t)(((uint64_t)shifted + (uint64_t)src) & M56);
    r = s56((uint64_t)r);
    /* C = the complement of the MSB of the result; V set if the MSB of D changed in the shift */
    set_flag(s, SR_C, !((r >> 55) & 1));
    flags_v(s, ((v >> 55) ^ (v >> 54)) & 1);
    *D = r;
    return 1;
}

static int h_norm(ctx *c)
{
    dsp563_state *s = c->s;
    int rn = F('R');
    int64_t *D = acc(s, F('d'));
    uint32_t sr = s->sr;
    int e = sr & SR_E ? 1 : 0, u = sr & SR_U ? 1 : 0, z = sr & SR_Z ? 1 : 0;
    if(!e && u && !z) {                       /* ASL, Rn - 1 */
        int v = ((*D >> 55) ^ (*D >> 54)) & 1;
        set_flag(s, SR_C, (*D >> 55) & 1);
        *D = s56((uint64_t)*D << 1);
        flags_v(s, v);
        s->r[rn] = (s->r[rn] - 1) & M24;
    } else if(e) {                            /* ASR, Rn + 1 */
        set_flag(s, SR_C, *D & 1);
        *D = *D >> 1;
        s->sr &= ~SR_V;
        s->r[rn] = (s->r[rn] + 1) & M24;
    }
    flags_eunz(s, *D);
    return 1;
}

static int h_normf(ctx *c)
{
    dsp563_state *s = c->s;
    if(F('s') < 2) return 0;
    int32_t n = s24(reg_sss(s, F('s')));
    int d = F('D');
    if(n < 0) return shift_asx(c, 1, (uint32_t)(-n), d, d);
    return shift_asx(c, 0, (uint32_t)n, d, d);
}

static int h_clb(ctx *c)
{
    dsp563_state *s = c->s;
    int64_t v = *acc(s, F('S'));
    int count;
    if(v == 0) {
        count = 0;
    } else {
        uint64_t u = (uint64_t)v & M56;
        int sign = (u >> 55) & 1;
        count = 0;
        for(int i = 55; i >= 0 && (int)((u >> i) & 1) == sign; i--) count++;
        count = 9 - count;               /* leading bits beyond the 8 integer bits + sign */
    }
    int64_t *D = acc(s, F('D'));
    *D = from24((uint32_t)count & M24);
    flags_logic(s, (uint32_t)count & M24);         /* N from bit 47, Z from bits 47-24, V cleared; E U C unchanged */
    return 1;
}

static int h_cmpu(ctx *c)
{
    dsp563_state *s = c->s;
    int d = F('d');
    uint32_t g = F('g');
    int64_t D = *acc(s, d);
    int64_t src;
    switch(g) {
    case 0: src = *acc(s, !d); break;
    case 4: src = from24(s->x0); break;
    case 5: src = from24(s->y0); break;
    case 6: src = from24(s->x1); break;
    case 7: src = from24(s->y1); break;
    default: return 0;
    }
    uint64_t a = (uint64_t)D & M48, b = (uint64_t)src & M48;     /* unsigned compare of bits 47..0 */
    set_flag(s, SR_Z, a == b);
    set_flag(s, SR_C, a < b);
    set_flag(s, SR_N, a < b);                      /* bit 55 of the zero-extended difference */
    s->sr &= ~SR_V;
    return 1;
}

/* -- bit field ops on accumulators (EXTRACT, INSERT, MERGE) -- */
static int h_extract(ctx *c, int imm, int unsign)
{
    dsp563_state *s = c->s;
    uint32_t ctl = imm ? ext_word(c) : reg_sss(s, F('S'));
    uint32_t width = (ctl >> 12) & 0x3F, offset = ctl & 0x3F;
    int64_t v = *acc(s, F('s'));
    uint64_t u = (uint64_t)v & M56;
    uint64_t field = width ? ((u >> offset) & ((1ull << width) - 1)) : 0;
    int64_t r;
    if(!unsign && width && ((field >> (width - 1)) & 1)) {
        r = s56(field | (~0ull << width));
    } else {
        r = (int64_t)field;
    }
    int64_t *D = acc(s, F('D'));
    *D = s56((uint64_t)r);
    s->sr &= ~(SR_C | SR_V);
    flags_eunz(s, *D);
    return 1;
}
static int h_extract_r(ctx *c) { if(F('S') < 2) return 0; return h_extract(c, 0, 0); }
static int h_extract_i(ctx *c) { return h_extract(c, 1, 0); }
static int h_extractu_r(ctx *c) { if(F('S') < 2) return 0; return h_extract(c, 0, 1); }
static int h_extractu_i(ctx *c) { return h_extract(c, 1, 1); }

static uint32_t reg_qqq(dsp563_state *s, uint32_t q)
{
    switch(q & 7) {
    case 2: return acc0(s->a);
    case 3: return acc0(s->b);
    case 4: return s->x0;
    case 5: return s->y0;
    case 6: return s->x1;
    case 7: return s->y1;
    default: return 0;
    }
}

static int h_insert(ctx *c, int imm)
{
    dsp563_state *s = c->s;
    uint32_t ctl = imm ? ext_word(c) : reg_sss(s, F('S'));
    uint32_t width = (ctl >> 12) & 0x3F, offset = ctl & 0x3F;
    uint32_t src = reg_qqq(s, F('q'));
    int64_t *D = acc(s, F('D'));
    uint64_t u = (uint64_t)*D & M56;
    uint64_t mask = width >= 56 ? M56 : ((1ull << width) - 1);
    if(offset < 56) {
        u = (u & ~(mask << offset)) | (((uint64_t)src & mask) << offset);
    }
    *D = s56(u);
    s->sr &= ~(SR_C | SR_V);
    flags_eunz(s, *D);
    return 1;
}
static int h_insert_r(ctx *c) { if(F('S') < 2 || F('q') < 2) return 0; return h_insert(c, 0); }
static int h_insert_i(ctx *c) { if(F('q') < 2) return 0; return h_insert(c, 1); }

static int h_merge(ctx *c)
{
    dsp563_state *s = c->s;
    if(F('S') < 2) return 0;
    uint32_t src = reg_sss(s, F('S'));
    int64_t *D = acc(s, F('D'));
    uint32_t d1 = ((src & 0xFFF) << 12) | (acc1(*D) & 0xFFF);
    *D = s56(((uint64_t)*D & ~(M24 << 24)) | ((uint64_t)d1 << 24));
    flags_logic(s, d1);
    return 1;
}

/* -- multiplies outside the parallel set -- */
static int mul_finish(ctx *c, int d, int neg, int accum, int rnd, int64_t p)
{
    dsp563_state *s = c->s;
    if(neg) p = -p;
    int64_t *D = acc(s, d);
    int64_t r;
    if(accum) {
        uint32_t k = s->sr & SR_C;
        r = add56(s, *D, p, 0, 0);
        s->sr = (s->sr & ~SR_C) | k;
    } else {
        r = s56((uint64_t)p);
        flags_v(s, 0);
        flags_eunz(s, r);
    }
    if(rnd) {
        int v = (s->sr & SR_V) != 0;
        r = round56(s, r);
        if(v) flags_v(s, 1);
    }
    *D = r;
    return 1;
}

static int h_mul_shift(ctx *c)          /* MPY/MAC/MPYR/MACR (±)S,#n,D: S * 2^-n */
{
    dsp563_state *s = c->s;
    uint32_t op = c->op;
    uint32_t n = bits(op, 12, 8);
    if(n == 0) return 0;                           /* the constant table starts at n = 1 */
    uint32_t sv = reg_QQ(s, bits(op, 5, 4));
    uint32_t k = n < 24 ? (0x800000u >> n) : 0;     /* the constant 2^-n; n = 0 encodes $800000 (-1.0) */
    int64_t p = product(sv, k);
    return mul_finish(c, bit(op, 3), bit(op, 2), bit(op, 1), bit(op, 0), p);
}

static int h_mul_imm(ctx *c)            /* MPYI/MACI/MPYRI/MACRI (±)#xxxx,S,D */
{
    dsp563_state *s = c->s;
    uint32_t op = c->op;
    uint32_t imm = ext_word(c);
    uint32_t sv = reg_qq(s, bits(op, 5, 4));
    return mul_finish(c, bit(op, 3), bit(op, 2), bit(op, 1), bit(op, 0), product(imm, sv));
}

static int64_t product_su(uint32_t a, uint32_t b, int a_signed, int b_signed)
{
    int64_t x = a_signed ? s24(a) : (int64_t)(a & M24);
    int64_t y = b_signed ? s24(b) : (int64_t)(b & M24);
    return x * y * 2;
}

static int h_mul_su(ctx *c, int accum)  /* MPY/MAC su, uu */
{
    dsp563_state *s = c->s;
    uint32_t op = c->op;
    uint32_t a, b;
    mul_QQQQ(s, bits(op, 3, 0), &a, &b);
    int uu = bit(op, 6);
    int64_t p = product_su(a, b, !uu, 0);
    return mul_finish(c, bit(op, 5), bit(op, 4), accum, 0, p);
}
static int h_mpy_su(ctx *c) { return h_mul_su(c, 0); }
static int h_mac_su(ctx *c) { return h_mul_su(c, 1); }

static int h_dmac(ctx *c)
{
    dsp563_state *s = c->s;
    uint32_t op = c->op;
    uint32_t a, b;
    mul_QQQQ(s, bits(op, 3, 0), &a, &b);
    uint32_t ss = (bit(op, 8) << 1) | bit(op, 6);
    if(ss == 1) return 0;                      /* reserved */
    int as = ss != 3, bs = ss == 0;            /* ss, su, uu (01 reserved) */
    int d = bit(op, 5), neg = bit(op, 4);
    int64_t *D = acc(s, d);
    *D = *D >> 24;                             /* the accumulator is shifted 24 bits right first */
    int64_t p = product_su(a, b, as, bs);
    return mul_finish(c, d, neg, 1, 0, p);
}

/* -- Tcc -- */
static int h_tcc(ctx *c)
{
    dsp563_state *s = c->s;
    uint32_t op = c->op;
    if(!cond(s, bits(op, 15, 12))) return 1;
    if(!bit(op, 16) && bit(op, 11)) {                 /* 00000010CCCC1ttt00000TTT */
        s->r[bits(op, 2, 0)] = s->r[bits(op, 10, 8)];
        return 1;
    }
    uint32_t jjj = bits(op, 6, 4);
    int d = bit(op, 3);
    int64_t v = jjj == 0 ? *acc(s, !d) : src_jj(s, (jjj & 3));
    if(jjj != 0 && jjj < 4) return 0;
    *acc(s, d) = v;
    if(bit(op, 16)) {
        s->r[bits(op, 2, 0)] = s->r[bits(op, 10, 8)];
    }
    return 1;
}

/* -- bit manipulation -- */
static int bit_target(ctx *c, int *space, uint32_t *addr, int *is_reg, uint32_t *reg, int kind)
{
    /* kind: 0 ea, 1 aa, 2 pp, 3 qq, 4 register */
    *is_reg = 0;
    switch(kind) {
    case 0: *addr = ea(c, F('M') << 3 | F('R'), NULL); break;
    case 1: *addr = F('a'); break;
    case 2: *addr = 0xFFFFC0 | F('p'); break;
    case 3: *addr = 0xFFFF80 | F('q'); break;
    default: *is_reg = 1; *reg = F('D'); return 1;
    }
    *space = F('S') ? DSP563_Y : DSP563_X;
    return 1;
}

static int bitop(ctx *c, int kind, int what)   /* what: 0 BCLR, 1 BSET, 2 BCHG, 3 BTST */
{
    dsp563_state *s = c->s;
    int space = 0, is_reg;
    uint32_t addr = 0, reg = 0, v;
    bit_target(c, &space, &addr, &is_reg, &reg, kind);
    uint32_t n = F('b');
    if(is_reg) {
        if(!reg_read(c, reg, &v)) return 0;
    } else {
        v = rd(c, space, addr);
    }
    int old = (v >> (n & 31)) & 1;
    set_flag(s, SR_C, old);
    if(what == 3) return 1;
    if(what == 0) v &= ~(1u << n);
    else if(what == 1) v |= 1u << n;
    else v ^= 1u << n;
    if(is_reg) {
        if(reg == 0x0E || reg == 0x0F) {      /* A/B as destination: the whole accumulator from the 24-bit word */
            *acc(s, reg & 1) = from24(v);
        } else {
            reg_write(c, reg, v);
        }
    } else {
        wr(c, space, addr, v);
    }
    return 1;
}
#define BITOP(name, kind, what) static int name(ctx *c) { return bitop(c, kind, what); }
BITOP(h_bclr_ea, 0, 0) BITOP(h_bclr_aa, 1, 0) BITOP(h_bclr_pp, 2, 0) BITOP(h_bclr_qq, 3, 0) BITOP(h_bclr_d, 4, 0)
BITOP(h_bset_ea, 0, 1) BITOP(h_bset_aa, 1, 1) BITOP(h_bset_pp, 2, 1) BITOP(h_bset_qq, 3, 1) BITOP(h_bset_d, 4, 1)
BITOP(h_bchg_ea, 0, 2) BITOP(h_bchg_aa, 1, 2) BITOP(h_bchg_pp, 2, 2) BITOP(h_bchg_qq, 3, 2) BITOP(h_bchg_d, 4, 2)
BITOP(h_btst_ea, 0, 3) BITOP(h_btst_aa, 1, 3) BITOP(h_btst_pp, 2, 3) BITOP(h_btst_qq, 3, 3) BITOP(h_btst_d, 4, 3)

/* -- jumps on bit: JCLR/JSET/JSCLR/JSSET (absolute target) and BRCLR/BRSET/BSCLR/BSSET (relative) -- */
static void jump_to(ctx *c, uint32_t target)
{
    c->s->pc = target & M24;
    c->jumped = 1;
}

static void call_to(ctx *c, uint32_t target)
{
    dsp563_state *s = c->s;
    if(s->irq_fast) {                              /* a call in a fast interrupt: a long interrupt */
        push(s, s->irq_return, s->sr);
        uint32_t mask = s->irq_ipl >= 3 ? 3 : s->irq_ipl + 1;
        s->sr &= ~(SR_LF | SR_S0 | SR_S1 | SR_SA | SR_I0 | SR_I1);
        s->sr |= mask << 8;
        s->irq_fast = 0;
        jump_to(c, target);
        return;
    }
    push(s, c->next, s->sr);
    jump_to(c, target);
}

static int bitjump(ctx *c, int kind, int set, int sub, int relative)
{
    dsp563_state *s = c->s;
    int space = 0, is_reg;
    uint32_t addr = 0, reg = 0, v;
    bit_target(c, &space, &addr, &is_reg, &reg, kind);
    if(is_reg) {
        if(!reg_read(c, reg, &v)) return 0;
    } else {
        v = rd(c, space, addr);
    }
    uint32_t target = ext_word(c);
    int b = (v >> (F('b') & 31)) & 1;           /* C is not affected by the jump-on-bit forms */
    (void)s;
    if(b == set) {
        uint32_t t = relative ? (c->pc + target) : target;
        if(sub) call_to(c, t); else jump_to(c, t);
    }
    return 1;
}
#define BITJ(name, kind, set, sub, rel) static int name(ctx *c) { return bitjump(c, kind, set, sub, rel); }
BITJ(h_jclr_ea, 0, 0, 0, 0) BITJ(h_jclr_aa, 1, 0, 0, 0) BITJ(h_jclr_pp, 2, 0, 0, 0) BITJ(h_jclr_qq, 3, 0, 0, 0) BITJ(h_jclr_d, 4, 0, 0, 0)
BITJ(h_jset_ea, 0, 1, 0, 0) BITJ(h_jset_aa, 1, 1, 0, 0) BITJ(h_jset_pp, 2, 1, 0, 0) BITJ(h_jset_qq, 3, 1, 0, 0) BITJ(h_jset_d, 4, 1, 0, 0)
BITJ(h_jsclr_ea, 0, 0, 1, 0) BITJ(h_jsclr_aa, 1, 0, 1, 0) BITJ(h_jsclr_pp, 2, 0, 1, 0) BITJ(h_jsclr_qq, 3, 0, 1, 0) BITJ(h_jsclr_d, 4, 0, 1, 0)
BITJ(h_jsset_ea, 0, 1, 1, 0) BITJ(h_jsset_aa, 1, 1, 1, 0) BITJ(h_jsset_pp, 2, 1, 1, 0) BITJ(h_jsset_qq, 3, 1, 1, 0) BITJ(h_jsset_d, 4, 1, 1, 0)
BITJ(h_brclr_ea, 0, 0, 0, 1) BITJ(h_brclr_aa, 1, 0, 0, 1) BITJ(h_brclr_pp, 2, 0, 0, 1) BITJ(h_brclr_qq, 3, 0, 0, 1) BITJ(h_brclr_d, 4, 0, 0, 1)
BITJ(h_brset_ea, 0, 1, 0, 1) BITJ(h_brset_aa, 1, 1, 0, 1) BITJ(h_brset_pp, 2, 1, 0, 1) BITJ(h_brset_qq, 3, 1, 0, 1) BITJ(h_brset_d, 4, 1, 0, 1)
BITJ(h_bsclr_ea, 0, 0, 1, 1) BITJ(h_bsclr_aa, 1, 0, 1, 1) BITJ(h_bsclr_pp, 2, 0, 1, 1) BITJ(h_bsclr_qq, 3, 0, 1, 1) BITJ(h_bsclr_d, 4, 0, 1, 1)
BITJ(h_bsset_ea, 0, 1, 1, 1) BITJ(h_bsset_aa, 1, 1, 1, 1) BITJ(h_bsset_pp, 2, 1, 1, 1) BITJ(h_bsset_qq, 3, 1, 1, 1) BITJ(h_bsset_d, 4, 1, 1, 1)

/* -- branches and jumps -- */
static uint32_t short_disp(uint32_t op)      /* aaaa0aaaaa: 9-bit signed */
{
    uint32_t d = (bits(op, 9, 6) << 5) | bits(op, 4, 0);
    return (uint32_t)((int32_t)(d << 23) >> 23);
}

static int h_bcc_l(ctx *c) { uint32_t t = c->pc + ext_word(c); if(cond(c->s, F('C'))) jump_to(c, t); return 1; }
static int h_bcc_s(ctx *c) { if(cond(c->s, F('C'))) jump_to(c, c->pc + short_disp(c->op)); return 1; }
static int h_bcc_r(ctx *c) { if(cond(c->s, F('C'))) jump_to(c, c->pc + c->s->r[F('R')]); return 1; }
static int h_bra_l(ctx *c) { jump_to(c, c->pc + ext_word(c)); return 1; }
static int h_bra_s(ctx *c) { jump_to(c, c->pc + short_disp(c->op)); return 1; }
static int h_bra_r(ctx *c) { jump_to(c, c->pc + c->s->r[F('R')]); return 1; }
static int h_bscc_l(ctx *c) { uint32_t t = c->pc + ext_word(c); if(cond(c->s, F('C'))) call_to(c, t); return 1; }
static int h_bscc_s(ctx *c) { if(cond(c->s, F('C'))) call_to(c, c->pc + short_disp(c->op)); return 1; }
static int h_bscc_r(ctx *c) { if(cond(c->s, F('C'))) call_to(c, c->pc + c->s->r[F('R')]); return 1; }
static int h_bsr_l(ctx *c) { call_to(c, c->pc + ext_word(c)); return 1; }
static int h_bsr_s(ctx *c) { call_to(c, c->pc + short_disp(c->op)); return 1; }
static int h_bsr_r(ctx *c) { call_to(c, c->pc + c->s->r[F('R')]); return 1; }

static uint32_t jump_ea(ctx *c)
{
    int imm;
    uint32_t a = ea(c, (F('M') << 3) | F('R'), &imm);
    return a;
}
static int h_jcc_s(ctx *c) { if(cond(c->s, F('C'))) jump_to(c, F('a')); return 1; }
static int h_jcc_ea(ctx *c) { uint32_t t = jump_ea(c); if(cond(c->s, F('C'))) jump_to(c, t); return 1; }
static int h_jmp_ea(ctx *c) { jump_to(c, jump_ea(c)); return 1; }
static int h_jmp_s(ctx *c) { jump_to(c, F('a')); return 1; }
static int h_jscc_s(ctx *c) { if(cond(c->s, F('C'))) call_to(c, F('a')); return 1; }
static int h_jscc_ea(ctx *c) { uint32_t t = jump_ea(c); if(cond(c->s, F('C'))) call_to(c, t); return 1; }
static int h_jsr_ea(ctx *c) { call_to(c, jump_ea(c)); return 1; }
static int h_jsr_s(ctx *c) { call_to(c, F('a')); return 1; }

static int h_rts(ctx *c)
{
    uint32_t pc;
    pop(c->s, &pc, NULL);
    jump_to(c, pc);
    return 1;
}

static int h_rti(ctx *c)
{
    uint32_t pc, sr;
    pop(c->s, &pc, &sr);
    c->s->sr = sr;
    jump_to(c, pc);
    return 1;
}

/* -- loops -- */
static int do_loop(ctx *c, uint32_t count, int relative)
{
    dsp563_state *s = c->s;
    uint32_t la = ext_word(c);
    if(relative) la = c->pc + la;
    la &= M24;
    if(!(s->sr & SR_SC) && count == 0) {          /* a zero count skips the loop */
        jump_to(c, la + 1);
        return 1;
    }
    push(s, s->la, s->lc);
    s->la = la;
    s->lc = count & ((s->sr & SR_SC) ? 0xFFFF : M24);
    push(s, c->next, s->sr);
    s->sr |= SR_LF;
    return 1;
}

static int h_do_ea(ctx *c) { return do_loop(c, rd(c, F('S') ? DSP563_Y : DSP563_X, ea(c, (F('M') << 3) | F('R'), NULL)), 0); }
static int h_do_aa(ctx *c) { return do_loop(c, rd(c, F('S') ? DSP563_Y : DSP563_X, F('a')), 0); }
static int h_do_i(ctx *c) { return do_loop(c, (F('h') << 8) | F('i'), 0); }
static int h_do_d(ctx *c) { uint32_t v; if(!reg_read(c, F('D'), &v)) return 0; return do_loop(c, v, 0); }
static int h_dor_ea(ctx *c) { return do_loop(c, rd(c, F('S') ? DSP563_Y : DSP563_X, ea(c, (F('M') << 3) | F('R'), NULL)), 1); }
static int h_dor_aa(ctx *c) { return do_loop(c, rd(c, F('S') ? DSP563_Y : DSP563_X, F('a')), 1); }
static int h_dor_i(ctx *c) { return do_loop(c, (F('h') << 8) | F('i'), 1); }
static int h_dor_d(ctx *c) { uint32_t v; if(!reg_read(c, F('D'), &v)) return 0; return do_loop(c, v, 1); }

static int do_forever(ctx *c, int relative)
{
    dsp563_state *s = c->s;
    uint32_t la = ext_word(c);
    if(relative) la = c->pc + la;
    push(s, s->la, s->lc);
    s->la = la & M24;
    push(s, c->next, s->sr);
    s->sr |= SR_LF | SR_FV;
    return 1;
}
static int h_do_forever(ctx *c) { return do_forever(c, 0); }
static int h_dor_forever(ctx *c) { return do_forever(c, 1); }

static void end_loop(dsp563_state *s)
{
    uint32_t sr, la, lc;
    pop(s, NULL, &sr);
    s->sr = (s->sr & ~(SR_LF | SR_FV)) | (sr & (SR_LF | SR_FV));
    pop(s, &la, &lc);
    s->la = la;
    s->lc = lc;
}

static int h_enddo(ctx *c) { end_loop(c->s); return 1; }

static int h_brkcc(ctx *c)
{
    dsp563_state *s = c->s;
    if(!cond(s, F('C'))) return 1;
    uint32_t la = s->la;
    end_loop(s);
    jump_to(c, la + 1);
    return 1;
}

static int rep_start(ctx *c, uint32_t count)
{
    dsp563_state *s = c->s;
    s->rep_saved_lc = s->lc;
    s->lc = count & M24;
    s->rep_pending = 1;
    return 1;
}
static int h_rep_ea(ctx *c) { return rep_start(c, rd(c, F('S') ? DSP563_Y : DSP563_X, ea(c, (F('M') << 3) | F('R'), NULL))); }
static int h_rep_aa(ctx *c) { return rep_start(c, rd(c, F('S') ? DSP563_Y : DSP563_X, F('a'))); }
static int h_rep_i(ctx *c) { return rep_start(c, (F('h') << 8) | F('i')); }
static int h_rep_d(ctx *c) { uint32_t v; if(!reg_read(c, F('d'), &v)) return 0; return rep_start(c, v); }

/* -- moves -- */
static int h_movec_ea(ctx *c)
{
    uint32_t reg = movec_to_six(F('d'));
    int space = F('S') ? DSP563_Y : DSP563_X;
    int imm;
    uint32_t a = ea(c, (F('M') << 3) | F('R'), &imm);
    if(F('W')) {
        reg_write(c, reg, imm ? a : rd(c, space, a));
    } else {
        uint32_t v; reg_read(c, reg, &v); wr(c, space, a, v);
    }
    return 1;
}
static int h_movec_aa(ctx *c)
{
    uint32_t reg = movec_to_six(F('d'));
    int space = F('S') ? DSP563_Y : DSP563_X;
    uint32_t a = F('a');
    if(F('W')) {
        reg_write(c, reg, rd(c, space, a));
    } else {
        uint32_t v; reg_read(c, reg, &v); wr(c, space, a, v);
    }
    return 1;
}
static int h_movec_reg(ctx *c)
{
    uint32_t creg = movec_to_six(F('d')), other = F('e');
    uint32_t v;
    if(F('W')) {                                    /* S2 -> D1 (control register) */
        if(!reg_read(c, other, &v)) return 0;
        reg_write(c, creg, v);
    } else {                                        /* control register -> D */
        if(!reg_read(c, creg, &v)) return 0;
        if(other == 0x0E || other == 0x0F) *acc(c->s, other & 1) = from24(v);
        else reg_write(c, other, v);
    }
    return 1;
}
static int h_movec_imm(ctx *c) { reg_write(c, movec_to_six(F('d')), F('i')); return 1; }

static int h_movem_ea(ctx *c)
{
    uint32_t reg = F('d');
    int imm;
    uint32_t a = ea(c, (F('M') << 3) | F('R'), &imm);
    if(F('W')) {
        reg_write(c, reg, rd(c, DSP563_P, a));
    } else {
        uint32_t v; reg_read(c, reg, &v); wr(c, DSP563_P, a, v);
    }
    return 1;
}
static int h_movem_aa(ctx *c)
{
    uint32_t reg = F('d');
    uint32_t a = F('a');
    if(F('W')) {
        reg_write(c, reg, rd(c, DSP563_P, a));
    } else {
        uint32_t v; reg_read(c, reg, &v); wr(c, DSP563_P, a, v);
    }
    return 1;
}

static int movep(ctx *c, int periph_space, uint32_t paddr, int other_kind)
{
    /* other_kind: 0 [X or Y]:ea (S), 1 P:ea, 2 register D */
    int w = F('W');
    uint32_t v;
    if(other_kind == 2) {
        uint32_t reg = F('d');
        if(!w) {                                    /* W = 0: periph -> register */
            v = rd(c, periph_space, paddr);
            if(reg == 0x0E || reg == 0x0F) *acc(c->s, reg & 1) = from24(v); else reg_write(c, reg, v);
        } else {                                    /* W = 1: register -> periph */
            if(!reg_read(c, reg, &v)) return 0;
            wr(c, periph_space, paddr, v);
        }
        return 1;
    }
    int imm;
    uint32_t a = ea(c, (F('M') << 3) | F('R'), &imm);
    int space = other_kind == 1 ? DSP563_P : (F('S') ? DSP563_Y : DSP563_X);
    if(w) {                                         /* ea -> periph */
        v = imm ? a : rd(c, space, a);
        wr(c, periph_space, paddr, v);
    } else {                                        /* periph -> ea */
        wr(c, space, a, rd(c, periph_space, paddr));
    }
    return 1;
}
static int h_movep_pp_ea(ctx *c) { return movep(c, F('s') ? DSP563_Y : DSP563_X, 0xFFFFC0 | F('p'), 0); }
static int h_movep_xqq_ea(ctx *c) { return movep(c, DSP563_X, 0xFFFF80 | F('q'), 0); }
static int h_movep_yqq_ea(ctx *c) { return movep(c, DSP563_Y, 0xFFFF80 | F('q'), 0); }
static int h_movep_pp_p(ctx *c) { return movep(c, F('s') ? DSP563_Y : DSP563_X, 0xFFFFC0 | F('p'), 1); }
static int h_movep_qq_p(ctx *c) { return movep(c, F('S') ? DSP563_Y : DSP563_X, 0xFFFF80 | F('q'), 1); }
static int h_movep_pp_d(ctx *c) { return movep(c, F('s') ? DSP563_Y : DSP563_X, 0xFFFFC0 | F('p'), 2); }
static int h_movep_xqq_d(ctx *c) { return movep(c, DSP563_X, 0xFFFF80 | F('q'), 2); }
static int h_movep_yqq_d(ctx *c) { return movep(c, DSP563_Y, 0xFFFF80 | F('q'), 2); }

static int move_rel(ctx *c, int space, int long_form)
{
    dsp563_state *s = c->s;
    uint32_t rn = F('R');
    int32_t disp = long_form ? s24(ext_word(c)) : ((int32_t)(F('a') << 25) >> 25);
    uint32_t a = agu_add(s, rn, s->r[rn], disp, 2);
    uint32_t reg = F('D');
    if(!long_form) {
        reg = five_to_six(reg) & 0x3F;                /* DDDD: 4-bit ALU register encoding */
        reg = (F('D') & 8) ? (0x08 | (F('D') & 7)) : (0x04 | (F('D') & 3));
    }
    if(F('W')) {
        uint32_t v = rd(c, space, a);
        if(reg == 0x0E || reg == 0x0F) *acc(s, reg & 1) = from24(v); else reg_write(c, reg, v);
    } else {
        uint32_t v;
        if(!reg_read(c, reg, &v)) return 0;
        wr(c, space, a, v);
    }
    return 1;
}
static int h_move_xl(ctx *c) { return move_rel(c, DSP563_X, 1); }
static int h_move_yl(ctx *c) { return move_rel(c, DSP563_Y, 1); }
static int h_move_xs(ctx *c) { return move_rel(c, DSP563_X, 0); }
static int h_move_ys(ctx *c) { return move_rel(c, DSP563_Y, 0); }

static void write_dst5(ctx *c, uint32_t d, uint32_t v)   /* LUA/LRA destinations: 0nnn R, 1nnn N */
{
    if(d & 8) c->s->n[d & 7] = v & M24; else c->s->r[d & 7] = v & M24;
}

static int h_lua_ea(ctx *c)
{
    dsp563_state *s = c->s;
    uint32_t mm = F('M'), rn = F('R');
    static const uint8_t mode[4] = { 0, 1, 2, 3 };
    uint32_t saved = s->r[rn];
    ea(c, (mode[mm] << 3) | rn, NULL);
    uint32_t updated = s->r[rn];
    s->r[rn] = saved;
    reg_write(c, five_to_six(F('d')), updated);   /* ddddd: data ALU, R or N register */
    return 1;
}
static int h_lua_rel(ctx *c)
{
    dsp563_state *s = c->s;
    uint32_t rn = F('R');
    int32_t disp = (int32_t)(F('a') << 25) >> 25;
    write_dst5(c, F('d'), agu_add(s, rn, s->r[rn], disp, 2));
    return 1;
}
static int h_lra_r(ctx *c)
{
    uint32_t v = (c->pc + c->s->r[F('R')]) & M24;
    uint32_t d = F('d');
    if(d == 0x0E || d == 0x0F) *acc(c->s, d & 1) = from24(v); else reg_write(c, d, v);
    return 1;
}
static int h_lra_l(ctx *c)
{
    uint32_t v = (c->pc + ext_word(c)) & M24;
    uint32_t d = F('d');
    if(d == 0x0E || d == 0x0F) *acc(c->s, d & 1) = from24(v); else reg_write(c, d, v);
    return 1;
}

static int h_vsl(ctx *c)
{
    dsp563_state *s = c->s;
    uint32_t a = ea(c, (F('M') << 3) | F('R'), NULL);
    int64_t v = *acc(s, F('S'));
    uint32_t hi = acc1(v), lo = (acc0(v) << 1) | F('i');
    wr(c, DSP563_X, a, hi);
    wr(c, DSP563_Y, a, lo & M24);
    return 1;
}

/* -- control -- */
static int h_nop(ctx *c) { (void)c; return 1; }
static int h_nop2(ctx *c) { ext_word(c); return 1; }
static int h_illegal(ctx *c) { c->s->exception = DSP563_EXC_ILLEGAL; return 1; }
static int h_trap(ctx *c) { c->s->exception = DSP563_EXC_TRAP; return 1; }
static int h_trapcc(ctx *c) { if(cond(c->s, F('C'))) c->s->exception = DSP563_EXC_TRAP; return 1; }
static int h_debug(ctx *c) { c->s->exception = DSP563_EXC_DEBUG; return 1; }
static int h_debugcc(ctx *c) { if(cond(c->s, F('C'))) c->s->exception = DSP563_EXC_DEBUG; return 1; }
static int h_wait(ctx *c) { c->s->halted = 1; return 1; }
static int h_stop(ctx *c) { c->s->halted = 2; return 1; }
static int h_reset(ctx *c) { (void)c; return 1; }   /* resets the peripherals only */

static entry table[] = {
    /* program control */
    { "000000000000000000000000", "NOP", h_nop, 0, 0, 1 },
    { "000000000000000000000101", "ILLEGAL", h_illegal, 0, 0, 1 },
    { "000000000000000000000110", "TRAP", h_trap, 0, 0, 1 },
    { "00000000000000000001CCCC", "TRAPcc", h_trapcc, 0, 0, 1 },
    { "000000000000001000000000", "DEBUG", h_debug, 0, 0, 1 },
    { "00000000000000110000CCCC", "DEBUGcc", h_debugcc, 0, 0, 1 },
    { "000000000000000010000110", "WAIT", h_wait, 0, 0, 1 },
    { "000000000000000010000111", "STOP", h_stop, 0, 0, 1 },
    { "000000000000000010000100", "RESET", h_reset, 0, 0, 1 },
    { "000000000000000000000100", "RTI", h_rti, 0, 0, 1 },
    { "000000000000000000001100", "RTS", h_rts, 0, 0, 1 },
    { "000000000000000010001100", "ENDDO", h_enddo, 0, 0, 1 },
    { "000000000000000000000011", "PFLUSH", h_nop, 0, 0, 1 },
    { "000000000000000000000001", "PFLUSHUN", h_nop, 0, 0, 1 },
    { "000000000000000000000010", "PFREE", h_nop, 0, 0, 1 },
    { "000000000000000000001111", "PLOCKR", h_nop2, 0, 0, 2 },
    { "000000000000000000001110", "PUNLOCKR", h_nop2, 0, 0, 2 },
    { "0000101011MMMRRR10000001", "PLOCK", h_nop, 0, 0, 1 },
    { "0000101111MMMRRR10000001", "PUNLOCK", h_nop, 0, 0, 1 },
    { "00000000000000100001CCCC", "BRKcc", h_brkcc, 0, 0, 1 },
    { "00000000000000000000100d", "INC", h_inc, 0, 0, 1 },
    { "00000000000000000000101d", "DEC", h_dec, 0, 0, 1 },
    { "00000000iiiiiiii101110EE", "ANDI", h_andi, 0, 0, 1 },
    { "00000000iiiiiiii111110EE", "ORI", h_ori, 0, 0, 1 },
    /* immediate ALU */
    { "0000000101iiiiii1000d000", "ADD #xx", h_add_i, 0, 0, 1 },
    { "00000001010000001100d000", "ADD #xxxx", h_add_l, 0, 0, 2 },
    { "0000000101iiiiii1000d100", "SUB #xx", h_sub_i, 0, 0, 1 },
    { "00000001010000001100d100", "SUB #xxxx", h_sub_l, 0, 0, 2 },
    { "0000000101iiiiii1000d101", "CMP #xx", h_cmp_i, 0, 0, 1 },
    { "00000001010000001100d101", "CMP #xxxx", h_cmp_l, 0, 0, 2 },
    { "0000000101iiiiii1000d110", "AND #xx", h_and_i, 0, 0, 1 },
    { "00000001010000001100d110", "AND #xxxx", h_and_l, 0, 0, 2 },
    { "0000000101iiiiii1000d010", "OR #xx", h_or_i, 0, 0, 1 },
    { "00000001010000001100d010", "OR #xxxx", h_or_l, 0, 0, 2 },
    { "0000000101iiiiii1000d011", "EOR #xx", h_eor_i, 0, 0, 1 },
    { "00000001010000001100d011", "EOR #xxxx", h_eor_l, 0, 0, 2 },
    /* shifts */
    { "0000110000011101SiiiiiiD", "ASL #", h_asl_imm, 0, 0, 1 },
    { "0000110000011100SiiiiiiD", "ASR #", h_asr_imm, 0, 0, 1 },
    { "0000110000011110010SsssD", "ASL S1", h_asl_reg, 0, 0, 1 },
    { "0000110000011110011SsssD", "ASR S1", h_asr_reg, 0, 0, 1 },
    { "000011000001111010iiiiiD", "LSL #", h_lsl_imm, 0, 0, 1 },
    { "000011000001111011iiiiiD", "LSR #", h_lsr_imm, 0, 0, 1 },
    { "00001100000111100001sssD", "LSL S", h_lsl_reg, 0, 0, 1 },
    { "00001100000111100011sssD", "LSR S", h_lsr_reg, 0, 0, 1 },
    { "00001100000111100010sssD", "NORMF", h_normf, 0, 0, 1 },
    { "0000110000011110000000SD", "CLB", h_clb, 0, 0, 1 },
    { "00001100000111111111gggd", "CMPU", h_cmpu, 0, 0, 1 },
    { "0000000111011RRR0001d101", "NORM", h_norm, 0, 0, 1 },
    { "000000011000000001JJd000", "DIV", h_div, 0, 0, 1 },
    { "0000110000011010000sSSSD", "EXTRACT", h_extract_r, 0, 0, 1 },
    { "0000110000011000000s000D", "EXTRACT #", h_extract_i, 0, 0, 2 },
    { "0000110000011010100sSSSD", "EXTRACTU", h_extractu_r, 0, 0, 1 },
    { "0000110000011000100s000D", "EXTRACTU #", h_extractu_i, 0, 0, 2 },
    { "00001100000110110qqqSSSD", "INSERT", h_insert_r, 0, 0, 1 },
    { "00001100000110010qqq000D", "INSERT #", h_insert_i, 0, 0, 2 },
    { "00001100000110111000SSSD", "MERGE", h_merge, 0, 0, 1 },
    /* multiplies */
    { "00000001000sssss11QQdk00", "MPY #n", h_mul_shift, 0, 0, 1 },
    { "00000001000sssss11QQdk10", "MAC #n", h_mul_shift, 0, 0, 1 },
    { "00000001000sssss11QQdk01", "MPYR #n", h_mul_shift, 0, 0, 1 },
    { "00000001000sssss11QQdk11", "MACR #n", h_mul_shift, 0, 0, 1 },
    { "000000010100000111qqdk00", "MPYI", h_mul_imm, 0, 0, 2 },
    { "000000010100000111qqdk10", "MACI", h_mul_imm, 0, 0, 2 },
    { "000000010100000111qqdk01", "MPYRI", h_mul_imm, 0, 0, 2 },
    { "000000010100000111qqdk11", "MACRI", h_mul_imm, 0, 0, 2 },
    { "00000001001001111sdkQQQQ", "MPYsu", h_mpy_su, 0, 0, 1 },
    { "00000001001001101sdkQQQQ", "MACsu", h_mac_su, 0, 0, 1 },
    { "000000010010010s1sdkQQQQ", "DMAC", h_dmac, 0, 0, 1 },
    /* Tcc */
    { "00000010CCCC00000JJJd000", "Tcc", h_tcc, 0, 0, 1 },
    { "00000011CCCC0ttt0JJJdTTT", "Tcc2", h_tcc, 0, 0, 1 },
    { "00000010CCCC1ttt00000TTT", "TccR", h_tcc, 0, 0, 1 },
    /* bit ops */
    { "0000101001MMMRRR0S0bbbbb", "BCLR ea", h_bclr_ea, 0, 0, 1 },
    { "0000101000aaaaaa0S0bbbbb", "BCLR aa", h_bclr_aa, 0, 0, 1 },
    { "0000101010pppppp0S0bbbbb", "BCLR pp", h_bclr_pp, 0, 0, 1 },
    { "0000000100qqqqqq0S0bbbbb", "BCLR qq", h_bclr_qq, 0, 0, 1 },
    { "0000101011DDDDDD010bbbbb", "BCLR D", h_bclr_d, 0, 0, 1 },
    { "0000101001MMMRRR0S1bbbbb", "BSET ea", h_bset_ea, 0, 0, 1 },
    { "0000101000aaaaaa0S1bbbbb", "BSET aa", h_bset_aa, 0, 0, 1 },
    { "0000101010pppppp0S1bbbbb", "BSET pp", h_bset_pp, 0, 0, 1 },
    { "0000000100qqqqqq0S1bbbbb", "BSET qq", h_bset_qq, 0, 0, 1 },
    { "0000101011DDDDDD011bbbbb", "BSET D", h_bset_d, 0, 0, 1 },
    { "0000101101MMMRRR0S0bbbbb", "BCHG ea", h_bchg_ea, 0, 0, 1 },
    { "0000101100aaaaaa0S0bbbbb", "BCHG aa", h_bchg_aa, 0, 0, 1 },
    { "0000101110pppppp0S0bbbbb", "BCHG pp", h_bchg_pp, 0, 0, 1 },
    { "0000000101qqqqqq0S0bbbbb", "BCHG qq", h_bchg_qq, 0, 0, 1 },
    { "0000101111DDDDDD010bbbbb", "BCHG D", h_bchg_d, 0, 0, 1 },
    { "0000101101MMMRRR0S1bbbbb", "BTST ea", h_btst_ea, 0, 0, 1 },
    { "0000101100aaaaaa0S1bbbbb", "BTST aa", h_btst_aa, 0, 0, 1 },
    { "0000101110pppppp0S1bbbbb", "BTST pp", h_btst_pp, 0, 0, 1 },
    { "0000000101qqqqqq0S1bbbbb", "BTST qq", h_btst_qq, 0, 0, 1 },
    { "0000101111DDDDDD011bbbbb", "BTST D", h_btst_d, 0, 0, 1 },
    /* jumps on bit */
    { "0000101001MMMRRR1S0bbbbb", "JCLR ea", h_jclr_ea, 0, 0, 2 },
    { "0000101000aaaaaa1S0bbbbb", "JCLR aa", h_jclr_aa, 0, 0, 2 },
    { "0000101010pppppp1S0bbbbb", "JCLR pp", h_jclr_pp, 0, 0, 2 },
    { "0000000110qqqqqq1S0bbbbb", "JCLR qq", h_jclr_qq, 0, 0, 2 },
    { "0000101011DDDDDD000bbbbb", "JCLR D", h_jclr_d, 0, 0, 2 },
    { "0000101001MMMRRR1S1bbbbb", "JSET ea", h_jset_ea, 0, 0, 2 },
    { "0000101000aaaaaa1S1bbbbb", "JSET aa", h_jset_aa, 0, 0, 2 },
    { "0000101010pppppp1S1bbbbb", "JSET pp", h_jset_pp, 0, 0, 2 },
    { "0000000110qqqqqq1S1bbbbb", "JSET qq", h_jset_qq, 0, 0, 2 },
    { "0000101011DDDDDD001bbbbb", "JSET D", h_jset_d, 0, 0, 2 },
    { "0000101101MMMRRR1S0bbbbb", "JSCLR ea", h_jsclr_ea, 0, 0, 2 },
    { "0000101100aaaaaa1S0bbbbb", "JSCLR aa", h_jsclr_aa, 0, 0, 2 },
    { "0000101110pppppp1S0bbbbb", "JSCLR pp", h_jsclr_pp, 0, 0, 2 },
    { "0000000111qqqqqq1S0bbbbb", "JSCLR qq", h_jsclr_qq, 0, 0, 2 },
    { "0000101111DDDDDD000bbbbb", "JSCLR D", h_jsclr_d, 0, 0, 2 },
    { "0000101101MMMRRR1S1bbbbb", "JSSET ea", h_jsset_ea, 0, 0, 2 },
    { "0000101100aaaaaa1S1bbbbb", "JSSET aa", h_jsset_aa, 0, 0, 2 },
    { "0000101110pppppp1S1bbbbb", "JSSET pp", h_jsset_pp, 0, 0, 2 },
    { "0000000111qqqqqq1S1bbbbb", "JSSET qq", h_jsset_qq, 0, 0, 2 },
    { "0000101111DDDDDD001bbbbb", "JSSET D", h_jsset_d, 0, 0, 2 },
    { "0000110010MMMRRR0S0bbbbb", "BRCLR ea", h_brclr_ea, 0, 0, 2 },
    { "0000110010aaaaaa1S0bbbbb", "BRCLR aa", h_brclr_aa, 0, 0, 2 },
    { "0000110011pppppp0S0bbbbb", "BRCLR pp", h_brclr_pp, 0, 0, 2 },
    { "0000010010qqqqqq0S0bbbbb", "BRCLR qq", h_brclr_qq, 0, 0, 2 },
    { "0000110011DDDDDD100bbbbb", "BRCLR D", h_brclr_d, 0, 0, 2 },
    { "0000110010MMMRRR0S1bbbbb", "BRSET ea", h_brset_ea, 0, 0, 2 },
    { "0000110010aaaaaa1S1bbbbb", "BRSET aa", h_brset_aa, 0, 0, 2 },
    { "0000110011pppppp0S1bbbbb", "BRSET pp", h_brset_pp, 0, 0, 2 },
    { "0000010010qqqqqq0S1bbbbb", "BRSET qq", h_brset_qq, 0, 0, 2 },
    { "0000110011DDDDDD101bbbbb", "BRSET D", h_brset_d, 0, 0, 2 },
    { "0000110110MMMRRR0S0bbbbb", "BSCLR ea", h_bsclr_ea, 0, 0, 2 },
    { "0000110110aaaaaa1S0bbbbb", "BSCLR aa", h_bsclr_aa, 0, 0, 2 },
    { "0000110111pppppp0S0bbbbb", "BSCLR pp", h_bsclr_pp, 0, 0, 2 },
    { "0000010010qqqqqq1S0bbbbb", "BSCLR qq", h_bsclr_qq, 0, 0, 2 },
    { "0000110111DDDDDD100bbbbb", "BSCLR D", h_bsclr_d, 0, 0, 2 },
    { "0000110110MMMRRR0S1bbbbb", "BSSET ea", h_bsset_ea, 0, 0, 2 },
    { "0000110110aaaaaa1S1bbbbb", "BSSET aa", h_bsset_aa, 0, 0, 2 },
    { "0000110111pppppp0S1bbbbb", "BSSET pp", h_bsset_pp, 0, 0, 2 },
    { "0000010010qqqqqq1S1bbbbb", "BSSET qq", h_bsset_qq, 0, 0, 2 },
    { "0000110111DDDDDD101bbbbb", "BSSET D", h_bsset_d, 0, 0, 2 },
    /* branches */
    { "00001101000100000100CCCC", "Bcc", h_bcc_l, 0, 0, 2 },
    { "00000101CCCC01aaaa0aaaaa", "Bcc s", h_bcc_s, 0, 0, 1 },
    { "0000110100011RRR0100CCCC", "Bcc Rn", h_bcc_r, 0, 0, 1 },
    { "000011010001000011000000", "BRA", h_bra_l, 0, 0, 2 },
    { "00000101000011aaaa0aaaaa", "BRA s", h_bra_s, 0, 0, 1 },
    { "0000110100011RRR11000000", "BRA Rn", h_bra_r, 0, 0, 1 },
    { "00001101000100000000CCCC", "BScc", h_bscc_l, 0, 0, 2 },
    { "00000101CCCC00aaaa0aaaaa", "BScc s", h_bscc_s, 0, 0, 1 },
    { "0000110100011RRR0000CCCC", "BScc Rn", h_bscc_r, 0, 0, 1 },
    { "000011010001000010000000", "BSR", h_bsr_l, 0, 0, 2 },
    { "00000101000010aaaa0aaaaa", "BSR s", h_bsr_s, 0, 0, 1 },
    { "0000110100011RRR10000000", "BSR Rn", h_bsr_r, 0, 0, 1 },
    { "00001110CCCCaaaaaaaaaaaa", "Jcc", h_jcc_s, 0, 0, 1 },
    { "0000101011MMMRRR1010CCCC", "Jcc ea", h_jcc_ea, 0, 0, 1 },
    { "0000101011MMMRRR10000000", "JMP ea", h_jmp_ea, 0, 0, 1 },
    { "000011000000aaaaaaaaaaaa", "JMP", h_jmp_s, 0, 0, 1 },
    { "00001111CCCCaaaaaaaaaaaa", "JScc", h_jscc_s, 0, 0, 1 },
    { "0000101111MMMRRR1010CCCC", "JScc ea", h_jscc_ea, 0, 0, 1 },
    { "0000101111MMMRRR10000000", "JSR ea", h_jsr_ea, 0, 0, 1 },
    { "000011010000aaaaaaaaaaaa", "JSR", h_jsr_s, 0, 0, 1 },
    /* loops */
    { "0000011001MMMRRR0S000000", "DO ea", h_do_ea, 0, 0, 2 },
    { "0000011000aaaaaa0S000000", "DO aa", h_do_aa, 0, 0, 2 },
    { "00000110iiiiiiii1000hhhh", "DO #", h_do_i, 0, 0, 2 },
    { "0000011011DDDDDD00000000", "DO S", h_do_d, 0, 0, 2 },
    { "000000000000001000000011", "DO FOREVER", h_do_forever, 0, 0, 2 },
    { "0000011001MMMRRR0S010000", "DOR ea", h_dor_ea, 0, 0, 2 },
    { "0000011000aaaaaa0S010000", "DOR aa", h_dor_aa, 0, 0, 2 },
    { "00000110iiiiiiii1001hhhh", "DOR #", h_dor_i, 0, 0, 2 },
    { "0000011011DDDDDD00010000", "DOR S", h_dor_d, 0, 0, 2 },
    { "000000000000001000000010", "DOR FOREVER", h_dor_forever, 0, 0, 2 },
    { "0000011001MMMRRR0S100000", "REP ea", h_rep_ea, 0, 0, 1 },
    { "0000011000aaaaaa0S100000", "REP aa", h_rep_aa, 0, 0, 1 },
    { "00000110iiiiiiii1010hhhh", "REP #", h_rep_i, 0, 0, 1 },
    { "0000011011dddddd00100000", "REP S", h_rep_d, 0, 0, 1 },
    /* moves */
    { "00000101W1MMMRRR0S1ddddd", "MOVEC ea", h_movec_ea, 0, 0, 1 },
    { "00000101W0aaaaaa0S1ddddd", "MOVEC aa", h_movec_aa, 0, 0, 1 },
    { "00000100W1eeeeee101ddddd", "MOVEC reg", h_movec_reg, 0, 0, 1 },
    { "00000101iiiiiiii101ddddd", "MOVEC #", h_movec_imm, 0, 0, 1 },
    { "00000111W1MMMRRR10dddddd", "MOVEM ea", h_movem_ea, 0, 0, 1 },
    { "00000111W0aaaaaa00dddddd", "MOVEM aa", h_movem_aa, 0, 0, 1 },
    { "0000100sW1MMMRRR1Spppppp", "MOVEP pp,ea", h_movep_pp_ea, 0, 0, 1 },
    { "00000111W1MMMRRR0Sqqqqqq", "MOVEP X:qq,ea", h_movep_xqq_ea, 0, 0, 1 },
    { "00000111W0MMMRRR1Sqqqqqq", "MOVEP Y:qq,ea", h_movep_yqq_ea, 0, 0, 1 },
    { "0000100sW1MMMRRR01pppppp", "MOVEP pp,P", h_movep_pp_p, 0, 0, 1 },
    { "000000001WMMMRRR0Sqqqqqq", "MOVEP qq,P", h_movep_qq_p, 0, 0, 1 },
    { "0000100sW1dddddd00pppppp", "MOVEP pp,D", h_movep_pp_d, 0, 0, 1 },
    { "00000100W1dddddd1q0qqqqq", "MOVEP X:qq,D", h_movep_xqq_d, 0, 0, 1 },
    { "00000100W1dddddd0q1qqqqq", "MOVEP Y:qq,D", h_movep_yqq_d, 0, 0, 1 },
    { "0000101001110RRR1WDDDDDD", "MOVE X:(Rn+xxxx)", h_move_xl, 0, 0, 2 },
    { "0000101101110RRR1WDDDDDD", "MOVE Y:(Rn+xxxx)", h_move_yl, 0, 0, 2 },
    { "0000001aaaaaaRRR1a0WDDDD", "MOVE X:(Rn+xxx)", h_move_xs, 0, 0, 1 },
    { "0000001aaaaaaRRR1a1WDDDD", "MOVE Y:(Rn+xxx)", h_move_ys, 0, 0, 1 },
    { "00000100010MMRRR000ddddd", "LUA", h_lua_ea, 0, 0, 1 },
    { "0000010000aaaRRRaaaadddd", "LUA rel", h_lua_rel, 0, 0, 1 },
    { "0000010011000RRR000ddddd", "LRA Rn", h_lra_r, 0, 0, 1 },
    { "0000010001000000010ddddd", "LRA", h_lra_l, 0, 0, 2 },
    { "0000101S11MMMRRR110i0000", "VSL", h_vsl, 0, 0, 1 },
    { NULL, NULL, NULL, 0, 0, 0 },
};

static int table_ready;

static void table_init(void)
{
    for(entry *e = table; e->pattern; e++) {
        uint32_t mask = 0, value = 0;
        for(int i = 0; i < 24; i++) {
            char ch = e->pattern[i];
            if(ch == '0' || ch == '1') {
                mask |= 1u << (23 - i);
                if(ch == '1') value |= 1u << (23 - i);
            }
        }
        e->mask = mask;
        e->value = value;
        if(!e->words) e->words = 1;
    }
    /* most fixed bits first, so specific encodings win over general ones */
    int n = 0;
    while(table[n].pattern) n++;
    for(int i = 1; i < n; i++) {
        entry t = table[i];
        int bits_t = __builtin_popcount(t.mask);
        int j = i - 1;
        while(j >= 0 && __builtin_popcount(table[j].mask) < bits_t) {
            table[j + 1] = table[j];
            j--;
        }
        table[j + 1] = t;
    }
    table_ready = 1;
}

static const entry *lookup(uint32_t op)
{
    if(!table_ready) table_init();
    for(const entry *e = table; e->pattern; e++) {
        if((op & e->mask) == e->value) return e;
    }
    return NULL;
}

/* An instruction with a parallel move field: bits 23..20 non-zero, or the class II X:R / R:Y moves. */
static int is_parallel(uint32_t op)
{
    if(op & 0xF00000) return 1;
    if((op & 0xFE4000) == 0x080000) return 1;
    return 0;
}

static int has_ext_parallel(uint32_t op)
{
    /* absolute address or immediate in an X/Y/L/X:R/R:Y move: MMMRRR = 110x00 with the ea form */
    uint32_t f = op >> 8;
    uint32_t top = f >> 12;
    if(top >= 8) return 0;
    if(top >= 4) {
        return bit(op, 14) && (bits(op, 13, 8) == 0x30 || bits(op, 13, 8) == 0x34);
    }
    if(top == 1 || (op & 0xFE4000) == 0x080000) {
        return bits(op, 13, 8) == 0x30 || bits(op, 13, 8) == 0x34;
    }
    return 0;
}

int dsp563_length(const dsp563_bus *bus, uint32_t pc)
{
    uint32_t op = bus->read(bus->ctx, DSP563_P, pc & M24) & M24;
    if(is_parallel(op)) {
        return has_ext_parallel(op) ? 2 : 1;
    }
    const entry *e = lookup(op);
    if(!e) return 1;
    if(e->words == 2) return 2;
    /* instructions with an ea field use a second word for absolute/immediate modes */
    for(int i = 0; i < 24; i++) {
        if(e->pattern[i] == 'M') {
            uint32_t m = fld(e, op, 'M'), r = fld(e, op, 'R');
            int mbits = 0;
            for(int k = 0; k < 24; k++) if(e->pattern[k] == 'M') mbits++;
            if(mbits == 3 && m == 6) return 2;
            (void)r;
            break;
        }
    }
    return 1;
}

const char *dsp563_mnemonic(uint32_t op)
{
    if(is_parallel(op)) return "ALU/MOVE";
    const entry *e = lookup(op & M24);
    return e ? e->name : NULL;
}

/* ---------------------------------------------------------------------------------------------------- */

void dsp563_reset(dsp563_state *s)
{
    memset(s, 0, sizeof(*s));
    for(int i = 0; i < 8; i++) s->m[i] = M24;
    s->sr = 0xC00300;             /* CP1 CP0 set, I1 I0 set */
    s->omr = 0;
    s->pc = 0;
}

/* loop end check after an instruction completed sequentially at address `pc` */
static void loop_end(dsp563_state *s, uint32_t pc_of_insn, int words)
{
    if(!(s->sr & SR_LF)) return;
    if(((pc_of_insn + (uint32_t)words - 1) & M24) != s->la) return;
    if(s->sr & SR_FV) {
        s->pc = s->ssh[s->sp & 15];
        return;
    }
    if(s->lc <= 1 && !((s->sr & SR_SC) && s->lc == 0)) {
        end_loop(s);              /* falls through to LA + 1 */
        return;
    }
    s->lc = (s->lc - 1) & M24;
    s->pc = s->ssh[s->sp & 15];
}

/* which accumulator a parallel ALU op writes: 0 A, 1 B, -1 none */
int dsp563_move_alu_conflict;

static int alu_dest(uint32_t opb)
{
    if(opb & 0x80) return (opb >> 3) & 1;
    uint32_t jjj = (opb >> 4) & 7, kkk = opb & 7;
    int d = (opb >> 3) & 1;
    if(jjj == 0 && (kkk == 0 || kkk == 3 || kkk == 5 || kkk == 7)) return -1;
    if(jjj == 1 && kkk == 5) return 1;           /* MAX/MAXM write B */
    if(jjj >= 4 && (kkk == 5 || kkk == 7)) return -1;
    return d;
}

static int execute(ctx *c)
{
    dsp563_state *s = c->s;
    uint32_t op = c->op;
    memcpy(c->rsave, s->r, sizeof(c->rsave));
    if(is_parallel(op)) {
        /* IFcc / IFcc.U: 0010 0000 001u CCCC */
        if((op & 0xFFE000) == 0x202000) {
            uint32_t cc = bits(op, 11, 8);
            int upd = bit(op, 12);
            if(cond(s, cc)) {
                uint32_t keep = s->sr;
                int ok = alu_parallel(c, op & 0xFF);
                if(!upd) s->sr = keep;
                return ok;
            }
            return 1;
        }
        pmove p;
        if(!pmove_prepare(c, &p)) return 0;
        /* the ALU works on the values from before the move; its result wins over a move to the same accumulator */
        dsp563_state before = *s;
        ctx ac = *c;
        ac.s = &before;
        if(!alu_parallel(&ac, op & 0xFF)) return 0;
        int dest = alu_dest(op & 0xFF);
        dsp563_move_alu_conflict = 0;
        for(int i = 0; i < p.count; i++) {
            if(dest < 0) break;
            if(p.w[i].kind == 1 && p.w[i].code >= 0x08 && p.w[i].code <= 0x0F && (int)(p.w[i].code & 1) == dest) dsp563_move_alu_conflict = 1;
            if(p.w[i].kind == 3 && ((p.w[i].code & 3) == (uint32_t)dest || (p.w[i].code & 6) == 6) && (p.w[i].code == 0 || p.w[i].code == 1 || p.w[i].code >= 4)) dsp563_move_alu_conflict = 1;
        }
        pmove_commit(c, &p);
        if(dest == 0 || dest == 2) s->a = before.a;
        if(dest == 1 || dest == 2) s->b = before.b;
        s->sr = before.sr;
        return 1;
    }
    const entry *e = lookup(op);
    if(!e) return 0;
    current_entry = e;
    return e->fn(c);
}

int dsp563_step(dsp563_state *s, const dsp563_bus *bus)
{
    ctx c;
    c.s = s;
    c.bus = bus;
    s->exception = DSP563_EXC_NONE;
    if(s->halted) {
        return 1;
    }
    int repeat = s->rep_pending;
    s->rep_pending = 0;
    uint32_t pc = s->pc;
    int words = dsp563_length(bus, pc);
    c.pc = pc;
    c.next = (pc + (uint32_t)words) & M24;
    c.op = rd(&c, DSP563_P, pc);
    uint32_t iterations = 1;
    if(repeat) {
        iterations = s->lc;
        if(iterations == 0) iterations = 0x10000;   /* LC = 0 repeats 65,536 times */
    }
    for(uint32_t i = 0; i < iterations; i++) {
        c.jumped = 0;
        c.ext_used = 0;
        if(!execute(&c)) {
            s->exception = DSP563_EXC_ILLEGAL;
            break;
        }
        if(repeat) s->lc = (s->lc - 1) & M24;
        s->instructions++;
        s->cycles += words;
        if(c.jumped) break;
    }
    if(repeat) {
        s->lc = s->rep_saved_lc;
    }
    if(c.jumped) {
        s->irq_fast = 0;                           /* a jump in a fast interrupt leaves it */
        return 0;
    }
    s->pc = c.next;
    if(s->irq_fast) {                              /* the second vector word done: back to the program */
        if(s->pc == ((s->irq_vector + 2) & M24) && !s->rep_pending) {
            s->irq_fast = 0;
            s->pc = s->irq_return;
            return 0;
        }
        return 1;
    }
    if(!s->rep_pending) {
        uint32_t before = s->pc;
        loop_end(s, pc, words);
        return s->pc == before;
    }
    return 1;
}

/* ---------------------------------------------------------------------------------------------------- */
/* interrupts */

int dsp563_interrupt_allowed(const dsp563_state *s, int ipl)
{
    int mask = (int)((s->sr >> 8) & 3);
    return ipl >= 3 || ipl >= mask;
}

uint32_t dsp563_exception_vector(int exception)
{
    switch(exception) {
    case DSP563_EXC_STACK: return 0x02;
    case DSP563_EXC_TRAP: return 0x08;
    case DSP563_EXC_ILLEGAL: return 0x04;
    default: return 0;
    }
}

void dsp563_interrupt(dsp563_state *s, const dsp563_bus *bus, uint32_t vector, int ipl)
{
    s->halted = 0;
    s->irq_fast = 1;
    s->irq_vector = vector & M24;
    s->irq_return = s->pc;
    s->irq_ipl = (uint32_t)(ipl & 3);
    s->pc = vector & M24;
    /* the two vector words run now: fast interrupts are not interruptible */
    for(int i = 0; i < 2 && s->irq_fast; i++) {
        dsp563_step(s, bus);
    }
    if(s->irq_fast) {                              /* a single two-word instruction ended exactly at vector + 2 */
        s->irq_fast = 0;
        s->pc = s->irq_return;
    }
}
