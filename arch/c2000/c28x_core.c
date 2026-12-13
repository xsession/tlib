/*
 * TMS320C28x CPU core: addressing, flags, interrupts, repeat and the base instruction set.
 * FPU32 and VCU-I instructions are in c28x_fpu.c and c28x_vcu.c.
 *
 * Semantics follow SPRU430F; the notes refer to its instruction pages.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <string.h>

#include "c28x_core.h"
#include "c28x_internal.h"

/* ---------------------------------------------------------------- memory */

uint16_t c28_rd16(c28_state *s, const c28_bus *b, uint32_t a)
{
    (void)s;
    return b->rd16(b->ctx, a & C28_ADDR_MASK);
}

void c28_wr16(c28_state *s, const c28_bus *b, uint32_t a, uint16_t v)
{
    (void)s;
    b->wr16(b->ctx, a & C28_ADDR_MASK, v);
}

uint32_t c28_rd32(c28_state *s, const c28_bus *b, uint32_t a)
{
    (void)s;
    return b->rd32(b->ctx, a & C28_ADDR_MASK & ~1u);
}

void c28_wr32(c28_state *s, const c28_bus *b, uint32_t a, uint32_t v)
{
    (void)s;
    b->wr32(b->ctx, a & C28_ADDR_MASK & ~1u, v);
}

static uint16_t prog16(const c28_bus *b, uint32_t a)
{
    return b->fetch(b->ctx, a & C28_ADDR_MASK);
}

static uint32_t prog32(const c28_bus *b, uint32_t a)
{
    a &= C28_ADDR_MASK & ~1u;
    return b->fetch(b->ctx, a) | ((uint32_t)b->fetch(b->ctx, a + 1) << 16);
}

/* ---------------------------------------------------------------- flags */

static inline void st0_set(c28_state *s, uint16_t bit, int on)
{
    s->st0 = on ? (s->st0 | bit) : (s->st0 & ~bit);
}

void c28_nz32(c28_state *s, uint32_t v)
{
    st0_set(s, C28_ST0_Z, v == 0);
    st0_set(s, C28_ST0_N, (v >> 31) & 1);
}

void c28_nz16(c28_state *s, uint16_t v)
{
    st0_set(s, C28_ST0_Z, v == 0);
    st0_set(s, C28_ST0_N, (v >> 15) & 1);
}

static inline int flag(const c28_state *s, uint16_t bit)
{
    return (s->st0 & bit) != 0;
}

static void ovc_add(c28_state *s, int delta)
{
    int ovc = (int8_t)(((s->st0 >> C28_ST0_OVC_SHIFT) & 0x3F) << 2) >> 2;
    ovc += delta;
    s->st0 = (uint16_t)((s->st0 & ~C28_ST0_OVC) | ((ovc & 0x3F) << C28_ST0_OVC_SHIFT));
}

static int ovc_get(const c28_state *s)
{
    return (int8_t)(((s->st0 >> C28_ST0_OVC_SHIFT) & 0x3F) << 2) >> 2;
}

enum { CARRY_SET_CLEAR, CARRY_SET_ONLY, CARRY_CLEAR_ONLY, CARRY_NONE };

/*
 * ACC-style 32-bit add/subtract: r = a + b + cin (sub: a - b - (1 - cin)). Sets C (sub: no
 * borrow), V (sticky), OVC (OVM = 0) or saturates (OVM = 1), then N and Z of the result.
 */
static uint32_t acc_arith(c28_state *s, uint32_t a, uint32_t b, int sub, int cin, int cmode)
{
    uint64_t r64;
    uint32_t r;
    int carry, pos_ov, neg_ov;
    if(!sub) {
        r64 = (uint64_t)a + b + (unsigned)cin;
        r = (uint32_t)r64;
        carry = (int)(r64 >> 32);
        pos_ov = !(a >> 31) && !(b >> 31) && (r >> 31);
        neg_ov = (a >> 31) && (b >> 31) && !(r >> 31);
    } else {
        r64 = (uint64_t)a - b - (unsigned)(1 - cin);
        r = (uint32_t)r64;
        carry = (uint64_t)a >= (uint64_t)b + (unsigned)(1 - cin);   /* no borrow */
        pos_ov = !(a >> 31) && (b >> 31) && (r >> 31);
        neg_ov = (a >> 31) && !(b >> 31) && !(r >> 31);
    }
    switch(cmode) {
    case CARRY_SET_CLEAR: st0_set(s, C28_ST0_C, carry); break;
    case CARRY_SET_ONLY: if(carry) { s->st0 |= C28_ST0_C; } break;
    case CARRY_CLEAR_ONLY: if(!carry) { s->st0 &= ~C28_ST0_C; } break;
    default: break;
    }
    if(pos_ov || neg_ov) {
        s->st0 |= C28_ST0_V;
        if(flag(s, C28_ST0_OVM)) {
            r = pos_ov ? 0x7FFFFFFFu : 0x80000000u;
        } else {
            ovc_add(s, pos_ov ? 1 : -1);
        }
    }
    c28_nz32(s, r);
    return r;
}

/* Unsigned 32-bit add/subtract (ADDUL/SUBUL): C, V (signed overflow), OVCU counts the
 * carry (add) or borrow (subtract); no saturation. */
static uint32_t uns_arith(c28_state *s, uint32_t a, uint32_t b, int sub)
{
    uint32_t r = sub ? a - b : a + b;
    int carry = sub ? a >= b : r < a;
    int ov = sub ? (((a ^ b) & (a ^ r)) >> 31) : ((~(a ^ b) & (a ^ r)) >> 31);
    st0_set(s, C28_ST0_C, carry);
    if(ov) {
        s->st0 |= C28_ST0_V;
    }
    if(sub ? !carry : carry) {
        ovc_add(s, sub ? -1 : 1);
    }
    c28_nz32(s, r);
    return r;
}

/* 16-bit add/subtract with N, Z, C, V (no OVC, no saturation). */
static uint16_t arith16(c28_state *s, uint16_t a, uint16_t b, int sub)
{
    uint32_t r32;
    uint16_t r;
    int carry, ov;
    if(!sub) {
        r32 = (uint32_t)a + b;
        r = (uint16_t)r32;
        carry = r32 >> 16;
        ov = !((a ^ b) & 0x8000) && ((a ^ r) & 0x8000);
    } else {
        r = (uint16_t)(a - b);
        carry = a >= b;
        ov = ((a ^ b) & 0x8000) && ((a ^ r) & 0x8000);
    }
    st0_set(s, C28_ST0_C, carry);
    if(ov) {
        s->st0 |= C28_ST0_V;
    }
    c28_nz16(s, r);
    return r;
}

/* Compare (infinite precision sign): N, Z, C. */
static void cmp16(c28_state *s, uint16_t a, uint16_t b)
{
    int32_t d = (int32_t)(int16_t)a - (int32_t)(int16_t)b;
    st0_set(s, C28_ST0_N, d < 0);
    st0_set(s, C28_ST0_Z, a == b);
    st0_set(s, C28_ST0_C, a >= b);
}

static void cmp32(c28_state *s, uint32_t a, uint32_t b)
{
    int64_t d = (int64_t)(int32_t)a - (int64_t)(int32_t)b;
    st0_set(s, C28_ST0_N, d < 0);
    st0_set(s, C28_ST0_Z, a == b);
    st0_set(s, C28_ST0_C, a >= b);
}

/* P shifted by the product shift mode. */
uint32_t c28_p_shifted(const c28_state *s, uint32_t p)
{
    int pm = (s->st0 >> C28_ST0_PM_SHIFT) & 7;
    switch(pm) {
    case 0: return p << 1;
    case 1: return p;
    case 5:
        if(s->st1 & C28_ST1_AMODE) {
            return p << 4;
        }
        /* fall through */
    default: return (uint32_t)((int32_t)p >> (pm - 1));
    }
}

/* PM selection of a 38-bit product (IMPYL etc.): P = temp << PM within the low 38 bits */
static uint32_t pm_select38(const c28_state *s, int64_t prod)
{
    int pm = (s->st0 >> C28_ST0_PM_SHIFT) & 7;
    uint64_t t = (uint64_t)prod;
    switch(pm) {
    case 0: return (uint32_t)(t << 1);
    case 1: return (uint32_t)t;
    case 5:
        if(s->st1 & C28_ST1_AMODE) {
            return (uint32_t)(t << 4);
        }
        /* fall through */
    default: return (uint32_t)(t >> (pm - 1));
    }
}

int c28_cond(c28_state *s, int c)
{
    int z = flag(s, C28_ST0_Z), n = flag(s, C28_ST0_N), cy = flag(s, C28_ST0_C), v = flag(s, C28_ST0_V);
    int tc = flag(s, C28_ST0_TC);
    switch(c & 15) {
    case 0: return !z;
    case 1: return z;
    case 2: return !z && !n;
    case 3: return !n;
    case 4: return n;
    case 5: return z || n;
    case 6: return cy && !z;
    case 7: return cy;
    case 8: return !cy;
    case 9: return !cy || z;
    case 10: s->st0 &= ~C28_ST0_V; return !v;     /* testing V clears it */
    case 11: s->st0 &= ~C28_ST0_V; return v;
    case 12: return !tc;
    case 13: return tc;
    case 14: return 1;                            /* NBIO: BIO input low (tied active) */
    default: return 1;
    }
}

/* ---------------------------------------------------------------- addressing */

enum { LOC_MEM, LOC_REG };
enum {
    R_AR0 = 0,  /* .. R_AR7 = 7 (16-bit) / XAR0..XAR7 (32-bit) */
    R_AH = 8, R_AL, R_PH, R_PL, R_T, R_SP, R_ACC, R_P, R_XT, R_NONE
};

static inline uint32_t sp_addr(uint32_t v)
{
    return v & 0xFFFF;
}

static uint16_t rcadd16(uint16_t a, uint16_t b, int sub)
{
    /* reverse-carry add / reverse-borrow subtract */
    uint16_t ra = 0, rb = 0;
    for(int i = 0; i < 16; i++) {
        ra |= ((a >> i) & 1) << (15 - i);
        rb |= ((b >> i) & 1) << (15 - i);
    }
    uint16_t r = sub ? (uint16_t)(ra - rb) : (uint16_t)(ra + rb);
    uint16_t out = 0;
    for(int i = 0; i < 16; i++) {
        out |= ((r >> i) & 1) << (15 - i);
    }
    return out;
}

static void set_arp(c28_state *s, int n)
{
    s->st1 = (uint16_t)((s->st1 & ~C28_ST1_ARP) | ((n & 7) << C28_ST1_ARP_SHIFT));
}

static int arp(const c28_state *s)
{
    return (s->st1 >> C28_ST1_ARP_SHIFT) & 7;
}

/*
 * Resolve a loc16/loc32 field (applying pointer side effects once). size: 1 or 2 words.
 * byte: set for MOVB-style byte access (*+XARn[offset] selects the byte by offset bit 0).
 */
void c28_resolve(c28_state *s, uint32_t loc, int size, c28_loc *l, int byte)
{
    uint32_t hi = (loc >> 6) & 3, mid = (loc >> 3) & 7, lo = loc & 7;
    int amode = (s->st1 & C28_ST1_AMODE) != 0;
    l->kind = LOC_MEM;
    l->byte_hi = 0;
    if(hi < 2 && amode) {
        l->addr = ((uint32_t)(s->dp & 0xFFFE) << 6) | (loc & 0x7F);
        return;
    }
    switch(hi) {
    case 0:
        l->addr = ((uint32_t)s->dp << 6) | (loc & 0x3F);
        return;
    case 1:
        l->addr = sp_addr(s->sp - (loc & 0x3F));
        return;
    case 2:
        switch(mid) {
        case 0: l->addr = s->xar[lo]; s->xar[lo] += size; set_arp(s, lo); return;
        case 1: s->xar[lo] -= size; l->addr = s->xar[lo]; set_arp(s, lo); return;
        case 2:
        case 3: {
            uint32_t off = s->xar[mid - 2] & 0xFFFF;
            set_arp(s, lo);
            if(byte) {
                l->addr = s->xar[lo] + (off >> 1);
                l->byte_hi = off & 1;
            } else {
                l->addr = s->xar[lo] + off;
            }
            return;
        }
        case 4:
            l->kind = LOC_REG;
            l->reg = lo;                  /* ARn / XARn */
            return;
        case 5:
            if(lo < 6) {
                static const uint8_t r16[6] = { R_AH, R_AL, R_PH, R_PL, R_T, R_SP };
                static const uint8_t r32[6] = { R_ACC, R_ACC, R_P, R_P, R_XT, R_NONE };
                l->kind = LOC_REG;
                l->reg = size == 2 ? r32[lo] : r16[lo];
                return;
            } else {
                int n = arp(s);
                uint16_t ar = (uint16_t)s->xar[n];
                l->addr = s->xar[n];
                ar = rcadd16(ar, (uint16_t)s->xar[0], lo == 7);
                s->xar[n] = (s->xar[n] & 0xFFFF0000u) | ar;
                return;
            }
        case 6: {
            int n = arp(s);
            l->addr = s->xar[n];
            set_arp(s, lo);
            return;
        }
        default: {
            int n = arp(s);
            switch(lo) {
            case 0: l->addr = s->xar[n]; return;
            case 1: l->addr = s->xar[n]; s->xar[n] += size; return;
            case 2: l->addr = s->xar[n]; s->xar[n] -= size; return;
            case 3: l->addr = s->xar[n]; s->xar[n] += s->xar[0] & 0xFFFF; return;
            case 4: l->addr = s->xar[n]; s->xar[n] -= s->xar[0] & 0xFFFF; return;
            case 5: l->addr = s->sp; s->sp = (uint16_t)(s->sp + size); return;
            case 6: s->sp = (uint16_t)(s->sp - size); l->addr = s->sp; return;
            default:
                set_arp(s, 6);
                if(amode) {
                    /* *+XAR6[AR1%++]: buffer size XAR1(31:16) + 1, index XAR1(15:0) */
                    uint32_t idx = s->xar[1] & 0xFFFF, top = s->xar[1] >> 16;
                    l->addr = s->xar[6] + idx;
                    idx = idx == top ? 0 : idx + size;
                    s->xar[1] = (s->xar[1] & 0xFFFF0000u) | (idx & 0xFFFF);
                } else {
                    /* *AR6%++: XAR6(7:0) wraps at AR1(7:0) */
                    l->addr = s->xar[6];
                    if((s->xar[6] & 0xFF) == (s->xar[1] & 0xFF)) {
                        s->xar[6] &= ~0xFFu;
                    } else {
                        s->xar[6] = (s->xar[6] & 0xFFFF0000u) | ((s->xar[6] + size) & 0xFFFF);
                    }
                }
                return;
            }
        }
        }
    default:
        if(amode) {
            /* C2xLP: *op, ARPn with XAR(ARP) */
            int n = arp(s);
            l->addr = s->xar[n];
            switch(mid) {
            case 0: s->xar[n] += size; break;
            case 1: s->xar[n] -= size; break;
            case 2: s->xar[n] += s->xar[0] & 0xFFFF; break;
            case 3: s->xar[n] -= s->xar[0] & 0xFFFF; break;
            case 4:
            case 5: {
                uint16_t ar = rcadd16((uint16_t)s->xar[n], (uint16_t)s->xar[0], mid == 5);
                s->xar[n] = (s->xar[n] & 0xFFFF0000u) | ar;
                break;
            }
            default: break;
            }
            set_arp(s, lo);
            return;
        }
        set_arp(s, lo);
        if(byte) {
            l->addr = s->xar[lo] + (mid >> 1);
            l->byte_hi = mid & 1;
        } else {
            l->addr = s->xar[lo] + mid;
        }
        return;
    }
}

uint16_t c28_ld16(c28_state *s, const c28_bus *b, const c28_loc *l)
{
    if(l->kind == LOC_MEM) {
        return c28_rd16(s, b, l->addr);
    }
    switch(l->reg) {
    case R_AH: return (uint16_t)(s->acc >> 16);
    case R_AL: return (uint16_t)s->acc;
    case R_PH: return (uint16_t)(s->p >> 16);
    case R_PL: return (uint16_t)s->p;
    case R_T: return (uint16_t)(s->xt >> 16);
    case R_SP: return s->sp;
    default: return l->reg < 8 ? (uint16_t)s->xar[l->reg] : 0;
    }
}

/* Store; returns 1 if the destination was AH or AL (instructions then set N/Z on it). */
int c28_st16(c28_state *s, const c28_bus *b, const c28_loc *l, uint16_t v)
{
    if(l->kind == LOC_MEM) {
        c28_wr16(s, b, l->addr, v);
        return 0;
    }
    switch(l->reg) {
    case R_AH: s->acc = (s->acc & 0xFFFF) | ((uint32_t)v << 16); return 1;
    case R_AL: s->acc = (s->acc & 0xFFFF0000u) | v; return 1;
    case R_PH: s->p = (s->p & 0xFFFF) | ((uint32_t)v << 16); return 0;
    case R_PL: s->p = (s->p & 0xFFFF0000u) | v; return 0;
    case R_T: s->xt = (s->xt & 0xFFFF) | ((uint32_t)v << 16); return 0;
    case R_SP: s->sp = v; return 0;
    default:
        if(l->reg < 8) {
            s->xar[l->reg] = (s->xar[l->reg] & 0xFFFF0000u) | v;
        }
        return 0;
    }
}

uint32_t c28_ld32(c28_state *s, const c28_bus *b, const c28_loc *l)
{
    if(l->kind == LOC_MEM) {
        return c28_rd32(s, b, l->addr);
    }
    switch(l->reg) {
    case R_ACC: return s->acc;
    case R_P: return s->p;
    case R_XT: return s->xt;
    default: return l->reg < 8 ? s->xar[l->reg] : 0;
    }
}

int c28_st32(c28_state *s, const c28_bus *b, const c28_loc *l, uint32_t v)
{
    if(l->kind == LOC_MEM) {
        c28_wr32(s, b, l->addr, v);
        return 0;
    }
    switch(l->reg) {
    case R_ACC: s->acc = v; return 1;
    case R_P: s->p = v; return 0;
    case R_XT: s->xt = v; return 0;
    default:
        if(l->reg < 8) {
            s->xar[l->reg] = v;
        }
        return 0;
    }
}

/* byte access (MOVB): the LSB of the word, or the MSB for an odd *+XARn[offset] */
static uint8_t ld8(c28_state *s, const c28_bus *b, const c28_loc *l)
{
    uint16_t w = c28_ld16(s, b, l);
    return (uint8_t)(l->byte_hi ? w >> 8 : w);
}

static int st8(c28_state *s, const c28_bus *b, const c28_loc *l, uint8_t v)
{
    uint16_t w = c28_ld16(s, b, l);
    w = l->byte_hi ? (uint16_t)((w & 0x00FF) | (v << 8)) : (uint16_t)((w & 0xFF00) | v);
    return c28_st16(s, b, l, w);
}

/* ---------------------------------------------------------------- stack */

void c28_push16(c28_state *s, const c28_bus *b, uint16_t v)
{
    c28_wr16(s, b, s->sp, v);
    s->sp++;
}

uint16_t c28_pop16(c28_state *s, const c28_bus *b)
{
    s->sp--;
    return c28_rd16(s, b, s->sp);
}

void c28_push32(c28_state *s, const c28_bus *b, uint32_t v)
{
    c28_wr32(s, b, s->sp, v);
    s->sp += 2;
}

uint32_t c28_pop32(c28_state *s, const c28_bus *b)
{
    s->sp -= 2;
    return c28_rd32(s, b, s->sp);
}

/* ---------------------------------------------------------------- reset / interrupts */

void c28_reset(c28_state *s)
{
    uint8_t fpu = s->has_fpu, vcu = s->has_vcu, tmu = s->has_tmu;
    memset(s, 0, sizeof(*s));
    s->has_fpu = fpu;
    s->has_vcu = vcu;
    s->has_tmu = tmu;
    s->sp = 0x0400;
    s->st1 = 0x080B;            /* INTM, DBGM, VMAP, M0M1MAP */
    s->pc = 0x3FFFC0;           /* the glue loads the reset vector */
    s->rptc = -1;
}

void c28_raise(c28_state *s, uint16_t mask)
{
    s->ifr |= mask;
}

int c28_interruptible(const c28_state *s)
{
    return !(s->st1 & C28_ST1_INTM);
}

static uint32_t vector_address(c28_state *s, const c28_bus *b, int vec)
{
    if(b->vector) {
        return b->vector(b->ctx, vec) & C28_ADDR_MASK;
    }
    uint32_t base = (s->st1 & C28_ST1_VMAP) ? 0x3FFFC0 : 0x000000;
    return c28_rd32(s, b, base + 2 * vec) & C28_ADDR_MASK;
}

/* Interrupt / TRAP context save (SPRU430 TRAP): returns to `ret`. */
static void enter_isr(c28_state *s, const c28_bus *b, int vec, uint32_t ret)
{
    uint32_t target = vector_address(s, b, vec);
    s->sp++;
    c28_wr32(s, b, s->sp, ((s->xt >> 16) << 16) | s->st0);   s->sp += 2;
    c28_wr32(s, b, s->sp, s->acc);                            s->sp += 2;
    c28_wr32(s, b, s->sp, s->p);                              s->sp += 2;
    c28_wr32(s, b, s->sp, (s->xar[1] << 16) | (s->xar[0] & 0xFFFF)); s->sp += 2;
    c28_wr32(s, b, s->sp, ((uint32_t)s->dp << 16) | s->st1);  s->sp += 2;
    c28_wr32(s, b, s->sp, s->ier);                            s->sp += 2;   /* DBGSTAT:IER */
    c28_wr32(s, b, s->sp, ret & C28_ADDR_MASK);               s->sp += 2;
    s->st1 |= C28_ST1_INTM | C28_ST1_DBGM;
    s->st1 &= ~(C28_ST1_EALLOW | C28_ST1_LOOP | C28_ST1_IDLESTAT);
    /* the repeat block is suspended (RA -> RAS) */
    if(s->rb & (1u << 30)) {
        s->rb = (s->rb & ~(1u << 30)) | (1u << 31);
    } else {
        s->rb &= ~(1u << 31);
    }
    s->pc = target;
}

static void leave_isr(c28_state *s, const c28_bus *b)
{
    uint32_t v;
    s->sp -= 2; s->pc = c28_rd32(s, b, s->sp) & C28_ADDR_MASK;
    s->sp -= 2; s->ier = (uint16_t)c28_rd32(s, b, s->sp);
    s->sp -= 2; v = c28_rd32(s, b, s->sp);
    s->dp = (uint16_t)(v >> 16);
    /* LOOP, IDLESTAT and M0M1MAP are not restored */
    s->st1 = (uint16_t)((v & ~(C28_ST1_LOOP | C28_ST1_IDLESTAT | C28_ST1_M0M1MAP)) |
                        (s->st1 & (C28_ST1_LOOP | C28_ST1_IDLESTAT | C28_ST1_M0M1MAP)));
    s->sp -= 2; v = c28_rd32(s, b, s->sp);
    s->xar[0] = (s->xar[0] & 0xFFFF0000u) | (v & 0xFFFF);
    s->xar[1] = (s->xar[1] & 0xFFFF0000u) | (v >> 16);
    s->sp -= 2; s->p = c28_rd32(s, b, s->sp);
    s->sp -= 2; s->acc = c28_rd32(s, b, s->sp);
    s->sp -= 2; v = c28_rd32(s, b, s->sp);
    s->st0 = (uint16_t)v;
    s->xt = (s->xt & 0xFFFF) | (v & 0xFFFF0000u);
    s->sp -= 1;
    if(s->rb & (1u << 31)) {
        s->rb = (s->rb & ~(1u << 31)) | (1u << 30);
    }
}

int c28_interrupt(c28_state *s, const c28_bus *b)
{
    uint16_t pending = s->ifr & s->ier;
    if(!pending || (s->st1 & C28_ST1_INTM)) {
        return 0;
    }
    /* INT1 highest ... INT14, DLOGINT, RTOSINT */
    int bit = __builtin_ctz(pending);
    s->ifr &= ~(1u << bit);
    enter_isr(s, b, C28_VEC_INT1 + bit, s->pc);   /* saves IER with the bit still set */
    s->ier &= ~(1u << bit);
    return 1;
}

int c28_take_nmi(c28_state *s, const c28_bus *b)
{
    enter_isr(s, b, C28_VEC_NMI, s->pc);
    return 1;
}

/* ---------------------------------------------------------------- execution */

static void illegal(c28_state *s, const c28_bus *b, uint32_t pc)
{
    enter_isr(s, b, C28_VEC_ILLEGAL, pc);
}

/* product of two 16-bit values */
static inline uint32_t mul16s(uint16_t a, uint16_t b)
{
    return (uint32_t)((int32_t)(int16_t)a * (int32_t)(int16_t)b);
}

static uint32_t shl_acc_flags(c28_state *s, uint32_t v, int n)
{
    /* logical shift left by n (1..16) with C = last bit out */
    st0_set(s, C28_ST0_C, (v >> (32 - n)) & 1);
    v <<= n;
    c28_nz32(s, v);
    return v;
}

static void exec_base(c28_state *s, const c28_bus *b, c28_insn *d, uint32_t pc, uint32_t *next, uint32_t *ev, int rpt_i);

/* Cycles of the program-flow instructions (SPRU430), taken / not taken: TI's software delays (SysCtl_delay, DSP28x_usDelay) count on
 * them. Everything else counts one cycle. */
static uint32_t flow_cycles(int op, int taken)
{
    switch(op) {
    case OP_B: case OP_SB: case OP_XB_COND: case OP_XCALL_COND: case OP_XRETC:
        return taken ? 7 : 4;
    case OP_BF: case OP_SBF_EQ: case OP_SBF_NEQ: case OP_SBF_TC: case OP_SBF_NTC:
    case OP_LB_22: case OP_LB_XAR7: case OP_LC_22: case OP_LC_XAR7: case OP_LCR_22: case OP_LCR_XARN: case OP_FFC: case OP_LRETR:
    case OP_XB_AL: case OP_XCALL_AL: case OP_XB_ARPN: case OP_XCALL_ARPN:
        return 4;
    case OP_BANZ: case OP_BAR_EQ: case OP_BAR_NEQ:
    case OP_XBANZ_IND: case OP_XBANZ_INC: case OP_XBANZ_DEC: case OP_XBANZ_INC0: case OP_XBANZ_DEC0:
    case OP_XBANZ_ARPN: case OP_XBANZ_INC_ARPN: case OP_XBANZ_DEC_ARPN: case OP_XBANZ_INC0_ARPN: case OP_XBANZ_DEC0_ARPN:
        return taken ? 4 : 2;
    case OP_LRET: case OP_LRETE: case OP_IRET: case OP_INTR: case OP_INTR_NMI: case OP_INTR_EMU: case OP_TRAP:
        return 8;
    default:
        return 1;
    }
}

uint32_t c28_step(c28_state *s, const c28_bus *b)
{
    uint32_t pc = s->pc & C28_ADDR_MASK;
    uint32_t ev = 0;
    c28_insn d;
    uint16_t w1 = prog16(b, pc);
    uint16_t w2 = prog16(b, pc + 1);
    int words = c28_decode(w1, w2, &d);
    s->last_w1 = w1;
    s->last_w2 = w2;
    s->cycles = 1;
    if(!words) {
        illegal(s, b, pc);
        return C28_EV_ILLEGAL | C28_EV_BRANCH;
    }
    uint32_t next = pc + words;
    int reps = 1;
    if(s->rptc >= 0 && s->rpt_pc == pc) {
        if(c28_repeatable(d.op)) {
            reps = s->rptc + 1;
        }
        s->rptc = -1;
    }
    for(int i = 0; i < reps; i++) {
        if(d.op >= OP_FIRST_FPU && !s->has_fpu && c28_is_fpu_op(d.op)) {
            illegal(s, b, pc);
            return C28_EV_ILLEGAL | C28_EV_BRANCH;
        }
        if(c28_is_tmu_op(d.op) && !s->has_tmu) {
            illegal(s, b, pc);
            return C28_EV_ILLEGAL | C28_EV_BRANCH;
        }
        if(c28_is_fpu_op(d.op)) {
            c28_exec_fpu(s, b, &d, pc, &next, &ev, i);
        } else if(c28_is_vcu_op(d.op)) {
            if(!s->has_vcu) {
                illegal(s, b, pc);
                return C28_EV_ILLEGAL | C28_EV_BRANCH;
            }
            c28_exec_vcu(s, b, &d, pc, &next, &ev, i);
        } else {
            exec_base(s, b, &d, pc, &next, &ev, i);
        }
        if(ev & (C28_EV_ILLEGAL | C28_EV_INTR)) {
            s->cycles = flow_cycles(d.op, 1);
            return ev | C28_EV_BRANCH;
        }
    }
    s->cycles = reps > 1 ? (uint32_t)reps : flow_cycles(d.op, next != pc + words);
    /* repeat block */
    if((s->rb & (1u << 30)) && next == pc + words && ((next & 0x7F) == ((s->rb >> 16) & 0x7F))) {
        uint32_t rc = s->rb & 0xFFFF;
        if(rc) {
            s->rb = (s->rb & 0xFFFF0000u) | (rc - 1);
            next -= (s->rb >> 23) & 0x7F;
            ev |= C28_EV_BRANCH;
        } else {
            s->rb &= ~(1u << 30);
        }
    }
    if(next != pc + words) {
        ev |= C28_EV_BRANCH;
    }
    s->pc = next & C28_ADDR_MASK;
    return ev;
}

#define F(ch) C28_F(d, ch)
#define LOC16(l) c28_resolve(s, F('L'), 1, &(l), 0)
#define LOC32(l) c28_resolve(s, F('L'), 2, &(l), 0)
#define AL ((uint16_t)s->acc)
#define AH ((uint16_t)(s->acc >> 16))
#define SET_AL(v) (s->acc = (s->acc & 0xFFFF0000u) | (uint16_t)(v))
#define SET_AH(v) (s->acc = (s->acc & 0xFFFFu) | ((uint32_t)(uint16_t)(v) << 16))
#define T16 ((uint16_t)(s->xt >> 16))
#define SXM flag(s, C28_ST0_SXM)

static inline uint32_t ext16(c28_state *s, uint16_t v)
{
    return SXM ? (uint32_t)(int32_t)(int16_t)v : v;
}

static void call_lc(c28_state *s, const c28_bus *b, uint32_t ret, uint32_t target, uint32_t *next)
{
    c28_push16(s, b, (uint16_t)ret);
    c28_push16(s, b, (uint16_t)((ret >> 16) & 0x3F));
    *next = target & C28_ADDR_MASK;
}

static void call_lcr(c28_state *s, const c28_bus *b, uint32_t ret, uint32_t target, uint32_t *next)
{
    c28_push16(s, b, (uint16_t)s->rpc);
    c28_push16(s, b, (uint16_t)((s->rpc >> 16) & 0x3F));
    s->rpc = ret & C28_ADDR_MASK;
    *next = target & C28_ADDR_MASK;
}

static uint32_t pop_ret(c28_state *s, const c28_bus *b)
{
    uint32_t hi = c28_pop16(s, b);
    uint32_t lo = c28_pop16(s, b);
    return ((hi << 16) | lo) & C28_ADDR_MASK;
}

static void exec_base(c28_state *s, const c28_bus *b, c28_insn *d, uint32_t pc, uint32_t *next, uint32_t *ev, int ri)
{
    c28_loc l;
    uint16_t v16;
    uint32_t v32;
    uint32_t K = F('K');
    switch(d->op) {
    /* ---------------------------------------------------- traps and interrupts */
    case OP_ITRAP0:
    case OP_ITRAP1:
        illegal(s, b, pc);
        *ev |= C28_EV_ILLEGAL;
        return;
    case OP_INTR:
    case OP_INTR_NMI:
    case OP_INTR_EMU:
    case OP_TRAP: {
        int vec;
        if(d->op == OP_TRAP) {
            vec = (int)F('N');
        } else if(d->op == OP_INTR) {
            vec = 1 + (int)F('N');          /* INT1..INT14, DLOGINT, RTOSINT */
            if(vec <= 16) {
                s->ifr &= ~(1u << (vec - 1));
            }
        } else {
            vec = d->op == OP_INTR_NMI ? C28_VEC_NMI : C28_VEC_EMUINT;
        }
        enter_isr(s, b, vec, *next);
        if(d->op == OP_INTR && vec <= 16) {
            s->ier &= ~(1u << (vec - 1));   /* after the context save, as for hardware interrupts */
        }
        *next = s->pc;
        *ev |= C28_EV_INTR;
        return;
    }
    case OP_IRET:
        leave_isr(s, b);
        *next = s->pc;
        return;
    case OP_ABORTI:
        s->st1 &= ~C28_ST1_DBGM;
        return;
    case OP_IACK:
        s->iack = (uint16_t)F('K');
        *ev |= C28_EV_IACK;
        return;
    case OP_IDLE:
        s->st1 |= C28_ST1_IDLESTAT;
        *ev |= C28_EV_IDLE;
        return;
    case OP_RESET:
        *ev |= C28_EV_RESET;
        return;
    case OP_ESTOP0:
    case OP_ESTOP1:
        *ev |= C28_EV_BREAK;
        return;
    case OP_EALLOW: s->st1 |= C28_ST1_EALLOW; return;
    case OP_EDIS: s->st1 &= ~C28_ST1_EALLOW; return;
    case OP_ASP:
        if(s->sp & 1) {
            s->sp++;
            s->st1 |= C28_ST1_SPA;
        } else {
            s->st1 &= ~C28_ST1_SPA;
        }
        return;
    case OP_NASP:
        if(s->st1 & C28_ST1_SPA) {
            s->sp--;
            s->st1 &= ~C28_ST1_SPA;
        }
        return;
    case OP_SETC:
    case OP_CLRC: {
        /* mask bits: SXM OVM TC C INTM DBGM PAGE0 VMAP */
        uint16_t m0 = (uint16_t)(K & 0x0F), m1 = (uint16_t)((K >> 4) & 0x0F);
        uint16_t st0bits = (uint16_t)(((m0 & 1) ? C28_ST0_SXM : 0) | ((m0 & 2) ? C28_ST0_OVM : 0) |
                                      ((m0 & 4) ? C28_ST0_TC : 0) | ((m0 & 8) ? C28_ST0_C : 0));
        uint16_t st1bits = (uint16_t)(((m1 & 1) ? C28_ST1_INTM : 0) | ((m1 & 2) ? C28_ST1_DBGM : 0) |
                                      ((m1 & 4) ? C28_ST1_PAGE0 : 0) | ((m1 & 8) ? C28_ST1_VMAP : 0));
        if(d->op == OP_SETC) {
            s->st0 |= st0bits;
            s->st1 |= st1bits;
        } else {
            s->st0 &= ~st0bits;
            s->st1 &= ~st1bits;
        }
        return;
    }
    case OP_SETC_CNF: return;           /* C27x CNF: no effect on C28x */
    case OP_CLRC_CNF: return;
    case OP_SETC_AMODE: s->st1 |= C28_ST1_AMODE; return;
    case OP_CLRC_AMODE: s->st1 &= ~C28_ST1_AMODE; return;
    case OP_SETC_OBJMODE: s->st1 |= C28_ST1_OBJMODE; return;
    case OP_CLRC_OBJMODE: s->st1 &= ~C28_ST1_OBJMODE; return;
    case OP_SETC_M0M1MAP: s->st1 |= C28_ST1_M0M1MAP; return;
    case OP_CLRC_M0M1MAP: s->st1 &= ~C28_ST1_M0M1MAP; return;
    case OP_SETC_XF: s->st1 |= C28_ST1_XF; return;
    case OP_CLRC_XF: s->st1 &= ~C28_ST1_XF; return;
    case OP_CLRC_OVC: s->st0 &= ~C28_ST0_OVC; return;
    case OP_SPM:
        s->st0 = (uint16_t)((s->st0 & ~C28_ST0_PM) | (F('S') << C28_ST0_PM_SHIFT));
        return;
    case OP_MOV_PM_AL:
    case OP_MOV_PM_AH: {
        uint16_t ax = d->op == OP_MOV_PM_AL ? AL : AH;
        s->st0 = (uint16_t)((s->st0 & ~C28_ST0_PM) | ((ax & 7) << C28_ST0_PM_SHIFT));
        return;
    }
    case OP_ZAPA:
        s->acc = 0;
        s->p = 0;
        s->st0 &= ~C28_ST0_OVC;
        c28_nz32(s, 0);
        return;
    case OP_MOVST0:
        c28_movst0(s, (uint8_t)K);
        return;

    /* ---------------------------------------------------- branches and calls */
    case OP_B:
        if(c28_cond(s, (int)F('C'))) {
            *next = pc + (uint32_t)(int16_t)K;
        }
        return;
    case OP_BF:
        if(c28_cond(s, (int)F('C'))) {
            *next = pc + (uint32_t)(int16_t)K;
        }
        return;
    case OP_SB:
        if(c28_cond(s, (int)F('C'))) {
            *next = pc + (uint32_t)(int8_t)K;
        }
        return;
    case OP_SBF_EQ: if(flag(s, C28_ST0_Z)) { *next = pc + (uint32_t)(int8_t)K; } return;
    case OP_SBF_NEQ: if(!flag(s, C28_ST0_Z)) { *next = pc + (uint32_t)(int8_t)K; } return;
    case OP_SBF_TC: if(flag(s, C28_ST0_TC)) { *next = pc + (uint32_t)(int8_t)K; } return;
    case OP_SBF_NTC: if(!flag(s, C28_ST0_TC)) { *next = pc + (uint32_t)(int8_t)K; } return;
    case OP_BANZ: {
        int n = (int)F('N');
        uint16_t ar = (uint16_t)s->xar[n];
        s->xar[n] = (s->xar[n] & 0xFFFF0000u) | (uint16_t)(ar - 1);
        if(ar != 0) {
            *next = pc + (uint32_t)(int16_t)K;
        }
        return;
    }
    case OP_BAR_EQ:
    case OP_BAR_NEQ: {
        uint16_t a = (uint16_t)s->xar[F('N')], c = (uint16_t)s->xar[F('M')];
        if((a == c) == (d->op == OP_BAR_EQ)) {
            *next = pc + (uint32_t)(int16_t)K;
        }
        return;
    }
    case OP_LB_22: *next = K; return;
    case OP_LB_XAR7: *next = s->xar[7] & C28_ADDR_MASK; return;
    case OP_LC_22: call_lc(s, b, *next, K, next); return;
    case OP_LC_XAR7: call_lc(s, b, *next, s->xar[7], next); return;
    case OP_LCR_22: call_lcr(s, b, *next, K, next); return;
    case OP_LCR_XARN: call_lcr(s, b, *next, s->xar[F('N')], next); return;
    case OP_FFC:
        s->xar[7] = *next & C28_ADDR_MASK;
        *next = K;
        return;
    case OP_LRET: *next = pop_ret(s, b); return;
    case OP_LRETE:
        *next = pop_ret(s, b);
        s->st1 &= ~C28_ST1_INTM;
        return;
    case OP_LRETR:
        *next = s->rpc;
        s->rpc = pop_ret(s, b);
        return;
    case OP_MOV_XARN_PC:
        s->xar[F('N')] = pc & C28_ADDR_MASK;
        return;
    /* C2xLP-compatible program-space forms: upper 6 address bits 0x3F */
    case OP_XB_AL: *next = 0x3F0000 | AL; return;
    case OP_XCALL_AL:
        c28_push16(s, b, (uint16_t)*next);
        *next = 0x3F0000 | AL;
        return;
    case OP_XB_COND:
        if(c28_cond(s, (int)F('C'))) {
            *next = 0x3F0000 | K;
        }
        return;
    case OP_XCALL_COND:
        if(c28_cond(s, (int)F('C'))) {
            c28_push16(s, b, (uint16_t)*next);
            *next = 0x3F0000 | K;
        }
        return;
    case OP_XRETC:
        if(c28_cond(s, (int)F('C'))) {
            *next = 0x3F0000 | c28_pop16(s, b);
        }
        return;
    case OP_XB_ARPN:
        set_arp(s, (int)F('N'));
        *next = 0x3F0000 | K;
        return;
    case OP_XCALL_ARPN:
        set_arp(s, (int)F('N'));
        c28_push16(s, b, (uint16_t)*next);
        *next = 0x3F0000 | K;
        return;
    case OP_XBANZ_IND: case OP_XBANZ_INC: case OP_XBANZ_DEC: case OP_XBANZ_INC0: case OP_XBANZ_DEC0:
    case OP_XBANZ_ARPN: case OP_XBANZ_INC_ARPN: case OP_XBANZ_DEC_ARPN: case OP_XBANZ_INC0_ARPN:
    case OP_XBANZ_DEC0_ARPN: {
        int n = arp(s);
        int taken = (uint16_t)s->xar[n] != 0;
        switch(d->op) {
        case OP_XBANZ_INC: case OP_XBANZ_INC_ARPN: s->xar[n]++; break;
        case OP_XBANZ_DEC: case OP_XBANZ_DEC_ARPN: s->xar[n]--; break;
        case OP_XBANZ_INC0: case OP_XBANZ_INC0_ARPN: s->xar[n] += s->xar[0] & 0xFFFF; break;
        case OP_XBANZ_DEC0: case OP_XBANZ_DEC0_ARPN: s->xar[n] -= s->xar[0] & 0xFFFF; break;
        default: break;
        }
        if(d->op >= OP_XBANZ_ARPN && d->op <= OP_XBANZ_DEC0_ARPN) {
            set_arp(s, (int)F('N'));
        }
        if(taken) {
            *next = 0x3F0000 | K;
        }
        return;
    }
    case OP_LOOPZ:
    case OP_LOOPNZ:
        LOC16(l);
        v16 = (uint16_t)(c28_ld16(s, b, &l) & K);
        c28_nz16(s, v16);
        if((v16 == 0) == (d->op == OP_LOOPZ)) {
            s->st1 |= C28_ST1_LOOP;
            *next = pc;             /* re-executed; interruptible between iterations */
        } else {
            s->st1 &= ~C28_ST1_LOOP;
        }
        return;
    case OP_RPT_I8:
    case OP_RPT_L16:
        if(d->op == OP_RPT_I8) {
            s->rptc = (int32_t)K;
        } else {
            LOC16(l);
            s->rptc = c28_ld16(s, b, &l);
        }
        s->rpt_pc = *next;
        return;
    case OP_RPTB_L16:
    case OP_RPTB_I16: {
        uint32_t rc;
        if(d->op == OP_RPTB_L16) {
            LOC16(l);
            rc = c28_ld16(s, b, &l);
        } else {
            rc = K;
        }
        uint32_t size = F('S');
        uint32_t end = pc + 2 + size;
        s->rb = (1u << 30) | ((size & 0x7F) << 23) | ((end & 0x7F) << 16) | (rc & 0xFFFF);
        return;
    }
    case OP_PUSH_RB: c28_push32(s, b, s->rb); return;
    case OP_POP_RB: s->rb = c28_pop32(s, b); return;

    /* ---------------------------------------------------- stack */
    case OP_PUSH_L16: LOC16(l); c28_push16(s, b, c28_ld16(s, b, &l)); return;
    case OP_POP_L16: LOC16(l); v16 = c28_pop16(s, b); if(c28_st16(s, b, &l, v16)) { c28_nz16(s, v16); } return;
    case OP_PUSH_RPC: c28_push32(s, b, s->rpc); return;
    case OP_POP_RPC: s->rpc = c28_pop32(s, b) & C28_ADDR_MASK; return;
    case OP_PUSH_ST0: c28_push16(s, b, s->st0); return;
    case OP_POP_ST0: s->st0 = c28_pop16(s, b); return;
    case OP_PUSH_ST1: c28_push16(s, b, s->st1); return;
    case OP_POP_ST1: s->st1 = c28_pop16(s, b); return;
    case OP_PUSH_DP: c28_push16(s, b, s->dp); return;
    case OP_POP_DP: s->dp = c28_pop16(s, b); return;
    case OP_PUSH_IFR: c28_push16(s, b, s->ifr); return;
    case OP_POP_IFR: s->ifr = c28_pop16(s, b); return;
    case OP_PUSH_DBGIER: c28_push16(s, b, s->dbgier); return;
    case OP_POP_DBGIER: s->dbgier = c28_pop16(s, b); return;
    case OP_PUSH_P: c28_push32(s, b, s->p); return;
    case OP_POP_P: s->p = c28_pop32(s, b); return;
    case OP_PUSH_DP_ST1: c28_push32(s, b, ((uint32_t)s->dp << 16) | s->st1); return;
    case OP_POP_DP_ST1: v32 = c28_pop32(s, b); s->dp = (uint16_t)(v32 >> 16); s->st1 = (uint16_t)v32; return;
    case OP_PUSH_T_ST0: c28_push32(s, b, (s->xt & 0xFFFF0000u) | s->st0); return;
    case OP_POP_T_ST0: v32 = c28_pop32(s, b); s->xt = (s->xt & 0xFFFF) | (v32 & 0xFFFF0000u); s->st0 = (uint16_t)v32; return;
    case OP_PUSH_AR1_AR0: case OP_PUSH_AR3_AR2: case OP_PUSH_AR5_AR4: {
        int n = d->op == OP_PUSH_AR1_AR0 ? 0 : d->op == OP_PUSH_AR3_AR2 ? 2 : 4;
        c28_push32(s, b, ((s->xar[n + 1] & 0xFFFF) << 16) | (s->xar[n] & 0xFFFF));
        return;
    }
    case OP_POP_AR1_AR0: case OP_POP_AR3_AR2: case OP_POP_AR5_AR4: {
        int n = d->op == OP_POP_AR1_AR0 ? 0 : d->op == OP_POP_AR3_AR2 ? 2 : 4;
        v32 = c28_pop32(s, b);
        s->xar[n] = (s->xar[n] & 0xFFFF0000u) | (v32 & 0xFFFF);
        s->xar[n + 1] = (s->xar[n + 1] & 0xFFFF0000u) | (v32 >> 16);
        return;
    }
    case OP_PUSH_AR1H_AR0H: c28_push32(s, b, (s->xar[1] & 0xFFFF0000u) | (s->xar[0] >> 16)); return;
    case OP_POP_AR1H_AR0H:
        v32 = c28_pop32(s, b);
        s->xar[0] = (s->xar[0] & 0xFFFF) | (v32 << 16);
        s->xar[1] = (s->xar[1] & 0xFFFF) | (v32 & 0xFFFF0000u);
        return;

    /* ---------------------------------------------------- ACC arithmetic */
    case OP_ADD_ACC_L16:
        LOC16(l);
        s->acc = acc_arith(s, s->acc, ext16(s, c28_ld16(s, b, &l)), 0, 0, CARRY_SET_CLEAR);
        return;
    case OP_ADD_ACC_L16_SH:
    case OP_SUB_ACC_L16_SH:
    case OP_MOV_ACC_L16_SH: {
        LOC16(l);
        int sh = (int)F('S');
        v32 = ext16(s, c28_ld16(s, b, &l)) << sh;
        if(d->op == OP_MOV_ACC_L16_SH) {
            s->acc = v32;
            c28_nz32(s, v32);
        } else {
            s->acc = acc_arith(s, s->acc, v32, d->op == OP_SUB_ACC_L16_SH, d->op == OP_SUB_ACC_L16_SH, CARRY_SET_CLEAR);
        }
        return;
    }
    case OP_ADD_ACC_L16_SH16:
        LOC16(l);
        s->acc = acc_arith(s, s->acc, (uint32_t)c28_ld16(s, b, &l) << 16, 0, 0, CARRY_SET_ONLY);
        return;
    case OP_SUB_ACC_L16_SH16:
        LOC16(l);
        s->acc = acc_arith(s, s->acc, (uint32_t)c28_ld16(s, b, &l) << 16, 1, 1, CARRY_CLEAR_ONLY);
        return;
    case OP_MOV_ACC_L16_SH16:
        LOC16(l);
        s->acc = (uint32_t)c28_ld16(s, b, &l) << 16;
        c28_nz32(s, s->acc);
        return;
    case OP_ADD_ACC_L16_T:
    case OP_SUB_ACC_L16_T:
    case OP_MOV_ACC_L16_T:
        LOC16(l);
        v32 = ext16(s, c28_ld16(s, b, &l)) << (T16 & 15);
        if(d->op == OP_MOV_ACC_L16_T) {
            s->acc = v32;
            c28_nz32(s, v32);
        } else {
            s->acc = acc_arith(s, s->acc, v32, d->op == OP_SUB_ACC_L16_T, d->op == OP_SUB_ACC_L16_T, CARRY_SET_CLEAR);
        }
        return;
    case OP_SUB_ACC_L16:
        LOC16(l);
        s->acc = acc_arith(s, s->acc, ext16(s, c28_ld16(s, b, &l)), 1, 1, CARRY_SET_CLEAR);
        return;
    case OP_ADD_ACC_I16_SH:
    case OP_SUB_ACC_I16_SH:
        v32 = ext16(s, (uint16_t)K) << F('S');
        s->acc = acc_arith(s, s->acc, v32, d->op == OP_SUB_ACC_I16_SH, d->op == OP_SUB_ACC_I16_SH, CARRY_SET_CLEAR);
        return;
    case OP_MOV_ACC_I16_SH:
        s->acc = ext16(s, (uint16_t)K) << F('S');
        c28_nz32(s, s->acc);
        return;
    case OP_ADDB_ACC_I8: s->acc = acc_arith(s, s->acc, K, 0, 0, CARRY_SET_CLEAR); return;
    case OP_SUBB_ACC_I8: s->acc = acc_arith(s, s->acc, K, 1, 1, CARRY_SET_CLEAR); return;
    case OP_MOVB_ACC_I8: s->acc = K; c28_nz32(s, s->acc); return;
    case OP_ADDU_ACC_L16: LOC16(l); s->acc = acc_arith(s, s->acc, c28_ld16(s, b, &l), 0, 0, CARRY_SET_CLEAR); return;
    case OP_SUBU_ACC_L16: LOC16(l); s->acc = acc_arith(s, s->acc, c28_ld16(s, b, &l), 1, 1, CARRY_SET_CLEAR); return;
    case OP_ADDCU_ACC_L16:
        LOC16(l);
        s->acc = acc_arith(s, s->acc, c28_ld16(s, b, &l), 0, flag(s, C28_ST0_C), CARRY_SET_CLEAR);
        return;
    case OP_SBBU_ACC_L16:
        LOC16(l);
        s->acc = acc_arith(s, s->acc, c28_ld16(s, b, &l), 1, flag(s, C28_ST0_C), CARRY_SET_CLEAR);
        return;
    case OP_MOVU_ACC_L16:
        LOC16(l);
        s->acc = c28_ld16(s, b, &l);
        c28_nz32(s, s->acc);
        return;
    case OP_MOV_ACC_L16:
        LOC16(l);
        s->acc = ext16(s, c28_ld16(s, b, &l));
        c28_nz32(s, s->acc);
        return;
    case OP_ADDL_ACC_L32: LOC32(l); s->acc = acc_arith(s, s->acc, c28_ld32(s, b, &l), 0, 0, CARRY_SET_CLEAR); return;
    case OP_SUBL_ACC_L32: LOC32(l); s->acc = acc_arith(s, s->acc, c28_ld32(s, b, &l), 1, 1, CARRY_SET_CLEAR); return;
    case OP_ADDCL:
        LOC32(l);
        s->acc = acc_arith(s, s->acc, c28_ld32(s, b, &l), 0, flag(s, C28_ST0_C), CARRY_SET_CLEAR);
        return;
    case OP_SUBBL:
        LOC32(l);
        s->acc = acc_arith(s, s->acc, c28_ld32(s, b, &l), 1, flag(s, C28_ST0_C), CARRY_SET_CLEAR);
        return;
    case OP_ADDUL_ACC: LOC32(l); s->acc = uns_arith(s, s->acc, c28_ld32(s, b, &l), 0); return;
    case OP_SUBUL_ACC: LOC32(l); s->acc = uns_arith(s, s->acc, c28_ld32(s, b, &l), 1); return;
    case OP_ADDUL_P: LOC32(l); s->p = uns_arith(s, s->p, c28_ld32(s, b, &l), 0); return;
    case OP_SUBUL_P: LOC32(l); s->p = uns_arith(s, s->p, c28_ld32(s, b, &l), 1); return;
    case OP_ADDL_L32_ACC:
    case OP_SUBL_L32_ACC:
    case OP_SUBRL: {
        LOC32(l);
        uint32_t m = c28_ld32(s, b, &l);
        uint32_t r;
        if(d->op == OP_ADDL_L32_ACC) {
            r = acc_arith(s, m, s->acc, 0, 0, CARRY_SET_CLEAR);
        } else if(d->op == OP_SUBL_L32_ACC) {
            r = acc_arith(s, m, s->acc, 1, 1, CARRY_SET_CLEAR);
        } else {
            r = acc_arith(s, s->acc, m, 1, 1, CARRY_SET_CLEAR);
        }
        c28_st32(s, b, &l, r);
        return;
    }
    case OP_MOVL_ACC_L32: LOC32(l); s->acc = c28_ld32(s, b, &l); c28_nz32(s, s->acc); return;
    case OP_MOVL_L32_ACC: LOC32(l); if(c28_st32(s, b, &l, s->acc)) { c28_nz32(s, s->acc); } return;
    case OP_MOVL_L32_ACC_COND:
        LOC32(l);
        if(c28_cond(s, (int)F('C'))) {
            c28_st32(s, b, &l, s->acc);
        }
        return;
    case OP_CMPL_ACC_L32: LOC32(l); cmp32(s, s->acc, c28_ld32(s, b, &l)); return;
    case OP_CMPL_ACC_P_PM: cmp32(s, s->acc, c28_p_shifted(s, s->p)); return;
    case OP_ADDL_ACC_P_PM: s->acc = acc_arith(s, s->acc, c28_p_shifted(s, s->p), 0, 0, CARRY_SET_CLEAR); return;
    case OP_SUBL_ACC_P_PM: s->acc = acc_arith(s, s->acc, c28_p_shifted(s, s->p), 1, 1, CARRY_SET_CLEAR); return;
    case OP_MOVL_ACC_P_PM: s->acc = c28_p_shifted(s, s->p); c28_nz32(s, s->acc); return;
    case OP_MOVL_P_ACC: s->p = s->acc; return;
    case OP_SUBCU_ACC_L16: {
        LOC16(l);
        uint64_t den = (uint64_t)c28_ld16(s, b, &l) << 16;
        uint64_t sh = (uint64_t)s->acc << 1;
        if(sh >= den) {
            s->acc = (uint32_t)(sh - den) + 1;
            s->st0 |= C28_ST0_C;
        } else {
            s->acc = (uint32_t)sh;
            s->st0 &= ~C28_ST0_C;
        }
        c28_nz32(s, s->acc);
        return;
    }
    case OP_SUBCUL: {
        LOC32(l);
        uint64_t den = c28_ld32(s, b, &l);
        uint64_t t = ((uint64_t)s->acc << 1) | (s->p >> 31);
        if(t >= den) {
            s->acc = (uint32_t)(t - den);
            s->p = (s->p << 1) | 1;
            s->st0 |= C28_ST0_C;
        } else {
            s->acc = (uint32_t)t;
            s->p <<= 1;
            s->st0 &= ~C28_ST0_C;
        }
        c28_nz32(s, s->acc);
        return;
    }
    case OP_ABS_ACC:
        if(s->acc == 0x80000000u) {
            s->st0 |= C28_ST0_V;
            if(flag(s, C28_ST0_OVM)) {
                s->acc = 0x7FFFFFFF;
            }
        } else if((int32_t)s->acc < 0) {
            s->acc = (uint32_t)-(int32_t)s->acc;
        }
        s->st0 &= ~C28_ST0_C;
        c28_nz32(s, s->acc);
        return;
    case OP_ABSTC:
        if(s->acc == 0x80000000u) {
            s->st0 |= C28_ST0_V;
            s->st0 ^= C28_ST0_TC;
            if(flag(s, C28_ST0_OVM)) {
                s->acc = 0x7FFFFFFF;
            }
        } else if((int32_t)s->acc < 0) {
            s->acc = (uint32_t)-(int32_t)s->acc;
            s->st0 ^= C28_ST0_TC;
        }
        s->st0 &= ~C28_ST0_C;
        c28_nz32(s, s->acc);
        return;
    case OP_NEG_ACC:
        if(s->acc == 0x80000000u) {
            s->st0 |= C28_ST0_V;
            if(flag(s, C28_ST0_OVM)) {
                s->acc = 0x7FFFFFFF;
            }
        } else {
            s->acc = (uint32_t)-(int32_t)s->acc;
        }
        st0_set(s, C28_ST0_C, s->acc == 0);
        c28_nz32(s, s->acc);
        return;
    case OP_NEGTC:
        if(flag(s, C28_ST0_TC)) {
            if(s->acc == 0x80000000u) {
                s->st0 |= C28_ST0_V;
                if(flag(s, C28_ST0_OVM)) {
                    s->acc = 0x7FFFFFFF;
                }
            } else {
                s->acc = (uint32_t)-(int32_t)s->acc;
            }
            st0_set(s, C28_ST0_C, s->acc == 0);
        }
        c28_nz32(s, s->acc);
        return;
    case OP_NOT_ACC: s->acc = ~s->acc; c28_nz32(s, s->acc); return;
    case OP_SAT_ACC: {
        int ovc = ovc_get(s);
        if(ovc > 0) {
            s->acc = 0x7FFFFFFF;
        } else if(ovc < 0) {
            s->acc = 0x80000000u;
        }
        st0_set(s, C28_ST0_V, ovc != 0);
        s->st0 &= ~(C28_ST0_OVC | C28_ST0_C);
        c28_nz32(s, s->acc);
        return;
    }
    case OP_SAT64: {
        int ovc = ovc_get(s);
        if(ovc > 0) {
            s->acc = 0x7FFFFFFF;
            s->p = 0xFFFFFFFF;
        } else if(ovc < 0) {
            s->acc = 0x80000000u;
            s->p = 0;
        }
        st0_set(s, C28_ST0_V, ovc != 0);
        s->st0 &= ~(C28_ST0_OVC | C28_ST0_C);
        st0_set(s, C28_ST0_Z, s->acc == 0 && s->p == 0);
        st0_set(s, C28_ST0_N, s->acc >> 31);
        return;
    }
    case OP_TEST_ACC: c28_nz32(s, s->acc); return;
    case OP_CSB: {
        uint32_t a = s->acc;
        uint32_t x = (a >> 31) ? ~a : a;
        int n = x ? __builtin_clz(x) : 32;
        s->xt = (s->xt & 0xFFFF) | ((uint32_t)(n - 1) << 16);
        c28_nz32(s, a);
        st0_set(s, C28_ST0_TC, a >> 31);
        return;
    }
    case OP_MAXL:
    case OP_MINL: {
        LOC32(l);
        uint32_t m = c28_ld32(s, b, &l);
        int less = (int32_t)s->acc < (int32_t)m;
        cmp32(s, s->acc, m);
        if(d->op == OP_MAXL ? less : (!less && s->acc != m)) {
            s->acc = m;
            s->st0 |= C28_ST0_V;
        }
        return;
    }
    case OP_MAXCUL:
    case OP_MINCUL: {
        LOC32(l);
        uint32_t m = c28_ld32(s, b, &l);
        /* conditional on the previous comparison of ACC (unsigned, with N/Z from MAXL/MINL) */
        int n = flag(s, C28_ST0_N), z = flag(s, C28_ST0_Z);
        if(d->op == OP_MAXCUL) {
            if(n || (z && s->p < m)) {
                s->p = m;
                s->st0 |= C28_ST0_V;
            }
        } else {
            if(!n && !z) {
                s->p = m;
                s->st0 |= C28_ST0_V;
            } else if(z && s->p > m) {
                s->p = m;
                s->st0 |= C28_ST0_V;
            }
        }
        return;
    }

    /* ---------------------------------------------------- 64-bit ACC:P */
    case OP_ASR64_I: case OP_LSR64_I: case OP_LSL64_I:
    case OP_ASR64_T: case OP_LSR64_T: case OP_LSL64_T: {
        uint64_t v = ((uint64_t)s->acc << 32) | s->p;
        int n = (d->op == OP_ASR64_T || d->op == OP_LSR64_T || d->op == OP_LSL64_T) ? (T16 & 63) : (int)F('S') + 1;
        if(n) {
            if(d->op == OP_LSL64_I || d->op == OP_LSL64_T) {
                st0_set(s, C28_ST0_C, n <= 64 ? (v >> (64 - n)) & 1 : 0);
                v = n >= 64 ? 0 : v << n;
            } else {
                st0_set(s, C28_ST0_C, (v >> (n - 1)) & 1);
                if(d->op == OP_ASR64_I || d->op == OP_ASR64_T) {
                    v = (uint64_t)((int64_t)v >> (n > 63 ? 63 : n));
                } else {
                    v = n >= 64 ? 0 : v >> n;
                }
            }
        }
        s->acc = (uint32_t)(v >> 32);
        s->p = (uint32_t)v;
        st0_set(s, C28_ST0_Z, v == 0);
        st0_set(s, C28_ST0_N, s->acc >> 31);
        return;
    }
    case OP_NEG64: {
        uint64_t v = ((uint64_t)s->acc << 32) | s->p;
        if(v == 0x8000000000000000ull) {
            s->st0 |= C28_ST0_V;
            if(flag(s, C28_ST0_OVM)) {
                v = 0x7FFFFFFFFFFFFFFFull;
            }
        } else {
            v = (uint64_t)-(int64_t)v;
        }
        s->acc = (uint32_t)(v >> 32);
        s->p = (uint32_t)v;
        st0_set(s, C28_ST0_C, v == 0);
        st0_set(s, C28_ST0_Z, v == 0);
        st0_set(s, C28_ST0_N, s->acc >> 31);
        return;
    }
    case OP_CMP64: {
        int v = flag(s, C28_ST0_V), n = (s->acc >> 31) & 1;
        st0_set(s, C28_ST0_N, v ? !n : n);
        st0_set(s, C28_ST0_Z, s->acc == 0 && s->p == 0);
        s->st0 &= ~C28_ST0_V;
        return;
    }

    /* ---------------------------------------------------- shifts */
    case OP_LSL_ACC_I: s->acc = shl_acc_flags(s, s->acc, (int)F('S') + 1); return;
    case OP_LSL_ACC_T: {
        int n = T16 & 15;
        if(n) {
            s->acc = shl_acc_flags(s, s->acc, n);
        } else {
            c28_nz32(s, s->acc);
        }
        return;
    }
    case OP_SFR_ACC_I:
    case OP_SFR_ACC_T: {
        int n = d->op == OP_SFR_ACC_I ? (int)F('S') + 1 : (T16 & 15);
        if(n) {
            st0_set(s, C28_ST0_C, (s->acc >> (n - 1)) & 1);
            s->acc = SXM ? (uint32_t)((int32_t)s->acc >> n) : s->acc >> n;
        }
        c28_nz32(s, s->acc);
        return;
    }
    case OP_LSLL_ACC_T:
    case OP_LSRL_ACC_T:
    case OP_ASRL_ACC_T: {
        int n = T16 & 31;
        if(n) {
            if(d->op == OP_LSLL_ACC_T) {
                st0_set(s, C28_ST0_C, (s->acc >> (32 - n)) & 1);
                s->acc <<= n;
            } else {
                st0_set(s, C28_ST0_C, (s->acc >> (n - 1)) & 1);
                s->acc = d->op == OP_ASRL_ACC_T ? (uint32_t)((int32_t)s->acc >> n) : s->acc >> n;
            }
        }
        c28_nz32(s, s->acc);
        return;
    }
    case OP_ROL: {
        int c = flag(s, C28_ST0_C);
        st0_set(s, C28_ST0_C, s->acc >> 31);
        s->acc = (s->acc << 1) | (uint32_t)c;
        c28_nz32(s, s->acc);
        return;
    }
    case OP_ROR: {
        int c = flag(s, C28_ST0_C);
        st0_set(s, C28_ST0_C, s->acc & 1);
        s->acc = (s->acc >> 1) | ((uint32_t)c << 31);
        c28_nz32(s, s->acc);
        return;
    }
    case OP_LSL_AL_I: case OP_LSL_AH_I: case OP_LSR_AL_I: case OP_LSR_AH_I: case OP_ASR_AL_I: case OP_ASR_AH_I:
    case OP_LSL_AL_T: case OP_LSL_AH_T: case OP_LSR_AL_T: case OP_LSR_AH_T: case OP_ASR_AL_T: case OP_ASR_AH_T: {
        int hi = d->op == OP_LSL_AH_I || d->op == OP_LSR_AH_I || d->op == OP_ASR_AH_I || d->op == OP_LSL_AH_T ||
                 d->op == OP_LSR_AH_T || d->op == OP_ASR_AH_T;
        int byT = d->op >= OP_LSR_AL_T && d->op <= OP_LSL_AH_T;
        int n = byT ? (T16 & 15) : (int)F('S') + 1;
        uint16_t ax = hi ? AH : AL;
        if(n) {
            if(d->op == OP_LSL_AL_I || d->op == OP_LSL_AH_I || d->op == OP_LSL_AL_T || d->op == OP_LSL_AH_T) {
                st0_set(s, C28_ST0_C, (ax >> (16 - n)) & 1);
                ax = (uint16_t)(n >= 16 ? 0 : ax << n);
            } else {
                st0_set(s, C28_ST0_C, (ax >> (n - 1)) & 1);
                if(d->op == OP_ASR_AL_I || d->op == OP_ASR_AH_I || d->op == OP_ASR_AL_T || d->op == OP_ASR_AH_T) {
                    ax = (uint16_t)((int16_t)ax >> (n > 15 ? 15 : n));
                } else {
                    ax = (uint16_t)(n >= 16 ? 0 : ax >> n);
                }
            }
        }
        if(hi) {
            SET_AH(ax);
        } else {
            SET_AL(ax);
        }
        c28_nz16(s, ax);
        return;
    }
    case OP_NORM_IND: case OP_NORM_INC: case OP_NORM_DEC: case OP_NORM_INC0: case OP_NORM_DEC0:
    case OP_NORM_XARN_INC: case OP_NORM_XARN_DEC: {
        /* if ACC is not normalized (bits 31 and 30 equal, ACC != 0): shift left, adjust XARn */
        int n = (d->op == OP_NORM_XARN_INC || d->op == OP_NORM_XARN_DEC) ? (int)F('N') : arp(s);
        if(s->acc != 0 && ((s->acc >> 31) & 1) == ((s->acc >> 30) & 1)) {
            s->acc <<= 1;
            s->st0 &= ~C28_ST0_TC;
            switch(d->op) {
            case OP_NORM_INC: case OP_NORM_XARN_INC: s->xar[n]++; break;
            case OP_NORM_DEC: case OP_NORM_XARN_DEC: s->xar[n]--; break;
            case OP_NORM_INC0: s->xar[n] += s->xar[0] & 0xFFFF; break;
            case OP_NORM_DEC0: s->xar[n] -= s->xar[0] & 0xFFFF; break;
            default: break;
            }
        } else {
            s->st0 |= C28_ST0_TC;
        }
        c28_nz32(s, s->acc);
        return;
    }

    /* ---------------------------------------------------- logic on ACC */
    case OP_AND_ACC_L16: LOC16(l); s->acc &= c28_ld16(s, b, &l); c28_nz32(s, s->acc); return;
    case OP_OR_ACC_L16: LOC16(l); s->acc |= c28_ld16(s, b, &l); c28_nz32(s, s->acc); return;
    case OP_XOR_ACC_L16: LOC16(l); s->acc ^= c28_ld16(s, b, &l); c28_nz32(s, s->acc); return;
    case OP_AND_ACC_I16_SH: s->acc &= (uint32_t)(uint16_t)K << F('S'); c28_nz32(s, s->acc); return;
    case OP_OR_ACC_I16_SH: s->acc |= (uint32_t)(uint16_t)K << F('S'); c28_nz32(s, s->acc); return;
    case OP_XOR_ACC_I16_SH: s->acc ^= (uint32_t)(uint16_t)K << F('S'); c28_nz32(s, s->acc); return;
    case OP_AND_ACC_I16_SH16: s->acc &= K << 16; c28_nz32(s, s->acc); return;
    case OP_OR_ACC_I16_SH16: s->acc |= K << 16; c28_nz32(s, s->acc); return;
    case OP_XOR_ACC_I16_SH16: s->acc ^= K << 16; c28_nz32(s, s->acc); return;

    /* ---------------------------------------------------- AX (AH/AL) operations */
    case OP_ADD_AL_L16: case OP_ADD_AH_L16: case OP_SUB_AL_L16: case OP_SUB_AH_L16: {
        int hi = d->op == OP_ADD_AH_L16 || d->op == OP_SUB_AH_L16;
        LOC16(l);
        uint16_t r = arith16(s, hi ? AH : AL, c28_ld16(s, b, &l), d->op == OP_SUB_AL_L16 || d->op == OP_SUB_AH_L16);
        if(hi) { SET_AH(r); } else { SET_AL(r); }
        return;
    }
    case OP_ADD_L16_AL: case OP_ADD_L16_AH: case OP_SUB_L16_AL: case OP_SUB_L16_AH:
    case OP_SUBR_L16_AL: case OP_SUBR_L16_AH: {
        int hi = d->op == OP_ADD_L16_AH || d->op == OP_SUB_L16_AH || d->op == OP_SUBR_L16_AH;
        LOC16(l);
        uint16_t m = c28_ld16(s, b, &l), ax = hi ? AH : AL, r;
        if(d->op == OP_ADD_L16_AL || d->op == OP_ADD_L16_AH) {
            r = arith16(s, m, ax, 0);
        } else if(d->op == OP_SUB_L16_AL || d->op == OP_SUB_L16_AH) {
            r = arith16(s, m, ax, 1);
        } else {
            r = arith16(s, ax, m, 1);
        }
        c28_st16(s, b, &l, r);
        return;
    }
    case OP_ADD_L16_I16: {
        LOC16(l);
        uint16_t r = arith16(s, c28_ld16(s, b, &l), (uint16_t)K, 0);
        c28_st16(s, b, &l, r);
        return;
    }
    case OP_INC_L16: case OP_DEC_L16: {
        LOC16(l);
        uint16_t r = arith16(s, c28_ld16(s, b, &l), 1, d->op == OP_DEC_L16);
        c28_st16(s, b, &l, r);
        return;
    }
    case OP_ADDB_AL_I8: case OP_ADDB_AH_I8: {
        int hi = d->op == OP_ADDB_AH_I8;
        uint16_t r = arith16(s, hi ? AH : AL, (uint16_t)(int16_t)(int8_t)K, 0);
        if(hi) { SET_AH(r); } else { SET_AL(r); }
        return;
    }
    case OP_CMP_AL_L16: LOC16(l); cmp16(s, AL, c28_ld16(s, b, &l)); return;
    case OP_CMP_AH_L16: LOC16(l); cmp16(s, AH, c28_ld16(s, b, &l)); return;
    case OP_CMP_L16_I16: LOC16(l); cmp16(s, c28_ld16(s, b, &l), (uint16_t)K); return;
    case OP_CMPB_AL_I8: cmp16(s, AL, (uint16_t)K); return;
    case OP_CMPB_AH_I8: cmp16(s, AH, (uint16_t)K); return;
    case OP_NEG_AL: case OP_NEG_AH: {
        int hi = d->op == OP_NEG_AH;
        uint16_t ax = hi ? AH : AL;
        if(ax == 0x8000) {
            s->st0 |= C28_ST0_V;
        } else {
            ax = (uint16_t)-(int16_t)ax;
        }
        st0_set(s, C28_ST0_C, ax == 0);
        if(hi) { SET_AH(ax); } else { SET_AL(ax); }
        c28_nz16(s, ax);
        return;
    }
    case OP_NOT_AL: SET_AL(~AL); c28_nz16(s, AL); return;
    case OP_NOT_AH: SET_AH(~AH); c28_nz16(s, AH); return;
    case OP_SXTB_AL: SET_AL((int16_t)(int8_t)AL); c28_nz16(s, AL); return;
    case OP_SXTB_AH: SET_AH((int16_t)(int8_t)AH); c28_nz16(s, AH); return;
    case OP_FLIP_AL: case OP_FLIP_AH: {
        uint16_t ax = d->op == OP_FLIP_AH ? AH : AL, r = 0;
        for(int i = 0; i < 16; i++) {
            r |= ((ax >> i) & 1) << (15 - i);
        }
        if(d->op == OP_FLIP_AH) { SET_AH(r); } else { SET_AL(r); }
        c28_nz16(s, r);
        return;
    }
    case OP_MAX_AL: case OP_MAX_AH: case OP_MIN_AL: case OP_MIN_AH: {
        int hi = d->op == OP_MAX_AH || d->op == OP_MIN_AH;
        LOC16(l);
        uint16_t m = c28_ld16(s, b, &l), ax = hi ? AH : AL;
        int less = (int16_t)ax < (int16_t)m;
        st0_set(s, C28_ST0_N, less);
        st0_set(s, C28_ST0_Z, ax == m);
        if((d->op == OP_MAX_AL || d->op == OP_MAX_AH) ? less : (!less && ax != m)) {
            if(hi) { SET_AH(m); } else { SET_AL(m); }
            s->st0 |= C28_ST0_V;
        }
        return;
    }
    case OP_AND_AL_L16: case OP_AND_AH_L16: case OP_OR_AL_L16: case OP_OR_AH_L16: case OP_XOR_AL_L16: case OP_XOR_AH_L16: {
        int hi = d->op == OP_AND_AH_L16 || d->op == OP_OR_AH_L16 || d->op == OP_XOR_AH_L16;
        LOC16(l);
        uint16_t m = c28_ld16(s, b, &l), ax = hi ? AH : AL;
        ax = (d->op == OP_AND_AL_L16 || d->op == OP_AND_AH_L16) ? (ax & m) :
             (d->op == OP_OR_AL_L16 || d->op == OP_OR_AH_L16) ? (ax | m) : (ax ^ m);
        if(hi) { SET_AH(ax); } else { SET_AL(ax); }
        c28_nz16(s, ax);
        return;
    }
    case OP_AND_AL_L16_I16: case OP_AND_AH_L16_I16: {
        LOC16(l);
        uint16_t r = (uint16_t)(c28_ld16(s, b, &l) & K);
        if(d->op == OP_AND_AH_L16_I16) { SET_AH(r); } else { SET_AL(r); }
        c28_nz16(s, r);
        return;
    }
    case OP_AND_L16_AL: case OP_AND_L16_AH: case OP_OR_L16_AL: case OP_OR_L16_AH: case OP_XOR_L16_AL: case OP_XOR_L16_AH: {
        int hi = d->op == OP_AND_L16_AH || d->op == OP_OR_L16_AH || d->op == OP_XOR_L16_AH;
        LOC16(l);
        uint16_t m = c28_ld16(s, b, &l), ax = hi ? AH : AL;
        m = (d->op == OP_AND_L16_AL || d->op == OP_AND_L16_AH) ? (m & ax) :
            (d->op == OP_OR_L16_AL || d->op == OP_OR_L16_AH) ? (m | ax) : (m ^ ax);
        c28_st16(s, b, &l, m);
        c28_nz16(s, m);
        return;
    }
    case OP_AND_L16_I16: case OP_OR_L16_I16: case OP_XOR_L16_I16: {
        LOC16(l);
        uint16_t m = c28_ld16(s, b, &l);
        m = d->op == OP_AND_L16_I16 ? (uint16_t)(m & K) : d->op == OP_OR_L16_I16 ? (uint16_t)(m | K) : (uint16_t)(m ^ K);
        c28_st16(s, b, &l, m);
        c28_nz16(s, m);
        return;
    }
    case OP_ANDB_AL_I8: SET_AL(AL & K); c28_nz16(s, AL); return;
    case OP_ANDB_AH_I8: SET_AH(AH & K); c28_nz16(s, AH); return;
    case OP_ORB_AL_I8: SET_AL(AL | K); c28_nz16(s, AL); return;
    case OP_ORB_AH_I8: SET_AH(AH | K); c28_nz16(s, AH); return;
    case OP_XORB_AL_I8: SET_AL(AL ^ K); c28_nz16(s, AL); return;
    case OP_XORB_AH_I8: SET_AH(AH ^ K); c28_nz16(s, AH); return;
    case OP_TBIT_L16_B: LOC16(l); st0_set(s, C28_ST0_TC, (c28_ld16(s, b, &l) >> F('B')) & 1); return;
    case OP_TBIT_L16_T: LOC16(l); st0_set(s, C28_ST0_TC, (c28_ld16(s, b, &l) >> (15 - (T16 & 15))) & 1); return;
    case OP_TSET: case OP_TCLR: {
        LOC16(l);
        uint16_t m = c28_ld16(s, b, &l);
        st0_set(s, C28_ST0_TC, (m >> F('B')) & 1);
        m = d->op == OP_TSET ? (uint16_t)(m | (1u << F('B'))) : (uint16_t)(m & ~(1u << F('B')));
        if(c28_st16(s, b, &l, m)) {
            c28_nz16(s, m);
        }
        return;
    }

    /* ---------------------------------------------------- moves */
    case OP_MOV_AL_L16: LOC16(l); SET_AL(c28_ld16(s, b, &l)); c28_nz16(s, AL); return;
    case OP_MOV_AH_L16: LOC16(l); SET_AH(c28_ld16(s, b, &l)); c28_nz16(s, AH); return;
    case OP_MOV_L16_AL: case OP_MOV_L16_AH:
        LOC16(l);
        v16 = d->op == OP_MOV_L16_AH ? AH : AL;
        if(c28_st16(s, b, &l, v16)) { c28_nz16(s, v16); }
        return;
    case OP_MOV_L16_AL_COND: case OP_MOV_L16_AH_COND:
        LOC16(l);
        if(c28_cond(s, (int)F('C'))) {
            v16 = d->op == OP_MOV_L16_AH_COND ? AH : AL;
            if(c28_st16(s, b, &l, v16)) { c28_nz16(s, v16); }
        }
        return;
    case OP_MOV_L16_I16: LOC16(l); v16 = (uint16_t)K; if(c28_st16(s, b, &l, v16)) { c28_nz16(s, v16); } return;
    case OP_MOV_L16_0: LOC16(l); if(c28_st16(s, b, &l, 0)) { c28_nz16(s, 0); } return;
    case OP_MOVB_AL_I8: SET_AL(K); c28_nz16(s, AL); return;
    case OP_MOVB_AH_I8: SET_AH(K); c28_nz16(s, AH); return;
    case OP_MOV_L16_T: LOC16(l); v16 = T16; if(c28_st16(s, b, &l, v16)) { c28_nz16(s, v16); } return;
    case OP_MOV_T_L16: LOC16(l); s->xt = (s->xt & 0xFFFF) | ((uint32_t)c28_ld16(s, b, &l) << 16); return;
    case OP_MOV_TL_0: s->xt &= 0xFFFF0000u; return;
    case OP_MOVX_TL_L16: LOC16(l); s->xt = (uint32_t)(int32_t)(int16_t)c28_ld16(s, b, &l); return;
    case OP_MOV_PH_L16: LOC16(l); s->p = (s->p & 0xFFFF) | ((uint32_t)c28_ld16(s, b, &l) << 16); return;
    case OP_MOV_PL_L16: LOC16(l); s->p = (s->p & 0xFFFF0000u) | c28_ld16(s, b, &l); return;
    case OP_MOV_L16_P: LOC16(l); v16 = (uint16_t)c28_p_shifted(s, s->p); if(c28_st16(s, b, &l, v16)) { c28_nz16(s, v16); } return;
    case OP_MOVH_L16_P: LOC16(l); v16 = (uint16_t)(c28_p_shifted(s, s->p) >> 16); if(c28_st16(s, b, &l, v16)) { c28_nz16(s, v16); } return;
    case OP_MOV_L16_ACC_SH1: case OP_MOV_L16_ACC_SH: {
        LOC16(l);
        int sh = d->op == OP_MOV_L16_ACC_SH1 ? 1 : (int)F('S') + 1;
        v16 = (uint16_t)(s->acc << sh);
        if(c28_st16(s, b, &l, v16)) { c28_nz16(s, v16); }
        return;
    }
    case OP_MOVH_L16_ACC_SH1: case OP_MOVH_L16_ACC_SH: {
        LOC16(l);
        int sh = d->op == OP_MOVH_L16_ACC_SH1 ? 1 : (int)F('S') + 1;
        v16 = (uint16_t)((s->acc << sh) >> 16);
        if(c28_st16(s, b, &l, v16)) { c28_nz16(s, v16); }
        return;
    }
    case OP_MOV_OVC_L16:
        LOC16(l);
        s->st0 = (uint16_t)((s->st0 & ~C28_ST0_OVC) | (((c28_ld16(s, b, &l) >> 10) & 0x3F) << C28_ST0_OVC_SHIFT));
        return;
    case OP_MOVU_OVC_L16:
        LOC16(l);
        s->st0 = (uint16_t)((s->st0 & ~C28_ST0_OVC) | ((c28_ld16(s, b, &l) & 0x3F) << C28_ST0_OVC_SHIFT));
        return;
    case OP_MOV_L16_OVC:
        LOC16(l);
        v16 = (uint16_t)(s->st0 & C28_ST0_OVC);
        if(c28_st16(s, b, &l, v16)) { c28_nz16(s, v16); }
        return;
    case OP_MOVU_L16_OVC:
        LOC16(l);
        v16 = (uint16_t)((s->st0 >> C28_ST0_OVC_SHIFT) & 0x3F);
        if(c28_st16(s, b, &l, v16)) { c28_nz16(s, v16); }
        return;
    case OP_MOV_L16_IER: LOC16(l); if(c28_st16(s, b, &l, s->ier)) { c28_nz16(s, s->ier); } return;
    case OP_MOV_IER_L16: LOC16(l); s->ier = c28_ld16(s, b, &l); return;
    case OP_AND_IER: s->ier &= (uint16_t)K; return;
    case OP_OR_IER: s->ier |= (uint16_t)K; return;
    case OP_AND_IFR: s->ifr &= (uint16_t)K; return;
    case OP_OR_IFR: s->ifr |= (uint16_t)K; return;
    case OP_MOVW_DP: s->dp = (uint16_t)K; return;
    case OP_MOVZ_DP: s->dp = (uint16_t)K; return;
    case OP_MOV_DP_I10: s->dp = (uint16_t)((s->dp & 0xFC00) | K); return;
    case OP_MOVL_XAR0_L32: case OP_MOVL_XAR1_L32: case OP_MOVL_XAR2_L32: case OP_MOVL_XAR3_L32:
    case OP_MOVL_XAR4_L32: case OP_MOVL_XAR5_L32: case OP_MOVL_XAR6_L32: case OP_MOVL_XAR7_L32: {
        static const uint16_t ops[8] = { OP_MOVL_XAR0_L32, OP_MOVL_XAR1_L32, OP_MOVL_XAR2_L32, OP_MOVL_XAR3_L32,
                                         OP_MOVL_XAR4_L32, OP_MOVL_XAR5_L32, OP_MOVL_XAR6_L32, OP_MOVL_XAR7_L32 };
        int n = 0;
        while(ops[n] != d->op) { n++; }
        LOC32(l);
        s->xar[n] = c28_ld32(s, b, &l);
        return;
    }
    case OP_MOVL_L32_XAR0: case OP_MOVL_L32_XAR1: case OP_MOVL_L32_XAR2: case OP_MOVL_L32_XAR3:
    case OP_MOVL_L32_XAR4: case OP_MOVL_L32_XAR5: case OP_MOVL_L32_XAR6: case OP_MOVL_L32_XAR7: {
        static const uint16_t ops[8] = { OP_MOVL_L32_XAR0, OP_MOVL_L32_XAR1, OP_MOVL_L32_XAR2, OP_MOVL_L32_XAR3,
                                         OP_MOVL_L32_XAR4, OP_MOVL_L32_XAR5, OP_MOVL_L32_XAR6, OP_MOVL_L32_XAR7 };
        int n = 0;
        while(ops[n] != d->op) { n++; }
        uint32_t x = s->xar[n];
        LOC32(l);
        if(c28_st32(s, b, &l, x)) { c28_nz32(s, x); }
        return;
    }
    case OP_MOVL_XAR0123_I22: s->xar[F('N')] = K; return;
    case OP_MOVL_XAR45_I22: s->xar[4 + F('N')] = K; return;
    case OP_MOVL_XAR6_I22: s->xar[6] = K; return;
    case OP_MOVL_XAR7_I22: s->xar[7] = K; return;
    case OP_MOVB_XARN_I8: s->xar[F('N')] = K; return;
    case OP_MOVB_XAR6_I8: s->xar[6] = K; return;
    case OP_MOVB_XAR7_I8: s->xar[7] = K; return;
    case OP_MOVB_AR6_I8: s->xar[6] = (s->xar[6] & 0xFFFF0000u) | K; return;
    case OP_MOVB_AR7_I8: s->xar[7] = (s->xar[7] & 0xFFFF0000u) | K; return;
    case OP_ADDB_XARN_I7: s->xar[F('N')] += K; return;
    case OP_SUBB_XARN_I7: s->xar[F('N')] -= K; return;
    case OP_ADRK: s->xar[arp(s)] += K; return;
    case OP_SBRK: s->xar[arp(s)] -= K; return;
    case OP_ADDB_SP: s->sp = (uint16_t)(s->sp + K); return;
    case OP_SUBB_SP: s->sp = (uint16_t)(s->sp - K); return;
    case OP_MOVZ_ARN_L16: LOC16(l); s->xar[F('N')] = c28_ld16(s, b, &l); return;
    case OP_MOVZ_AR6_L16: LOC16(l); s->xar[6] = c28_ld16(s, b, &l); return;
    case OP_MOVZ_AR7_L16: LOC16(l); s->xar[7] = c28_ld16(s, b, &l); return;
    case OP_MOV_AR6_L16: LOC16(l); s->xar[6] = (s->xar[6] & 0xFFFF0000u) | c28_ld16(s, b, &l); return;
    case OP_MOV_AR7_L16: LOC16(l); s->xar[7] = (s->xar[7] & 0xFFFF0000u) | c28_ld16(s, b, &l); return;
    case OP_MOV_L16_ARN: {
        uint16_t ar = (uint16_t)s->xar[F('N')];
        LOC16(l);
        if(c28_st16(s, b, &l, ar)) { c28_nz16(s, ar); }
        return;
    }
    case OP_MOVL_XT_L32: LOC32(l); s->xt = c28_ld32(s, b, &l); return;
    case OP_MOVL_L32_XT: LOC32(l); if(c28_st32(s, b, &l, s->xt)) { c28_nz32(s, s->xt); } return;
    case OP_MOVL_P_L32: LOC32(l); s->p = c28_ld32(s, b, &l); return;
    case OP_MOVL_L32_P: LOC32(l); if(c28_st32(s, b, &l, s->p)) { c28_nz32(s, s->p); } return;
    case OP_MOVDL: {
        /* XT = [loc32]; [loc32 + 2] = XT (data move) */
        LOC32(l);
        s->xt = c28_ld32(s, b, &l);
        if(l.kind == LOC_MEM) {
            c28_wr32(s, b, (l.addr & ~1u) + 2, s->xt);
        }
        return;
    }
    case OP_DMOV: {
        LOC16(l);
        v16 = c28_ld16(s, b, &l);
        if(l.kind == LOC_MEM) {
            c28_wr16(s, b, l.addr + 1, v16);
        }
        return;
    }
    case OP_MOVB_ALLSB_L16: c28_resolve(s, F('L'), 1, &l, 1); s->acc = (s->acc & 0xFFFF0000u) | ld8(s, b, &l); c28_nz16(s, AL); return;
    case OP_MOVB_AHLSB_L16: c28_resolve(s, F('L'), 1, &l, 1); SET_AH(ld8(s, b, &l)); c28_nz16(s, AH); return;
    case OP_MOVB_ALMSB_L16: c28_resolve(s, F('L'), 1, &l, 1); SET_AL((AL & 0x00FF) | (ld8(s, b, &l) << 8)); c28_nz16(s, AL); return;
    case OP_MOVB_AHMSB_L16: c28_resolve(s, F('L'), 1, &l, 1); SET_AH((AH & 0x00FF) | (ld8(s, b, &l) << 8)); c28_nz16(s, AH); return;
    case OP_MOVB_L16_ALLSB: c28_resolve(s, F('L'), 1, &l, 1); if(st8(s, b, &l, (uint8_t)AL)) { c28_nz16(s, AL); } return;
    case OP_MOVB_L16_AHLSB: c28_resolve(s, F('L'), 1, &l, 1); if(st8(s, b, &l, (uint8_t)AH)) { c28_nz16(s, AH); } return;
    case OP_MOVB_L16_ALMSB: c28_resolve(s, F('L'), 1, &l, 1); if(st8(s, b, &l, (uint8_t)(AL >> 8))) { c28_nz16(s, AL); } return;
    case OP_MOVB_L16_AHMSB: c28_resolve(s, F('L'), 1, &l, 1); if(st8(s, b, &l, (uint8_t)(AH >> 8))) { c28_nz16(s, AH); } return;
    case OP_MOVB_L16_I8_COND:
        LOC16(l);
        if(c28_cond(s, (int)F('C'))) {
            if(c28_st16(s, b, &l, (uint16_t)(K & 0xFF))) {
                c28_nz16(s, (uint16_t)(K & 0xFF));
            }
        }
        return;
    case OP_MOV_ABS_L16: {
        /* MOV *(0:16bit), loc16: the address increments when repeated */
        LOC16(l);
        c28_wr16(s, b, (K + (uint32_t)ri) & 0xFFFF, c28_ld16(s, b, &l));
        return;
    }
    case OP_MOV_L16_ABS:
        LOC16(l);
        v16 = c28_rd16(s, b, (K + (uint32_t)ri) & 0xFFFF);
        if(c28_st16(s, b, &l, v16)) { c28_nz16(s, v16); }
        return;
    case OP_VMOV32_ABS_L32:
    case OP_VMOV32_L32_ABS:
        c28_vmov32_abs(s, b, d);
        return;
    case OP_PREAD_L16_XAR7: {
        LOC16(l);
        uint32_t a = ri == 0 ? s->xar[7] : s->rpt_ptr;
        v16 = prog16(b, a);
        s->rpt_ptr = a + 1;
        if(c28_st16(s, b, &l, v16)) { c28_nz16(s, v16); }
        return;
    }
    case OP_PWRITE_XAR7_L16: {
        LOC16(l);
        uint32_t a = ri == 0 ? s->xar[7] : s->rpt_ptr;
        c28_wr16(s, b, a, c28_ld16(s, b, &l));
        s->rpt_ptr = a + 1;
        return;
    }
    case OP_XPREAD_L16_PMA:
        LOC16(l);
        v16 = prog16(b, 0x3F0000 | ((K + (uint32_t)ri) & 0xFFFF));
        if(c28_st16(s, b, &l, v16)) { c28_nz16(s, v16); }
        return;
    case OP_XPREAD_L16_AL: {
        LOC16(l);
        uint32_t a = ri == 0 ? (0x3F0000u | AL) : s->rpt_ptr;
        v16 = prog16(b, a);
        s->rpt_ptr = 0x3F0000u | ((a + 1) & 0xFFFF);
        if(c28_st16(s, b, &l, v16)) { c28_nz16(s, v16); }
        return;
    }
    case OP_XPWRITE_AL_L16: {
        LOC16(l);
        uint32_t a = ri == 0 ? (0x3F0000u | AL) : s->rpt_ptr;
        c28_wr16(s, b, a, c28_ld16(s, b, &l));
        s->rpt_ptr = 0x3F0000u | ((a + 1) & 0xFFFF);
        return;
    }
    case OP_IN:
        LOC16(l);
        v16 = b->io_rd ? b->io_rd(b->ctx, (K + (uint32_t)ri) & 0xFFFF) : 0;
        if(c28_st16(s, b, &l, v16)) { c28_nz16(s, v16); }
        return;
    case OP_OUT:
    case OP_UOUT:
        LOC16(l);
        if(b->io_wr) {
            b->io_wr(b->ctx, (K + (uint32_t)ri) & 0xFFFF, c28_ld16(s, b, &l));
        }
        return;
    case OP_NOP:
        return;
    case OP_NOP_L16:
        LOC16(l);   /* pointer side effects only */
        return;
    case OP_CMPR_0: case OP_CMPR_1: case OP_CMPR_2: case OP_CMPR_3: {
        uint16_t a = (uint16_t)s->xar[arp(s)], z = (uint16_t)s->xar[0];
        int tc = d->op == OP_CMPR_0 ? a == z : d->op == OP_CMPR_1 ? a < z : d->op == OP_CMPR_2 ? a > z : a != z;
        st0_set(s, C28_ST0_TC, tc);
        return;
    }

    /* ---------------------------------------------------- multiply */
    case OP_MPY_ACC_T_L16: LOC16(l); s->acc = mul16s(T16, c28_ld16(s, b, &l)); c28_nz32(s, s->acc); return;
    case OP_MPY_ACC_L16_I16: {
        LOC16(l);
        v16 = c28_ld16(s, b, &l);
        s->xt = (s->xt & 0xFFFF) | ((uint32_t)v16 << 16);
        s->acc = mul16s(v16, (uint16_t)K);
        c28_nz32(s, s->acc);
        return;
    }
    case OP_MPY_P_T_L16: LOC16(l); s->p = mul16s(T16, c28_ld16(s, b, &l)); return;
    case OP_MPY_P_L16_I16: {
        LOC16(l);
        v16 = c28_ld16(s, b, &l);
        s->xt = (s->xt & 0xFFFF) | ((uint32_t)v16 << 16);
        s->p = mul16s(v16, (uint16_t)K);
        return;
    }
    case OP_MPYU_ACC_T_L16: LOC16(l); s->acc = (uint32_t)T16 * c28_ld16(s, b, &l); c28_nz32(s, s->acc); return;
    case OP_MPYU_P_T_L16: LOC16(l); s->p = (uint32_t)T16 * c28_ld16(s, b, &l); return;
    case OP_MPYXU_ACC_T_L16: LOC16(l); s->acc = (uint32_t)((int32_t)(int16_t)T16 * (int32_t)c28_ld16(s, b, &l)); c28_nz32(s, s->acc); return;
    case OP_MPYXU_P_T_L16: LOC16(l); s->p = (uint32_t)((int32_t)(int16_t)T16 * (int32_t)c28_ld16(s, b, &l)); return;
    case OP_MPYB_P_T_I8: s->p = (uint32_t)((int32_t)(int16_t)T16 * (int32_t)K); return;
    case OP_MPYB_ACC_T_I8: s->acc = (uint32_t)((int32_t)(int16_t)T16 * (int32_t)K); c28_nz32(s, s->acc); return;
    case OP_MPYA_P_T_L16: {
        LOC16(l);
        uint32_t m = mul16s(T16, c28_ld16(s, b, &l));
        s->acc = acc_arith(s, s->acc, c28_p_shifted(s, s->p), 0, 0, CARRY_SET_CLEAR);
        s->p = m;
        return;
    }
    case OP_MPYA_P_L16_I16: {
        LOC16(l);
        v16 = c28_ld16(s, b, &l);
        s->acc = acc_arith(s, s->acc, c28_p_shifted(s, s->p), 0, 0, CARRY_SET_CLEAR);
        s->xt = (s->xt & 0xFFFF) | ((uint32_t)v16 << 16);
        s->p = mul16s(v16, (uint16_t)K);
        return;
    }
    case OP_MPYS_P_T_L16: {
        LOC16(l);
        uint32_t m = mul16s(T16, c28_ld16(s, b, &l));
        s->acc = acc_arith(s, s->acc, c28_p_shifted(s, s->p), 1, 1, CARRY_SET_CLEAR);
        s->p = m;
        return;
    }
    case OP_MOVA_T_L16:
    case OP_MOVS_T_L16:
    case OP_MOVP_T_L16: {
        LOC16(l);
        v16 = c28_ld16(s, b, &l);
        if(d->op == OP_MOVP_T_L16) {
            s->acc = c28_p_shifted(s, s->p);
            c28_nz32(s, s->acc);
        } else {
            s->acc = acc_arith(s, s->acc, c28_p_shifted(s, s->p), d->op == OP_MOVS_T_L16, d->op == OP_MOVS_T_L16, CARRY_SET_CLEAR);
        }
        s->xt = (s->xt & 0xFFFF) | ((uint32_t)v16 << 16);
        return;
    }
    case OP_MOVAD: {
        /* T = [loc16]; [loc16 + 1] = T; ACC = ACC + P << PM */
        LOC16(l);
        v16 = c28_ld16(s, b, &l);
        if(l.kind == LOC_MEM) {
            c28_wr16(s, b, l.addr + 1, v16);
        }
        s->acc = acc_arith(s, s->acc, c28_p_shifted(s, s->p), 0, 0, CARRY_SET_CLEAR);
        s->xt = (s->xt & 0xFFFF) | ((uint32_t)v16 << 16);
        return;
    }
    case OP_MAC_P_L16_PMA:
    case OP_XMAC:
    case OP_XMACD: {
        LOC16(l);
        v16 = c28_ld16(s, b, &l);
        uint32_t pa = d->op == OP_MAC_P_L16_PMA ? ((K + (uint32_t)ri) & 0xFFFF) : (0x3F0000u | ((K + (uint32_t)ri) & 0xFFFF));
        uint16_t pm = prog16(b, pa);
        s->acc = acc_arith(s, s->acc, c28_p_shifted(s, s->p), 0, 0, CARRY_SET_CLEAR);
        s->xt = (s->xt & 0xFFFF) | ((uint32_t)v16 << 16);
        s->p = mul16s(v16, pm);
        if(d->op == OP_XMACD && l.kind == LOC_MEM) {
            c28_wr16(s, b, l.addr + 1, v16);
        }
        return;
    }
    case OP_MAC_P_L16_XAR7:
    case OP_MAC_P_L16_XAR7INC: {
        LOC16(l);
        v16 = c28_ld16(s, b, &l);
        uint16_t pm = prog16(b, s->xar[7]);
        if(d->op == OP_MAC_P_L16_XAR7INC) {
            s->xar[7]++;
        }
        s->acc = acc_arith(s, s->acc, c28_p_shifted(s, s->p), 0, 0, CARRY_SET_CLEAR);
        s->xt = (s->xt & 0xFFFF) | ((uint32_t)v16 << 16);
        s->p = mul16s(v16, pm);
        return;
    }
    case OP_DMAC_XAR7:
    case OP_DMAC_XAR7INC: {
        LOC32(l);
        uint32_t x = c28_ld32(s, b, &l);
        uint32_t t = prog32(b, s->xar[7]);
        if(d->op == OP_DMAC_XAR7INC) {
            s->xar[7] += 2;
        }
        s->xt = x;
        s->acc = acc_arith(s, s->acc, c28_p_shifted(s, mul16s((uint16_t)(x >> 16), (uint16_t)(t >> 16))), 0, 0, CARRY_SET_CLEAR);
        s->p += c28_p_shifted(s, mul16s((uint16_t)x, (uint16_t)t));
        return;
    }
    case OP_SQRA:
    case OP_SQRS: {
        LOC16(l);
        v16 = c28_ld16(s, b, &l);
        s->acc = acc_arith(s, s->acc, c28_p_shifted(s, s->p), d->op == OP_SQRS, d->op == OP_SQRS, CARRY_SET_CLEAR);
        s->xt = (s->xt & 0xFFFF) | ((uint32_t)v16 << 16);
        s->p = mul16s(v16, v16);
        return;
    }
    case OP_ZALR: {
        /* ACC = [loc16] << 16 + 0x8000 (zero ACC low and round) */
        LOC16(l);
        s->acc = ((uint32_t)c28_ld16(s, b, &l) << 16) | 0x8000;
        c28_nz32(s, s->acc);
        return;
    }
    case OP_IMPYL_P_XT_L32: LOC32(l); s->p = pm_select38(s, (int64_t)(int32_t)s->xt * (int32_t)c28_ld32(s, b, &l)); return;
    case OP_IMPYL_ACC_XT_L32:
        LOC32(l);
        s->acc = (uint32_t)((int64_t)(int32_t)s->xt * (int32_t)c28_ld32(s, b, &l));
        c28_nz32(s, s->acc);
        return;
    case OP_IMPYXUL: LOC32(l); s->p = pm_select38(s, (int64_t)(int32_t)s->xt * (int64_t)c28_ld32(s, b, &l)); return;
    case OP_IMPYAL:
    case OP_IMPYSL: {
        LOC32(l);
        int64_t prod = (int64_t)(int32_t)s->xt * (int32_t)c28_ld32(s, b, &l);
        uint64_t r64;
        uint32_t a = s->acc, p = s->p;
        if(d->op == OP_IMPYAL) {
            r64 = (uint64_t)a + p;
            st0_set(s, C28_ST0_C, (int)(r64 >> 32));
            if(r64 >> 32) {
                ovc_add(s, 1);
            }
        } else {
            r64 = (uint64_t)a - p;
            st0_set(s, C28_ST0_C, a >= p);
            if(a < p) {
                ovc_add(s, -1);
            }
        }
        s->acc = (uint32_t)r64;
        if(d->op == OP_IMPYAL ? (!((a ^ p) >> 31) && ((a ^ s->acc) >> 31)) : (((a ^ p) >> 31) && ((a ^ s->acc) >> 31))) {
            s->st0 |= C28_ST0_V;
        }
        c28_nz32(s, s->acc);
        s->p = pm_select38(s, prod);
        return;
    }
    case OP_IMACL_XAR7:
    case OP_IMACL_XAR7INC: {
        LOC32(l);
        int32_t x = (int32_t)c28_ld32(s, b, &l);
        int32_t t = (int32_t)prog32(b, s->xar[7]);
        if(d->op == OP_IMACL_XAR7INC) {
            s->xar[7] += 2;
        }
        uint64_t r64 = (uint64_t)s->acc + s->p;
        uint32_t a = s->acc, p = s->p;
        s->acc = (uint32_t)r64;
        st0_set(s, C28_ST0_C, (int)(r64 >> 32));
        if(r64 >> 32) {
            ovc_add(s, 1);
        }
        if(!((a ^ p) >> 31) && ((a ^ s->acc) >> 31)) {
            s->st0 |= C28_ST0_V;
        }
        c28_nz32(s, s->acc);
        s->p = pm_select38(s, (int64_t)x * t);
        return;
    }
    case OP_QMPYL_P_XT_L32: LOC32(l); s->p = (uint32_t)(((int64_t)(int32_t)s->xt * (int32_t)c28_ld32(s, b, &l)) >> 32); return;
    case OP_QMPYL_ACC_XT_L32:
        LOC32(l);
        s->acc = (uint32_t)(((int64_t)(int32_t)s->xt * (int32_t)c28_ld32(s, b, &l)) >> 32);
        c28_nz32(s, s->acc);
        return;
    case OP_QMPYUL: LOC32(l); s->p = (uint32_t)(((uint64_t)s->xt * c28_ld32(s, b, &l)) >> 32); return;
    case OP_QMPYXUL: LOC32(l); s->p = (uint32_t)(((int64_t)(int32_t)s->xt * (int64_t)c28_ld32(s, b, &l)) >> 32); return;
    case OP_QMPYAL:
    case OP_QMPYSL: {
        LOC32(l);
        uint32_t m = (uint32_t)(((int64_t)(int32_t)s->xt * (int32_t)c28_ld32(s, b, &l)) >> 32);
        s->acc = acc_arith(s, s->acc, c28_p_shifted(s, s->p), d->op == OP_QMPYSL, d->op == OP_QMPYSL, CARRY_SET_CLEAR);
        s->p = m;
        return;
    }
    case OP_QMACL_XAR7:
    case OP_QMACL_XAR7INC: {
        LOC32(l);
        int32_t x = (int32_t)c28_ld32(s, b, &l);
        int32_t t = (int32_t)prog32(b, s->xar[7]);
        if(d->op == OP_QMACL_XAR7INC) {
            s->xar[7] += 2;
        }
        s->acc = acc_arith(s, s->acc, c28_p_shifted(s, s->p), 0, 0, CARRY_SET_CLEAR);
        s->p = (uint32_t)(((int64_t)x * t) >> 32);
        return;
    }
    default:
        illegal(s, b, pc);
        *ev |= C28_EV_ILLEGAL;
        return;
    }
}

/* Repeatable instructions (RPT): those whose pages allow repetition. */
int c28_repeatable(int op)
{
    switch(op) {
    case OP_ADDCU_ACC_L16: case OP_ADDCL: case OP_ADDL_ACC_L32: case OP_ADD_ACC_L16: case OP_ADD_ACC_L16_SH:
    case OP_ADD_ACC_L16_SH16: case OP_ADDU_ACC_L16: case OP_ADDUL_ACC: case OP_ADDUL_P:
    case OP_SUB_ACC_L16: case OP_SUB_ACC_L16_SH: case OP_SUB_ACC_L16_SH16: case OP_SUBU_ACC_L16: case OP_SUBL_ACC_L32:
    case OP_SUBBL: case OP_SBBU_ACC_L16: case OP_SUBUL_ACC: case OP_SUBUL_P: case OP_SUBCU_ACC_L16: case OP_SUBCUL:
    case OP_ADD_ACC_L16_T: case OP_SUB_ACC_L16_T:
    case OP_MAC_P_L16_PMA: case OP_MAC_P_L16_XAR7: case OP_MAC_P_L16_XAR7INC: case OP_XMAC: case OP_XMACD:
    case OP_DMAC_XAR7: case OP_DMAC_XAR7INC: case OP_QMACL_XAR7: case OP_QMACL_XAR7INC:
    case OP_IMACL_XAR7: case OP_IMACL_XAR7INC: case OP_IMPYAL: case OP_IMPYSL: case OP_QMPYAL: case OP_QMPYSL:
    case OP_MPYA_P_T_L16: case OP_MPYS_P_T_L16: case OP_MOVA_T_L16: case OP_MOVS_T_L16: case OP_MOVP_T_L16:
    case OP_MOVAD: case OP_SQRA: case OP_SQRS:
    case OP_MOV_ABS_L16: case OP_MOV_L16_ABS: case OP_MOV_L16_I16: case OP_MOV_L16_0: case OP_MOV_L16_AL:
    case OP_MOV_L16_AH: case OP_MOV_L16_ARN: case OP_MOV_L16_T: case OP_MOV_L16_P: case OP_MOVH_L16_P:
    case OP_MOVL_L32_ACC: case OP_MOVL_L32_P: case OP_MOVL_L32_XT: case OP_MOVL_L32_XAR0: case OP_MOVL_L32_XAR1:
    case OP_MOVL_L32_XAR2: case OP_MOVL_L32_XAR3: case OP_MOVL_L32_XAR4: case OP_MOVL_L32_XAR5:
    case OP_MOVL_L32_XAR6: case OP_MOVL_L32_XAR7: case OP_MOVDL: case OP_DMOV:
    case OP_PREAD_L16_XAR7: case OP_PWRITE_XAR7_L16: case OP_XPREAD_L16_PMA: case OP_XPREAD_L16_AL: case OP_XPWRITE_AL_L16:
    case OP_IN: case OP_OUT: case OP_UOUT: case OP_NOP: case OP_NOP_L16:
    case OP_NORM_IND: case OP_NORM_INC: case OP_NORM_DEC: case OP_NORM_INC0: case OP_NORM_DEC0:
    case OP_NORM_XARN_INC: case OP_NORM_XARN_DEC: case OP_ROL: case OP_ROR: case OP_LSL_ACC_I: case OP_SFR_ACC_I:
    case OP_ASR64_I: case OP_LSR64_I: case OP_LSL64_I: case OP_TBIT_L16_B:
    case OP_PUSH_L16: case OP_POP_L16: case OP_PUSH_P: case OP_POP_P:
    case OP_MACF32_XAR7: case OP_VCMAC_XAR7: case OP_MOV32_M_R: case OP_MOV32_R_M_COND: case OP_MOV16_M_R:
        return 1;
    default:
        return 0;
    }
}
