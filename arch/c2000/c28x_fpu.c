/*
 * TMS320C28x FPU32 instructions (SPRUHS1C chapter 1).
 *
 * Results are computed at once (the 2p pipeline delay is not modelled: correct code never
 * reads a result in its delay slot). Number handling as documented: denormal inputs and
 * negative zero read as +0, NaN as infinity; denormal results become +0 with LUF set,
 * overflows set LVF. MPYF32/ADDF32/SUBF32/MACF32 round to zero unless STF.RND32.
 * EINVF32/EISQRTF32 return the correctly rounded value instead of the ~8-bit estimate (the
 * Newton-Raphson iterations that follow converge to the same result).
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <fenv.h>
#include <math.h>
#include <string.h>

#include "c28x_internal.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define F(ch) C28_F(d, ch)

typedef union { uint32_t u; float f; } fu;

static inline float as_f(uint32_t u)
{
    fu c;
    c.u = u;
    return c.f;
}

static inline uint32_t as_u(float f)
{
    fu c;
    c.f = f;
    return c.u;
}

/* operand as the FPU sees it */
static float fin(uint32_t u)
{
    uint32_t exp = (u >> 23) & 0xFF;
    if(exp == 0) {
        return 0.0f;                                  /* zero, -0, denormal */
    }
    if(exp == 0xFF) {
        return (u >> 31) ? -INFINITY : INFINITY;      /* NaN reads as infinity */
    }
    return as_f(u);
}

static uint32_t fout(c28_state *s, float r, int flags_ok)
{
    uint32_t u = as_u(r);
    uint32_t exp = (u >> 23) & 0xFF;
    if(isnan(r)) {
        return 0x7F800000u;
    }
    if(exp == 0 && (u & 0x7FFFFF)) {
        if(flags_ok) {
            s->stf |= C28_STF_LUF;
        }
        return 0;
    }
    return u;
}

static void set_nzf(c28_state *s, uint32_t v)
{
    s->stf &= ~(C28_STF_NF | C28_STF_ZF);
    if(((v >> 23) & 0xFF) == 0) {
        s->stf |= C28_STF_ZF;
    } else if(v >> 31) {
        s->stf |= C28_STF_NF;
    }
}

static void set_nzi(c28_state *s, uint32_t v)
{
    s->stf &= ~(C28_STF_NI | C28_STF_ZI);
    if(v == 0) {
        s->stf |= C28_STF_ZI;
    }
    if(v >> 31) {
        s->stf |= C28_STF_NI;
    }
}

enum { FADD, FSUB, FMUL };

static uint32_t farith(c28_state *s, int op, uint32_t a, uint32_t b)
{
    volatile float x = fin(a), y = fin(b), r;
    int old = fegetround();
    fesetround((s->stf & C28_STF_RND32) ? FE_TONEAREST : FE_TOWARDZERO);
    feclearexcept(FE_OVERFLOW | FE_UNDERFLOW);
    switch(op) {
    case FADD: r = x + y; break;
    case FSUB: r = x - y; break;
    default: r = x * y; break;
    }
    int ex = fetestexcept(FE_OVERFLOW);
    fesetround(old);
    if(ex || (isinf(r) && !isinf(x) && !isinf(y))) {
        s->stf |= C28_STF_LVF;
    }
    return fout(s, r, 1);
}

static uint32_t tmu_out(c28_state *s, double v)
{
    float r = (float)v;
    if(isinf(r)) {
        s->stf |= C28_STF_LVF;
    } else if(v != 0.0 && fabs(v) < 1.1754943508222875e-38) {
        s->stf |= C28_STF_LUF;
        return 0;
    }
    return fout(s, r, 1);
}

/* compare: ZF/NF like RaH - RbH */
static void fcompare(c28_state *s, uint32_t a, uint32_t b)
{
    float x = fin(a), y = fin(b);
    s->stf &= ~(C28_STF_NF | C28_STF_ZF);
    if(x == y) {
        s->stf |= C28_STF_ZF;
    } else if(x < y) {
        s->stf |= C28_STF_NF;
    }
}

static int fcond(c28_state *s, int c)
{
    int zf = (s->stf & C28_STF_ZF) != 0, nf = (s->stf & C28_STF_NF) != 0, tf = (s->stf & C28_STF_TF) != 0;
    switch(c & 15) {
    case 0: return !zf;
    case 1: return zf;
    case 2: return !zf && !nf;
    case 3: return !nf;
    case 4: return nf;
    case 5: return zf || nf;
    case 10: return tf;
    case 11: return !tf;
    case 12: return (s->stf & C28_STF_LUF) != 0;
    case 13: return (s->stf & C28_STF_LVF) != 0;
    case 14:
    case 15: return 1;
    default: return 0;
    }
}

static uint32_t f_to_i(float x, double lo, double hi, int round)
{
    double v = x;
    if(isnan(x)) {
        v = INFINITY;
    }
    if(round) {
        int old = fegetround();
        fesetround(FE_TONEAREST);
        v = nearbyint(v);
        fesetround(old);
    } else {
        v = trunc(v);
    }
    if(v < lo) {
        v = lo;
    }
    if(v > hi) {
        v = hi;
    }
    return (uint32_t)(int64_t)v;
}

void c28_movst0(c28_state *s, uint8_t m)
{
    /* mask bits: LVF LUF NF NI ZF ZI CI TF */
    if(m & 0x03) {
        int ov = ((m & 1) && (s->stf & C28_STF_LVF)) || ((m & 2) && (s->stf & C28_STF_LUF));
        s->st0 = ov ? (s->st0 | C28_ST0_V) : (s->st0 & ~C28_ST0_V);
        if(m & 1) {
            s->stf &= ~C28_STF_LVF;
        }
        if(m & 2) {
            s->stf &= ~C28_STF_LUF;
        }
    }
    if(m & 0x0C) {
        int n = ((m & 4) && (s->stf & C28_STF_NF)) || ((m & 8) && (s->stf & C28_STF_NI));
        s->st0 = n ? (s->st0 | C28_ST0_N) : (s->st0 & ~C28_ST0_N);
    }
    if(m & 0x30) {
        int z = ((m & 0x10) && (s->stf & C28_STF_ZF)) || ((m & 0x20) && (s->stf & C28_STF_ZI));
        s->st0 = z ? (s->st0 | C28_ST0_Z) : (s->st0 & ~C28_ST0_Z);
    }
    if(m & 0x80) {
        int tf = (s->stf & C28_STF_TF) != 0;
        s->st0 = tf ? (s->st0 | C28_ST0_C | C28_ST0_TC) : (s->st0 & ~(C28_ST0_C | C28_ST0_TC));
    }
}

/* 0xBD/0xBF moves: *(0:16bit) <-> loc32; 0x0F10.. 0x0F2F reach the FPU registers */
void c28_vmov32_abs(c28_state *s, const c28_bus *b, c28_insn *d)
{
    c28_loc l;
    uint32_t addr = d->w2;               /* the special RnH forms have no K field */
    int fpr = s->has_fpu && addr >= 0x0F10 && addr < 0x0F30 && (addr & 3) != 0;
    int n = (int)((addr - 0x0F10) >> 2);
    c28_resolve(s, F('L'), 2, &l, 0);
    if(d->op == OP_VMOV32_ABS_L32) {
        uint32_t v = c28_ld32(s, b, &l);
        if(fpr) {
            s->rh[n] = v;
        } else {
            c28_wr32(s, b, addr, v);
        }
    } else {
        uint32_t v = fpr ? s->rh[n] : c28_rd32(s, b, addr);
        if(c28_st32(s, b, &l, v)) {
            c28_nz32(s, v);
        }
    }
}

void c28_exec_fpu(c28_state *s, const c28_bus *b, c28_insn *d, uint32_t pc, uint32_t *next, uint32_t *ev, int ri)
{
    (void)pc;
    (void)next;
    (void)ev;
    c28_loc l;
    uint32_t *R = s->rh;
    int A = (int)F('A'), B = (int)F('B'), C = (int)F('C'), D = (int)F('D'), E = (int)F('E'), Ff = (int)F('F');
    uint32_t imm = F('I') << 16;
    switch(d->op) {
    case OP_ABSF32:
        R[A] = fout(s, fabsf(fin(R[B])), 0);
        set_nzf(s, R[A]);
        return;
    case OP_ADDF32: R[A] = farith(s, FADD, R[B], R[C]); return;
    case OP_SUBF32: R[A] = farith(s, FSUB, R[B], R[C]); return;
    case OP_MPYF32: R[A] = farith(s, FMUL, R[B], R[C]); return;
    case OP_ADDF32_I: R[A] = farith(s, FADD, imm, R[B]); return;
    case OP_SUBF32_I: R[A] = farith(s, FSUB, imm, R[B]); return;
    case OP_MPYF32_I: R[A] = farith(s, FMUL, imm, R[B]); return;
    case OP_ADDF32_ST: case OP_SUBF32_ST: case OP_MPYF32_ST: {
        c28_resolve(s, F('L'), 2, &l, 0);
        c28_st32(s, b, &l, R[A]);
        int op = d->op == OP_ADDF32_ST ? FADD : d->op == OP_SUBF32_ST ? FSUB : FMUL;
        R[D] = farith(s, op, R[E], R[Ff]);
        return;
    }
    case OP_ADDF32_LD: case OP_SUBF32_LD: case OP_MPYF32_LD: {
        int op = d->op == OP_ADDF32_LD ? FADD : d->op == OP_SUBF32_LD ? FSUB : FMUL;
        uint32_t r = farith(s, op, R[E], R[Ff]);
        c28_resolve(s, F('L'), 2, &l, 0);
        uint32_t v = c28_ld32(s, b, &l);
        R[A] = v;
        set_nzf(s, v);
        set_nzi(s, v);
        R[D] = r;
        return;
    }
    case OP_MPYF32_ADDF32:
    case OP_MPYF32_SUBF32: {
        uint32_t m = farith(s, FMUL, R[B], R[C]);
        uint32_t a = farith(s, d->op == OP_MPYF32_ADDF32 ? FADD : FSUB, R[E], R[Ff]);
        R[A] = m;
        R[D] = a;
        return;
    }
    case OP_MACF32_R3_LD:
    case OP_MACF32_R7_LD: {
        int acc = d->op == OP_MACF32_R3_LD ? 3 : 7, tmp = acc - 1;
        uint32_t sum = farith(s, FADD, R[acc], R[tmp]);
        uint32_t prod = farith(s, FMUL, R[E], R[Ff]);
        c28_resolve(s, F('L'), 2, &l, 0);
        uint32_t v = c28_ld32(s, b, &l);
        R[acc] = sum;
        R[D] = prod;
        R[A] = v;
        return;
    }
    case OP_MACF32_XAR7: {
        /* RPT: alternately R3H += R2H, R2H = product and R7H += R6H, R6H = product */
        int acc = (ri & 1) ? 7 : 3, tmp = acc - 1;
        c28_resolve(s, F('L'), 2, &l, 0);
        uint32_t x = c28_ld32(s, b, &l);
        uint32_t y = b->fetch(b->ctx, s->xar[7] & C28_ADDR_MASK & ~1u) |
                     ((uint32_t)b->fetch(b->ctx, (s->xar[7] & C28_ADDR_MASK & ~1u) + 1) << 16);
        s->xar[7] += 2;
        R[acc] = farith(s, FADD, R[acc], R[tmp]);
        R[tmp] = farith(s, FMUL, x, y);
        return;
    }
    case OP_CMPF32: fcompare(s, R[A], R[B]); return;
    case OP_CMPF32_I: fcompare(s, R[A], imm); return;
    case OP_CMPF32_0: fcompare(s, R[A], 0); return;
    case OP_MAXF32: case OP_MINF32: case OP_MAXF32_I: case OP_MINF32_I:
    case OP_MAXF32_MOV: case OP_MINF32_MOV: {
        int imm_form = d->op == OP_MAXF32_I || d->op == OP_MINF32_I;
        uint32_t other = imm_form ? imm : R[B];
        int max = d->op == OP_MAXF32 || d->op == OP_MAXF32_I || d->op == OP_MAXF32_MOV;
        float x = fin(R[A]), y = fin(other);
        fcompare(s, R[A], other);
        if(max ? x < y : x > y) {
            R[A] = fout(s, y, 0);
            if(d->op == OP_MAXF32_MOV || d->op == OP_MINF32_MOV) {
                R[C] = R[D];
            }
        }
        return;
    }
    case OP_EINVF32: {
        volatile float x = fin(R[B]);
        float r = x == 0.0f ? INFINITY : 1.0f / x;
        if(isinf(r)) {
            s->stf |= C28_STF_LVF;
        }
        R[A] = fout(s, r, 1);
        return;
    }
    case OP_EISQRTF32: {
        volatile float x = fin(R[B]);
        float r = x <= 0.0f ? INFINITY : 1.0f / sqrtf(x);
        if(isinf(r)) {
            s->stf |= C28_STF_LVF;
        }
        R[A] = fout(s, r, 1);
        return;
    }
    /* TMU (type 0): correctly rounded results instead of the hardware's few-LSB error */
    case OP_MPY2PIF32: case OP_DIV2PIF32: {
        double v = d->op == OP_MPY2PIF32 ? fin(R[B]) * (2 * M_PI) : fin(R[B]) / (2 * M_PI);
        R[A] = tmu_out(s, v);
        return;
    }
    case OP_DIVF32: {
        double n = fin(R[B]), q = fin(R[C]);
        if(q == 0.0) {
            s->stf |= C28_STF_LVF;
            R[A] = signbit(n) ? 0xFF800000u : 0x7F800000u;
            return;
        }
        R[A] = tmu_out(s, isinf(n) && isinf(q) ? INFINITY : n / q);
        return;
    }
    case OP_SQRTF32: {
        double v = fin(R[B]);
        if(v < 0.0) {
            s->stf |= C28_STF_LVF;
            v = 0.0;
        }
        R[A] = tmu_out(s, sqrt(v));
        return;
    }
    case OP_SINPUF32: case OP_COSPUF32: {
        double v = fin(R[B]);
        v = isinf(v) ? 0.0 : (v - trunc(v)) * (2 * M_PI);
        R[A] = fout(s, (float)(d->op == OP_SINPUF32 ? sin(v) : cos(v)), 0);
        return;
    }
    case OP_ATANPUF32: {
        double v = fin(R[B]);
        if(fabs(v) > 1.0) {
            s->stf |= C28_STF_LVF;          /* the operand must be a ratio from QUADF32 */
            v = v > 0 ? 1.0 : -1.0;
        }
        R[A] = tmu_out(s, atan(v) / (2 * M_PI));
        return;
    }
    case OP_QUADF32: {
        /* RaH quadrant (0, +-0.25, +-0.5), RbH ratio for ATANPUF32 of y = RcH, x = RdH */
        double y = fin(R[C]), x = fin(R[D]), quadrant, ratio;
        if(x == 0.0 && y == 0.0) {
            quadrant = ratio = 0.0;
        } else if(fabs(y) <= fabs(x)) {
            quadrant = x >= 0.0 ? 0.0 : y >= 0.0 ? 0.5 : -0.5;
            ratio = isinf(x) && isinf(y) ? (signbit(x) == signbit(y) ? 1.0 : -1.0) : y / x;
        } else {
            quadrant = y >= 0.0 ? 0.25 : -0.25;
            ratio = -x / y;
        }
        R[A] = as_u((float)quadrant);
        R[B] = tmu_out(s, ratio);
        return;
    }
    case OP_F32TOI16: R[A] = (uint32_t)(int32_t)(int16_t)f_to_i(fin(R[B]), -32768, 32767, 0); return;
    case OP_F32TOI16R: R[A] = (uint32_t)(int32_t)(int16_t)f_to_i(fin(R[B]), -32768, 32767, 1); return;
    case OP_F32TOUI16: R[A] = f_to_i(fin(R[B]), 0, 65535, 0) & 0xFFFF; return;
    case OP_F32TOUI16R: R[A] = f_to_i(fin(R[B]), 0, 65535, 1) & 0xFFFF; return;
    case OP_F32TOI32: R[A] = f_to_i(fin(R[B]), -2147483648.0, 2147483647.0, 0); return;
    case OP_F32TOUI32: R[A] = f_to_i(fin(R[B]), 0, 4294967295.0, 0); return;
    case OP_FRACF32: {
        float x = fin(R[B]);
        R[A] = fout(s, isinf(x) ? 0.0f : x - truncf(x), 0);
        return;
    }
    case OP_I16TOF32: R[A] = as_u((float)(int16_t)R[B]); return;
    case OP_UI16TOF32: R[A] = as_u((float)(uint16_t)R[B]); return;
    case OP_I32TOF32: R[A] = as_u((float)(int32_t)R[B]); return;
    case OP_UI32TOF32: R[A] = as_u((float)R[B]); return;
    case OP_I16TOF32_M: case OP_UI16TOF32_M:
        c28_resolve(s, F('L'), 1, &l, 0);
        {
            uint16_t v = c28_ld16(s, b, &l);
            R[A] = as_u(d->op == OP_I16TOF32_M ? (float)(int16_t)v : (float)v);
        }
        return;
    case OP_I32TOF32_M: case OP_UI32TOF32_M:
        c28_resolve(s, F('L'), 2, &l, 0);
        {
            uint32_t v = c28_ld32(s, b, &l);
            R[A] = as_u(d->op == OP_I32TOF32_M ? (float)(int32_t)v : (float)v);
        }
        return;
    case OP_MOV16_M_R:
        c28_resolve(s, F('L'), 1, &l, 0);
        c28_st16(s, b, &l, (uint16_t)R[A]);
        return;
    case OP_MOV32_M_R:
        c28_resolve(s, F('L'), 2, &l, 0);
        if(c28_st32(s, b, &l, R[A])) {
            c28_nz32(s, R[A]);
        }
        return;
    case OP_MOV32_M_STF:
        c28_resolve(s, F('L'), 2, &l, 0);
        c28_st32(s, b, &l, s->stf);
        return;
    case OP_MOV32_STF_M:
        c28_resolve(s, F('L'), 2, &l, 0);
        s->stf = (s->stf & C28_STF_SHDWS) | (c28_ld32(s, b, &l) & 0x27F);
        return;
    case OP_MOV32_R_M_COND: {
        c28_resolve(s, F('L'), 2, &l, 0);
        uint32_t v = c28_ld32(s, b, &l);
        int k = (int)F('K');
        if(fcond(s, k)) {
            R[A] = v;
            if(k == 15) {
                set_nzf(s, v);
                set_nzi(s, v);
            }
        }
        return;
    }
    case OP_MOV32_R_R_COND: {
        int k = (int)F('K');
        if(fcond(s, k)) {
            R[A] = R[B];
            if(k == 15) {
                set_nzf(s, R[A]);
                set_nzi(s, R[A]);
            }
        }
        return;
    }
    case OP_MOVD32: {
        c28_resolve(s, F('L'), 2, &l, 0);
        uint32_t v = c28_ld32(s, b, &l);
        R[A] = v;
        if(l.kind == 0) {
            c28_wr32(s, b, (l.addr & ~1u) + 2, v);
        }
        set_nzf(s, v);
        set_nzi(s, v);
        return;
    }
    case OP_MOVIZ: R[A] = imm; return;
    case OP_MOVXI: R[A] = (R[A] & 0xFFFF0000u) | F('I'); return;
    case OP_NEGF32: {
        if(fcond(s, (int)F('K'))) {
            R[A] = fout(s, -fin(R[B]), 0);
        } else {
            R[A] = R[B];
        }
        set_nzf(s, R[A]);
        return;
    }
    case OP_SWAPF:
        if(fcond(s, (int)F('K'))) {
            uint32_t t = R[A];
            R[A] = R[B];
            R[B] = t;
        }
        return;
    case OP_TESTTF:
        s->stf = fcond(s, (int)F('K')) ? (s->stf | C28_STF_TF) : (s->stf & ~C28_STF_TF);
        return;
    case OP_SAVE:
        memcpy(s->shadow_rh, s->rh, sizeof(s->rh));
        s->shadow_stf = s->stf;
        /* fall through */
    case OP_SETFLG: {
        uint32_t mask = F('F') & 0x27F, val = F('V');
        s->stf = (s->stf & ~mask) | (val & mask);
        if(d->op == OP_SAVE) {
            s->stf |= C28_STF_SHDWS;
        }
        return;
    }
    case OP_RESTORE:
        memcpy(s->rh, s->shadow_rh, sizeof(s->rh));
        s->stf = s->shadow_stf & ~C28_STF_SHDWS;
        return;
    case OP_ZERO: R[A] = 0; return;
    case OP_ZEROA: memset(s->rh, 0, sizeof(s->rh)); return;
    default:
        return;
    }
}
