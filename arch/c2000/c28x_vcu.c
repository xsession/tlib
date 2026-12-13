/*
 * TMS320C28x VCU-I instructions (SPRUHS1C chapter 3): complex math, CRC and Viterbi.
 *
 * VSTATUS: SHIFTR 4:0, SHIFTL 9:5, SAT 10, RND 11, OVFR 12, OVFI 13. Complex values hold the
 * real part in bits 31:16 and the imaginary part in 15:0. Right shifts sign-extend; with RND
 * one half is added before truncating. CRCs are computed most significant bit first
 * (CRC8 0x07, CRC16 0x8005 / 0x1021, CRC32 0x04C11DB7) on the byte selected by the
 * instruction, accumulated in VCRC.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <string.h>

#include "c28x_internal.h"

#define F(ch) C28_F(d, ch)

#define VS_SHIFTR(s) ((s)->vstatus & 0x1F)
#define VS_SHIFTL(s) (((s)->vstatus >> 5) & 0x1F)
#define VS_SAT       (1u << 10)
#define VS_RND       (1u << 11)
#define VS_OVFR      (1u << 12)
#define VS_OVFI      (1u << 13)

static inline int16_t hi16(uint32_t v) { return (int16_t)(v >> 16); }
static inline int16_t lo16(uint32_t v) { return (int16_t)v; }
static inline uint32_t pack(int32_t h, int32_t l) { return ((uint32_t)(uint16_t)h << 16) | (uint16_t)l; }

static int64_t rsh(const c28_state *s, int64_t v)
{
    int n = VS_SHIFTR(s);
    if(!n) {
        return v;
    }
    if(s->vstatus & VS_RND) {
        v += (int64_t)1 << (n - 1);
    }
    return v >> n;
}

/* 32-bit result with overflow flag (real or imaginary) and optional saturation */
static uint32_t sat32(c28_state *s, int64_t v, uint32_t ovf_flag)
{
    if(v > INT32_MAX || v < INT32_MIN) {
        s->vstatus |= ovf_flag;
        if(s->vstatus & VS_SAT) {
            return v > 0 ? 0x7FFFFFFFu : 0x80000000u;
        }
    }
    return (uint32_t)v;
}

static int16_t sat16(c28_state *s, int32_t v, uint32_t ovf_flag)
{
    if(v > INT16_MAX || v < INT16_MIN) {
        s->vstatus |= ovf_flag;
        if(s->vstatus & VS_SAT) {
            return v > 0 ? INT16_MAX : INT16_MIN;
        }
    }
    return (int16_t)v;
}

static void cmul(c28_state *s, uint32_t x, uint32_t y, uint32_t *re, uint32_t *im)
{
    int64_t r = (int64_t)hi16(x) * hi16(y) - (int64_t)lo16(x) * lo16(y);
    int64_t i = (int64_t)hi16(x) * lo16(y) + (int64_t)lo16(x) * hi16(y);
    *re = sat32(s, r, VS_OVFR);
    *im = sat32(s, i, VS_OVFI);
}

static uint32_t crc_update(uint32_t crc, uint8_t byte, int width, uint32_t poly)
{
    uint32_t top = 1u << (width - 1);
    uint32_t mask = width == 32 ? 0xFFFFFFFFu : (1u << width) - 1;
    crc ^= (uint32_t)byte << (width - 8);
    for(int i = 0; i < 8; i++) {
        crc = (crc & top) ? ((crc << 1) ^ poly) : (crc << 1);
    }
    return crc & mask;
}

static uint32_t *vr(c28_state *s, int n)
{
    return &s->vr[n > 8 ? 8 : n];
}

/* Viterbi add/subtract: 16-bit, saturating with SAT, OVFR on overflow */
static void vitd(c28_state *s, int high_bm, int addsub, int a)
{
    int32_t bm = high_bm ? hi16(*vr(s, a)) : lo16(*vr(s, a));
    int32_t l2 = lo16(s->vr[2]), h2 = hi16(s->vr[2]);
    int32_t sgn = addsub ? 1 : -1;
    int16_t r3l = sat16(s, l2 + sgn * bm, VS_OVFR);
    int16_t r3h = sat16(s, h2 - sgn * bm, VS_OVFR);
    int16_t r4l = sat16(s, l2 - sgn * bm, VS_OVFR);
    int16_t r4h = sat16(s, h2 + sgn * bm, VS_OVFR);
    s->vr[3] = pack(r3h, r3l);
    s->vr[4] = pack(r4h, r4l);
}

static void vitsel(c28_state *s, int high, int a, int b)
{
    int16_t m0, m1;
    s->vt[0] <<= 1;
    if(lo16(s->vr[3]) > hi16(s->vr[3])) {
        m0 = lo16(s->vr[3]);
    } else {
        m0 = hi16(s->vr[3]);
        s->vt[0] |= 1;
    }
    s->vt[1] <<= 1;
    if(lo16(s->vr[4]) > hi16(s->vr[4])) {
        m1 = lo16(s->vr[4]);
    } else {
        m1 = hi16(s->vr[4]);
        s->vt[1] |= 1;
    }
    uint32_t *rb = vr(s, b), *ra = vr(s, a);
    if(high) {
        *rb = pack(m0, lo16(*rb));
        *ra = pack(m1, lo16(*ra));
    } else {
        *rb = pack(hi16(*rb), m0);
        *ra = pack(hi16(*ra), m1);
    }
}

static uint32_t vtrace(c28_state *s)
{
    uint32_t st = s->vr[0] & 0x3F;
    uint32_t t = st < 32 ? (s->vt[0] >> (31 - st)) & 1 : (s->vt[1] >> (63 - st)) & 1;
    s->vr[0] = ((2 * st) + t) & 0x3F;
    return t;
}

static void load_vr(c28_state *s, const c28_bus *b, c28_insn *d, int reg)
{
    c28_loc l;
    c28_resolve(s, F('L'), 2, &l, 0);
    *vr(s, reg) = c28_ld32(s, b, &l);
}

static void store_vr(c28_state *s, const c28_bus *b, c28_insn *d, uint32_t v)
{
    c28_loc l;
    c28_resolve(s, F('L'), 2, &l, 0);
    if(c28_st32(s, b, &l, v)) {
        c28_nz32(s, v);
    }
}

static void cadd(c28_state *s, int dre, int dim, int sre, int sim, int sub)
{
    int64_t a = (int32_t)s->vr[dre], c = (int32_t)s->vr[dim];
    int64_t x = rsh(s, (int32_t)s->vr[sre]), y = rsh(s, (int32_t)s->vr[sim]);
    s->vr[dre] = sat32(s, sub ? a - x : a + x, VS_OVFR);
    s->vr[dim] = sat32(s, sub ? c - y : c + y, VS_OVFI);
}

static void cdadd16(c28_state *s, int dst, int sub)
{
    int64_t t1 = ((int64_t)hi16(s->vr[4]) << VS_SHIFTL(s));
    int64_t t2 = ((int64_t)lo16(s->vr[4]) << VS_SHIFTL(s));
    t1 = sub ? t1 - (int32_t)s->vr[3] : t1 + (int32_t)s->vr[3];
    t2 = sub ? t2 - (int32_t)s->vr[2] : t2 + (int32_t)s->vr[2];
    t1 = rsh(s, t1);
    t2 = rsh(s, t2);
    int16_t re = sat16(s, (int32_t)(t1 > INT32_MAX ? INT32_MAX : t1 < INT32_MIN ? INT32_MIN : t1), VS_OVFR);
    int16_t im = sat16(s, (int32_t)(t2 > INT32_MAX ? INT32_MAX : t2 < INT32_MIN ? INT32_MIN : t2), VS_OVFI);
    s->vr[dst] = pack(re, im);
}

void c28_exec_vcu(c28_state *s, const c28_bus *b, c28_insn *d, uint32_t pc, uint32_t *next, uint32_t *ev, int ri)
{
    (void)pc;
    (void)next;
    (void)ev;
    c28_loc l;
    int A = (int)F('A'), B = (int)F('B');
    switch(d->op) {
    case OP_VCLEAR: *vr(s, A) = 0; return;
    case OP_VCLEARALL:
        memset(s->vr, 0, sizeof(s->vr));
        s->vt[0] = s->vt[1] = 0;
        return;
    case OP_VCLROVFI: s->vstatus &= ~VS_OVFI; return;
    case OP_VCLROVFR: s->vstatus &= ~VS_OVFR; return;
    case OP_VRNDON: s->vstatus |= VS_RND; return;
    case OP_VRNDOFF: s->vstatus &= ~VS_RND; return;
    case OP_VSATON: s->vstatus |= VS_SAT; return;
    case OP_VSATOFF: s->vstatus &= ~VS_SAT; return;
    case OP_VSETSHL: s->vstatus = (s->vstatus & ~(0x1Fu << 5)) | (F('S') << 5); return;
    case OP_VSETSHR: s->vstatus = (s->vstatus & ~0x1Fu) | F('S'); return;
    case OP_VMOVIX: *vr(s, A) = (*vr(s, A) & 0xFFFF) | (F('I') << 16); return;
    case OP_VMOVZI: *vr(s, A) = F('I'); return;
    case OP_VMOVXI: *vr(s, A) = (*vr(s, A) & 0xFFFF0000u) | F('I'); return;
    case OP_VMOV16_M_VR:
        c28_resolve(s, F('L'), 1, &l, 0);
        c28_st16(s, b, &l, (uint16_t)*vr(s, A));
        return;
    case OP_VMOV16_VR_M:
        c28_resolve(s, F('L'), 1, &l, 0);
        *vr(s, A) = (*vr(s, A) & 0xFFFF0000u) | c28_ld16(s, b, &l);
        return;
    case OP_VMOV32_M_VR: store_vr(s, b, d, *vr(s, A)); return;
    case OP_VMOV32_VR_M: load_vr(s, b, d, A); return;
    case OP_VMOV32_M_VSTATUS: store_vr(s, b, d, s->vstatus); return;
    case OP_VMOV32_VSTATUS_M:
        c28_resolve(s, F('L'), 2, &l, 0);
        s->vstatus = c28_ld32(s, b, &l) & 0x3FFF;
        return;
    case OP_VMOV32_M_VT: store_vr(s, b, d, s->vt[F('T') & 1]); return;
    case OP_VMOV32_VT_M:
        c28_resolve(s, F('L'), 2, &l, 0);
        s->vt[F('T') & 1] = c28_ld32(s, b, &l);
        return;
    case OP_VMOVD32: {
        c28_resolve(s, F('L'), 2, &l, 0);
        uint32_t v = c28_ld32(s, b, &l);
        *vr(s, A) = v;
        if(l.kind == 0) {
            c28_wr32(s, b, (l.addr & ~1u) + 2, v);
        }
        return;
    }
    case OP_VMOV32_M_VCRC: store_vr(s, b, d, s->vcrc); return;
    case OP_VMOV32_VCRC_M:
        c28_resolve(s, F('L'), 2, &l, 0);
        s->vcrc = c28_ld32(s, b, &l);
        return;
    case OP_VCRCCLR: s->vcrc = 0; return;
    case OP_VNOP: return;
    case OP_VCRC8L: case OP_VCRC8H: case OP_VCRC16P1L: case OP_VCRC16P1H: case OP_VCRC16P2L: case OP_VCRC16P2H:
    case OP_VCRC32L: case OP_VCRC32H: {
        c28_resolve(s, F('L'), 1, &l, 0);
        uint16_t w = c28_ld16(s, b, &l);
        int high = d->op == OP_VCRC8H || d->op == OP_VCRC16P1H || d->op == OP_VCRC16P2H || d->op == OP_VCRC32H;
        uint8_t byte = (uint8_t)(high ? w >> 8 : w);
        switch(d->op) {
        case OP_VCRC8L: case OP_VCRC8H: s->vcrc = crc_update(s->vcrc, byte, 8, 0x07); break;
        case OP_VCRC16P1L: case OP_VCRC16P1H: s->vcrc = crc_update(s->vcrc, byte, 16, 0x8005); break;
        case OP_VCRC16P2L: case OP_VCRC16P2H: s->vcrc = crc_update(s->vcrc, byte, 16, 0x1021); break;
        default: s->vcrc = crc_update(s->vcrc, byte, 32, 0x04C11DB7); break;
        }
        return;
    }
    /* complex math */
    case OP_VCADD: cadd(s, 5, 4, 3, 2, 0); return;
    case OP_VCADD7: cadd(s, 7, 6, 5, 4, 0); return;
    case OP_VCSUB: cadd(s, 5, 4, 3, 2, 1); return;
    case OP_VCADD_LD: cadd(s, 5, 4, 3, 2, 0); load_vr(s, b, d, A); return;
    case OP_VCSUB_LD: cadd(s, 5, 4, 3, 2, 1); load_vr(s, b, d, A); return;
    case OP_VCDADD16: cdadd16(s, 5, 0); return;
    case OP_VCDSUB16: cdadd16(s, 6, 1); return;
    case OP_VCDADD16_LD: cdadd16(s, 5, 0); load_vr(s, b, d, A); return;
    case OP_VCDSUB16_LD: cdadd16(s, 6, 1); load_vr(s, b, d, A); return;
    case OP_VCMPY: cmul(s, s->vr[0], s->vr[1], &s->vr[3], &s->vr[2]); return;
    case OP_VCMPY_ST: {
        uint32_t v = *vr(s, A);
        cmul(s, s->vr[0], s->vr[1], &s->vr[3], &s->vr[2]);
        store_vr(s, b, d, v);
        return;
    }
    case OP_VCMPY_LD: cmul(s, s->vr[0], s->vr[1], &s->vr[3], &s->vr[2]); load_vr(s, b, d, A); return;
    case OP_VCMAC:
    case OP_VCMAC_LD:
        cadd(s, 5, 4, 3, 2, 0);
        cmul(s, s->vr[0], s->vr[1], &s->vr[3], &s->vr[2]);
        if(d->op == OP_VCMAC_LD) {
            load_vr(s, b, d, A);
        }
        return;
    case OP_VCMAC_XAR7: {
        /* RPT: alternately VR5/VR4 += VR1/VR0 and VR7/VR6 += VR3/VR2 */
        int odd = ri & 1;
        c28_resolve(s, F('L'), 2, &l, 0);
        uint32_t x = c28_ld32(s, b, &l);
        uint32_t a7 = s->xar[7] & C28_ADDR_MASK & ~1u;
        uint32_t y = b->fetch(b->ctx, a7) | ((uint32_t)b->fetch(b->ctx, a7 + 1) << 16);
        s->xar[7] += 2;
        if(odd) {
            cadd(s, 7, 6, 3, 2, 0);
        } else {
            cadd(s, 5, 4, 1, 0, 0);
        }
        int64_t re = (int64_t)hi16(x) * hi16(y) - (int64_t)lo16(x) * lo16(y);
        int64_t im = (int64_t)hi16(x) * lo16(y) + (int64_t)hi16(y) * lo16(x);
        s->vr[odd ? 3 : 1] = sat32(s, re, VS_OVFR);
        s->vr[odd ? 2 : 0] = sat32(s, im, VS_OVFI);
        return;
    }
    case OP_VNEG: {
        uint32_t *r = vr(s, A);
        if(*r == 0x80000000u) {
            s->vstatus |= VS_OVFR;
            if(s->vstatus & VS_SAT) {
                *r = 0x7FFFFFFF;
            }
        } else {
            *r = (uint32_t)-(int32_t)*r;
        }
        return;
    }
    /* Viterbi */
    case OP_VITBM2:
    case OP_VITBM2_LD: {
        int32_t a = lo16(s->vr[0]), c = hi16(s->vr[0]);
        int16_t m0 = sat16(s, a + c, VS_OVFR), m1 = sat16(s, a - c, VS_OVFR);
        s->vr[0] = pack(m1, m0);
        if(d->op == OP_VITBM2_LD) {
            load_vr(s, b, d, 2);
        }
        return;
    }
    case OP_VITBM3:
    case OP_VITBM3_LD: {
        int32_t x = lo16(s->vr[0]), y = lo16(s->vr[1]), z = lo16(s->vr[2]);
        int16_t m0 = sat16(s, x + y + z, VS_OVFR), m1 = sat16(s, x + y - z, VS_OVFR);
        int16_t m2 = sat16(s, x - y + z, VS_OVFR), m3 = sat16(s, x - y - z, VS_OVFR);
        s->vr[0] = pack(m1, m0);
        s->vr[1] = pack(m3, m2);
        if(d->op == OP_VITBM3_LD) {
            load_vr(s, b, d, 2);
        }
        return;
    }
    case OP_VITDLADDSUB: vitd(s, 0, 1, A); return;
    case OP_VITDHADDSUB: vitd(s, 1, 1, A); return;
    case OP_VITDLSUBADD: vitd(s, 0, 0, A); return;
    case OP_VITDHSUBADD: vitd(s, 1, 0, A); return;
    case OP_VITDLADDSUB_ST: case OP_VITDHADDSUB_ST: case OP_VITDLSUBADD_ST: case OP_VITDHSUBADD_ST: {
        uint32_t v = *vr(s, B);
        vitd(s, d->op == OP_VITDHADDSUB_ST || d->op == OP_VITDHSUBADD_ST,
             d->op == OP_VITDLADDSUB_ST || d->op == OP_VITDHADDSUB_ST, A);
        store_vr(s, b, d, v);
        return;
    }
    case OP_VITHSEL: vitsel(s, 1, A, B); return;
    case OP_VITLSEL: vitsel(s, 0, A, B); return;
    case OP_VITHSEL_LD: vitsel(s, 1, A, B); load_vr(s, b, d, 2); return;
    case OP_VITLSEL_LD: vitsel(s, 0, A, B); load_vr(s, b, d, 2); return;
    case OP_VTCLEAR: s->vt[0] = s->vt[1] = 0; return;
    case OP_VTRACE_R: s->vr[1] = vtrace(s); return;
    case OP_VTRACE_M: store_vr(s, b, d, vtrace(s)); return;
    default:
        return;
    }
}
