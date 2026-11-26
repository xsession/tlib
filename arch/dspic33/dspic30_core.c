/*
 * dsPIC30F CPU core interpreter (see dspic30_core.h).
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <string.h>
#include "dspic30_core.h"

typedef struct {
    dspic30_state *s;
    const dspic30_bus *b;
    uint32_t ev;
    uint32_t next_pc;       /* pc after this instruction unless changed */
    int skip;               /* skip the following instruction */
    int jumped;             /* pc changed by a branch/call/return */
    uint32_t cycles;
    int unpaged;    /* stack access: no EDS paging (dsPIC33E) */
} ctx_t;

#define SR(c) ((c)->s->sr)

/* ------------------------------------------------------------------ */
/* Core registers in data space                                        */
/* ------------------------------------------------------------------ */

static uint16_t acc_part(int64_t acc, int part)
{
    switch(part) {
    case 0: return (uint16_t)acc;
    case 1: return (uint16_t)(acc >> 16);
    default: return (uint16_t)(int16_t)(int8_t)(acc >> 32);
    }
}

static int64_t acc_set_part(int64_t acc, int part, uint16_t v)
{
    uint64_t u = (uint64_t)acc & 0xFFFFFFFFFFull;
    switch(part) {
    case 0: u = (u & ~0xFFFFull) | v; break;
    case 1: u = (u & ~0xFFFF0000ull) | ((uint64_t)v << 16); break;
    default: u = (u & 0xFFFFFFFFull) | ((uint64_t)(v & 0xFF) << 32); break;
    }
    /* sign-extend 40 -> 64 */
    return (int64_t)(u << 24) >> 24;
}

int dspic30_core_read16(dspic30_state *s, uint32_t addr, uint16_t *v)
{
    addr &= 0xFFFE;
    if(addr == s->intcon1_addr) { *v = s->intcon1 & s->intcon1_mask; return 1; }
    if(s->family33e) {
        switch(addr) {
        case 0x32: *v = s->dsrpag & 0x3FF; return 1;
        case 0x34: *v = s->dswpag & 0x1FF; return 1;
        case 0x54: *v = s->tblpag & 0xFF; return 1;
        case 0x58: *v = s->mstrpr; return 1;
        }
        if(addr >= 0x0054) {
            if(addr < 0x0060u) { *v = 0; return 1; }
            return 0;
        }
    }
    if(addr >= 0x0054) {
        /* unimplemented core SFR space: up to INTCON1 on the dsPIC30F; the dsPIC33F has peripheral
           SFRs (CNEN1/2, CNPU1/2) from 0x0060 */
        if(addr < (s->family33f ? 0x0060u : 0x0080u)) { *v = 0; return 1; }
        return 0;
    }
    if(addr < 0x20) { *v = s->w[addr >> 1]; return 1; }
    switch(addr) {
    case 0x20: *v = s->splim; break;
    case 0x22: case 0x24: case 0x26: *v = acc_part(s->acc[0], (addr - 0x22) >> 1); break;
    case 0x28: case 0x2A: case 0x2C: *v = acc_part(s->acc[1], (addr - 0x28) >> 1); break;
    case 0x2E: *v = (uint16_t)s->pc; break;
    case 0x30: *v = (uint16_t)((s->pc >> 16) & 0x7F); break;
    case 0x32: *v = s->tblpag & 0xFF; break;
    case 0x34: *v = s->psvpag & 0xFF; break;
    case 0x36: *v = s->rcount & (s->family33e ? 0x7FFF : 0x3FFF); break;
    case 0x38: *v = s->dcount & (s->family33e ? 0xFFFF : 0x3FFF); break;
    case 0x3A: *v = (uint16_t)s->dostart; break;
    case 0x3C: *v = (uint16_t)((s->dostart >> 16) & 0x7F); break;
    case 0x3E: *v = (uint16_t)s->doend; break;
    case 0x40: *v = (uint16_t)((s->doend >> 16) & 0x7F); break;
    case 0x42: *v = s->sr; break;
    case 0x44: *v = s->corcon; break;
    case 0x46: *v = s->modcon; break;
    case 0x48: *v = s->xmodsrt; break;
    case 0x4A: *v = s->xmodend; break;
    case 0x4C: *v = s->ymodsrt; break;
    case 0x4E: *v = s->ymodend; break;
    case 0x50: *v = s->xbrev; break;
    case 0x52: *v = s->disicnt & 0x3FFF; break;
    default: *v = 0; break;
    }
    return 1;
}

int dspic30_core_write16(dspic30_state *s, uint32_t addr, uint16_t v)
{
    addr &= 0xFFFE;
    if(addr == s->intcon1_addr) { s->intcon1 = v & s->intcon1_mask; return 1; }
    if(s->family33e) {
        switch(addr) {
        case 0x32: s->dsrpag = v & 0x3FF; return 1;
        case 0x34: s->dswpag = v & 0x1FF; return 1;
        case 0x54: s->tblpag = v & 0xFF; return 1;
        case 0x58: s->mstrpr = v; return 1;
        }
        if(addr >= 0x0054) {
            return addr < 0x0060u;
        }
    }
    if(addr >= 0x0054) {
        return addr < (s->family33f ? 0x0060u : 0x0080u);     /* writes to the gap are ignored */
    }
    if(addr < 0x20) { s->w[addr >> 1] = v; return 1; }
    switch(addr) {
    case 0x20: s->splim = v & 0xFFFE; break;
    case 0x22: case 0x24: case 0x26: s->acc[0] = acc_set_part(s->acc[0], (addr - 0x22) >> 1, v); break;
    case 0x28: case 0x2A: case 0x2C: s->acc[1] = acc_set_part(s->acc[1], (addr - 0x28) >> 1, v); break;
    case 0x2E: case 0x30: break;                  /* PCL/PCH are read-only */
    case 0x32: s->tblpag = v & 0xFF; break;
    case 0x34: s->psvpag = v & 0xFF; break;
    case 0x36: s->rcount = v & (s->family33e ? 0x7FFF : 0x3FFF); break;
    case 0x38: s->dcount = v & (s->family33e ? 0xFFFF : 0x3FFF); break;
    case 0x3A: s->dostart = (s->dostart & 0x7F0000u) | (v & 0xFFFE); break;
    case 0x3C: s->dostart = (s->dostart & 0xFFFFu) | ((uint32_t)(v & 0x7F) << 16); break;
    case 0x3E: s->doend = (s->doend & 0x7F0000u) | (v & 0xFFFE); break;
    case 0x40: s->doend = (s->doend & 0xFFFFu) | ((uint32_t)(v & 0x7F) << 16); break;
    case 0x42: {
        /* RA, DA, OA, OB, OAB are read-only; SA/SB can be cleared but not set, and clearing
         * SAB clears both; OAB/SAB follow OA|OB and SA|SB. */
        if(s->family33e) {
            /* dsPIC33E: the DSP overflow and saturation bits are writable (context switches) */
            uint16_t nv = (uint16_t)((v & ~(D30_SR_RA | D30_SR_DA | D30_SR_OAB | D30_SR_SAB)) | (s->sr & (D30_SR_RA | D30_SR_DA)));
            if(nv & (D30_SR_OA | D30_SR_OB)) nv |= D30_SR_OAB;
            if(nv & (D30_SR_SA | D30_SR_SB)) nv |= D30_SR_SAB;
            s->sr = nv;
            break;
        }
        const uint16_t ro = D30_SR_RA | D30_SR_DA | D30_SR_OA | D30_SR_OB | D30_SR_OAB;
        uint16_t sat = (uint16_t)(s->sr & v & (D30_SR_SA | D30_SR_SB));
        if(!(v & D30_SR_SAB)) sat = 0;
        uint16_t nv = (uint16_t)((v & ~(ro | D30_SR_SA | D30_SR_SB | D30_SR_SAB)) | (s->sr & ro) | sat);
        if(nv & (D30_SR_SA | D30_SR_SB)) nv |= D30_SR_SAB;
        s->sr = nv;
        break;
    }
    case 0x44:
        if(s->family33e) {
            /* VAR, US<1:0>, EDT, DL, SATA/SATB/SATDW, ACCSAT, IPL3, RND, IF; SFA (bit 2) is read-only */
            s->corcon = (uint16_t)((v & 0xBFFB) | (s->corcon & 0x0004));
        } else {
            s->corcon = (uint16_t)((v & 0x1FF7) | (s->corcon & D30_CORCON_IPL3) | (v & D30_CORCON_IPL3));
        }
        break;
    case 0x46: s->modcon = v; break;
    case 0x48: s->xmodsrt = v & 0xFFFE; break;
    case 0x4A: s->xmodend = v | 1; break;
    case 0x4C: s->ymodsrt = v & 0xFFFE; break;
    case 0x4E: s->ymodend = v | 1; break;
    case 0x50: s->xbrev = v; break;
    case 0x52: s->disicnt = v & 0x3FFF; break;
    default: break;
    }
    return 1;
}

/* ------------------------------------------------------------------ */
/* Data space access                                                   */
/* ------------------------------------------------------------------ */

static void trap(ctx_t *c, int n)
{
    static const uint16_t status[5] = { 0, D30_INTCON1_OSCFAIL, D30_INTCON1_ADDRERR, D30_INTCON1_STKERR,
                                        D30_INTCON1_MATHERR };
    c->s->intcon1 |= (n >= 1 && n <= 4) ? status[n] : 0;
    if(n == D30_TRAP_DMA && c->s->family33f) {
        c->s->intcon1 |= D30_INTCON1_DMACERR;
    }
    c->s->pending_traps |= 1u << n;
}

static int psv_hit(ctx_t *c, uint32_t addr)
{
    if(c->s->family33e) {
        /* dsPIC33E: an address with bit 15 set uses DSRPAG; pages 0x200-0x3FF read program space */
        return (addr & 0x8000) && c->s->dsrpag >= 0x200 && !c->unpaged;
    }
    return (addr & 0x8000) && (c->s->corcon & D30_CORCON_PSV);
}

/* dsPIC33E extended data space: EA 0x8000-0xFFFF with page p (1..0x1FF) is EDS address
 * (p << 15) | EA<14:0>, so page 1 is the plain upper 32 KB. Stack accesses are not paged. */
static uint32_t eds(ctx_t *c, uint32_t addr, int write)
{
    if(!c->s->family33e || !(addr & 0x8000) || c->unpaged) return addr;
    uint32_t page = write ? (c->s->dswpag & 0x1FF) : (c->s->dsrpag & 0x1FF);
    if(page <= 1) return addr;
    return (page << 15) | (addr & 0x7FFF);
}

static uint32_t psv_paddr(ctx_t *c, uint32_t addr)
{
    if(c->s->family33e) return ((uint32_t)(c->s->dsrpag & 0x1FF) << 15) | (addr & 0x7FFE);
    return ((uint32_t)(c->s->psvpag & 0xFF) << 15) | (addr & 0x7FFE);
}

static uint16_t rd16(ctx_t *c, uint32_t addr)
{
    uint16_t v;
    addr &= 0xFFFF;
    if(addr & 1) { trap(c, D30_TRAP_ADDR); return 0; }
    if(dspic30_core_read16(c->s, addr, &v)) return v;
    if(psv_hit(c, addr)) return (uint16_t)c->b->prog_rd(c->b->ctx, psv_paddr(c, addr));
    return c->b->rd16(c->b->ctx, eds(c, addr, 0));
}

static uint8_t rd8(ctx_t *c, uint32_t addr)
{
    uint16_t v;
    addr &= 0xFFFF;
    if(dspic30_core_read16(c->s, addr, &v)) return (uint8_t)((addr & 1) ? v >> 8 : v);
    if(psv_hit(c, addr)) {
        v = (uint16_t)c->b->prog_rd(c->b->ctx, psv_paddr(c, addr));
        return (uint8_t)((addr & 1) ? v >> 8 : v);
    }
    return c->b->rd8(c->b->ctx, eds(c, addr, 0));
}

static void wr16(ctx_t *c, uint32_t addr, uint16_t v)
{
    addr &= 0xFFFF;
    if(addr & 1) { trap(c, D30_TRAP_ADDR); return; }
    if(dspic30_core_write16(c->s, addr, v)) return;
    if(psv_hit(c, addr) && !c->s->family33e) return;  /* program space is read-only through PSV */
    c->b->wr16(c->b->ctx, eds(c, addr, 1), v);
}

static void wr8(ctx_t *c, uint32_t addr, uint8_t v)
{
    uint16_t old;
    addr &= 0xFFFF;
    if(dspic30_core_read16(c->s, addr, &old)) {
        uint16_t nv = (addr & 1) ? (uint16_t)((old & 0x00FF) | (v << 8)) : (uint16_t)((old & 0xFF00) | v);
        dspic30_core_write16(c->s, addr & ~1u, nv);
        return;
    }
    if(psv_hit(c, addr) && !c->s->family33e) return;
    c->b->wr8(c->b->ctx, eds(c, addr, 1), v);
}

static uint32_t rd(ctx_t *c, uint32_t addr, int byte) { return byte ? rd8(c, addr) : rd16(c, addr); }
static void wr(ctx_t *c, uint32_t addr, uint32_t v, int byte)
{
    if(byte) wr8(c, addr, (uint8_t)v); else wr16(c, addr, (uint16_t)v);
}

/* Stack */
static void push16(ctx_t *c, uint16_t v)
{
    uint16_t sp = c->s->w[15];
    c->unpaged = 1;
    wr16(c, sp, v);
    c->unpaged = 0;
    c->s->w[15] = (uint16_t)(sp + 2);
    if(c->s->splim && c->s->w[15] > c->s->splim) trap(c, D30_TRAP_STACK);
}

static uint16_t pop16(ctx_t *c)
{
    c->s->w[15] = (uint16_t)(c->s->w[15] - 2);
    if(c->s->w[15] < c->s->stack_base) trap(c, D30_TRAP_STACK);
    c->unpaged = 1;
    uint16_t v = rd16(c, c->s->w[15]);
    c->unpaged = 0;
    return v;
}

/* ------------------------------------------------------------------ */
/* Operands with addressing modes                                      */
/* ------------------------------------------------------------------ */

typedef struct { int direct; int reg; uint32_t addr; } opnd_t;

/* Pointer update with modulo and bit-reversed addressing (DS70157 sec. 4.2/4.3).
 * X modulo (MODCON.XMODEN, register XWM) applies to every X AGU update; Y modulo (YMODEN, YWM)
 * only to MAC-class Y prefetches. An increment past the end or a decrement below the start of
 * the buffer wraps by its length. Bit-reversed addressing (XBREV.BREN,
 * register BWM) replaces a word post-increment of a destination pointer. */
static void w_step(ctx_t *c, int reg, int delta, int y, int brev_ok)
{
    dspic30_state *s = c->s;
    int old = s->w[reg], nw = old + delta;
    if(brev_ok && !y && delta == 2 && (s->xbrev & 0x8000) && reg == ((s->modcon >> 8) & 0xF)) {
        uint16_t a = (uint16_t)old, m = (uint16_t)((s->xbrev & 0x7FFF) << 1);
        while(m >= 2 && (a & m)) { a &= (uint16_t)~m; m >>= 1; }
        if(m >= 2) a |= m;
        s->w[reg] = a;
        return;
    }
    int on = y ? (s->modcon & 0x4000) : (s->modcon & 0x8000);
    int sel = y ? (s->modcon >> 4) & 0xF : s->modcon & 0xF;
    if(on && sel == reg && sel != 15) {
        int start = y ? s->ymodsrt : s->xmodsrt, end = y ? s->ymodend : s->xmodend;
        int len = end - start + 1;
        if(delta > 0 && nw > end) nw -= len;         /* as Microchip's simulators: no check */
        else if(delta < 0 && nw < start) nw += len;  /* of where the old address was */
    }
    s->w[reg] = (uint16_t)nw;
}

/* mode: 0 Wn, 1 [Wn], 2 [Wn--], 3 [Wn++], 4 [--Wn], 5 [++Wn], 6/7 [Wn+Wb]; `dst` marks a
 * destination operand (bit-reversed post-increment). */
static opnd_t ea_rw(ctx_t *c, int mode, int reg, int byte, int wb, int dst)
{
    opnd_t o = { 0, reg, 0 };
    uint16_t *w = c->s->w;
    int size = byte ? 1 : 2;
    switch(mode & 7) {
    case 0: o.direct = 1; break;
    case 1: o.addr = w[reg]; break;
    case 2: o.addr = w[reg]; w_step(c, reg, -size, 0, 0); break;
    case 3: o.addr = w[reg]; w_step(c, reg, size, 0, dst); break;
    case 4: w_step(c, reg, -size, 0, 0); o.addr = w[reg]; break;
    case 5: w_step(c, reg, size, 0, 0); o.addr = w[reg]; break;
    default: o.addr = (uint16_t)(w[reg] + w[wb]); break;
    }
    return o;
}

static opnd_t ea(ctx_t *c, int mode, int reg, int byte, int wb) { return ea_rw(c, mode, reg, byte, wb, 0); }
static opnd_t ea_dst(ctx_t *c, int mode, int reg, int byte, int wb) { return ea_rw(c, mode, reg, byte, wb, 1); }

static uint32_t opnd_rd(ctx_t *c, opnd_t o, int byte)
{
    if(o.direct) return byte ? (c->s->w[o.reg] & 0xFFu) : c->s->w[o.reg];
    return rd(c, o.addr, byte);
}

static void opnd_wr(ctx_t *c, opnd_t o, uint32_t v, int byte)
{
    if(o.direct) {
        if(byte) c->s->w[o.reg] = (uint16_t)((c->s->w[o.reg] & 0xFF00u) | (v & 0xFFu));
        else c->s->w[o.reg] = (uint16_t)v;
        return;
    }
    wr(c, o.addr, v, byte);
}

/* ------------------------------------------------------------------ */
/* ALU with flags                                                      */
/* ------------------------------------------------------------------ */

static void set_flag(ctx_t *c, uint16_t flag, int on)
{
    if(on) SR(c) |= flag; else SR(c) &= (uint16_t)~flag;
}

static void set_nz(ctx_t *c, uint32_t r, int byte)
{
    uint32_t mask = byte ? 0xFFu : 0xFFFFu, sign = byte ? 0x80u : 0x8000u;
    set_flag(c, D30_SR_N, (r & sign) != 0);
    set_flag(c, D30_SR_Z, (r & mask) == 0);
}

/* a + b + cin with all flags; `sticky_z` keeps Z only if already set (ADDC/SUBB/CPB). */
static uint32_t alu_add(ctx_t *c, uint32_t a, uint32_t b, uint32_t cin, int byte, int sticky_z)
{
    uint32_t mask = byte ? 0xFFu : 0xFFFFu, sign = byte ? 0x80u : 0x8000u;
    uint32_t dcbit = byte ? 0x10u : 0x100u;
    a &= mask; b &= mask;
    uint32_t full = a + b + cin;
    uint32_t r = full & mask;
    set_flag(c, D30_SR_C, full > mask);
    set_flag(c, D30_SR_DC, ((a & (dcbit - 1)) + (b & (dcbit - 1)) + cin) >= dcbit);
    set_flag(c, D30_SR_OV, ((a ^ r) & (b ^ r) & sign) != 0);
    set_flag(c, D30_SR_N, (r & sign) != 0);
    if(sticky_z) set_flag(c, D30_SR_Z, (SR(c) & D30_SR_Z) && r == 0);
    else set_flag(c, D30_SR_Z, r == 0);
    return r;
}

/* a - b - !borrow_in: C/DC mean "no borrow". */
static uint32_t alu_sub(ctx_t *c, uint32_t a, uint32_t b, uint32_t carry_in, int byte, int sticky_z)
{
    uint32_t mask = byte ? 0xFFu : 0xFFFFu;
    return alu_add(c, a, (~b) & mask, carry_in, byte, sticky_z);
}

static uint32_t carry(ctx_t *c) { return (SR(c) & D30_SR_C) ? 1u : 0u; }

/* Operation codes for the shared math group */
enum { M_ADD, M_ADDC, M_SUB, M_SUBB, M_SUBR, M_SUBBR, M_AND, M_XOR, M_IOR, M_MOV };

static uint32_t math(ctx_t *c, int op, uint32_t a, uint32_t b, int byte)
{
    uint32_t r;
    switch(op) {
    case M_ADD:   return alu_add(c, a, b, 0, byte, 0);
    case M_ADDC:  return alu_add(c, a, b, carry(c), byte, 1);
    case M_SUB:   return alu_sub(c, a, b, 1, byte, 0);
    case M_SUBB:  return alu_sub(c, a, b, carry(c), byte, 1);
    case M_SUBR:  return alu_sub(c, b, a, 1, byte, 0);
    case M_SUBBR: return alu_sub(c, b, a, carry(c), byte, 1);
    case M_AND:   r = a & b; break;
    case M_XOR:   r = a ^ b; break;
    case M_IOR:   r = a | b; break;
    default:      r = b; break;
    }
    r &= byte ? 0xFFu : 0xFFFFu;
    set_nz(c, r, byte);
    return r;
}

/* ------------------------------------------------------------------ */
/* Control flow                                                        */
/* ------------------------------------------------------------------ */

static void jump(ctx_t *c, uint32_t target)
{
    c->next_pc = target & 0x7FFFFEu;
    c->jumped = 1;
}

static void call_to(ctx_t *c, uint32_t ret, uint32_t target)
{
    push16(c, (uint16_t)ret);
    push16(c, (uint16_t)((ret >> 16) & 0x7F));
    jump(c, target);
}

static uint32_t insn_words(uint32_t insn)
{
    uint8_t op = (uint8_t)(insn >> 16);
    return (op == 0x02 || op == 0x04 || op == 0x08) ? 2 : 1;
}

static int cond_true(ctx_t *c, int cc)
{
    uint16_t sr = SR(c);
    int C = !!(sr & D30_SR_C), Z = !!(sr & D30_SR_Z), N = !!(sr & D30_SR_N), V = !!(sr & D30_SR_OV);
    switch(cc) {
    case 0x0: return V;
    case 0x1: return C;
    case 0x2: return Z;
    case 0x3: return N;
    case 0x4: return Z || (N != V);
    case 0x5: return N != V;
    case 0x6: return !C || Z;
    case 0x7: return 1;
    case 0x8: return !V;
    case 0x9: return !C;
    case 0xA: return !Z;
    case 0xB: return !N;
    case 0xC: return !Z && (N == V);
    case 0xD: return N == V;
    case 0xE: return C && !Z;
    default:  return 0;
    }
}

/* ------------------------------------------------------------------ */
/* Shifts and rotates (single bit)                                     */
/* ------------------------------------------------------------------ */

enum { SH_SL, SH_LSR, SH_ASR, SH_RLNC, SH_RLC, SH_RRNC, SH_RRC };

static uint32_t shift1(ctx_t *c, int kind, uint32_t a, int byte)
{
    uint32_t mask = byte ? 0xFFu : 0xFFFFu, sign = byte ? 0x80u : 0x8000u;
    uint32_t r = 0;
    a &= mask;
    switch(kind) {
    case SH_SL:   set_flag(c, D30_SR_C, a & sign); r = (a << 1) & mask; break;
    case SH_LSR:  set_flag(c, D30_SR_C, a & 1); r = a >> 1; break;
    case SH_ASR:  set_flag(c, D30_SR_C, a & 1); r = (a >> 1) | (a & sign); break;
    case SH_RLNC: r = ((a << 1) | (a & sign ? 1 : 0)) & mask; break;
    case SH_RLC:  r = ((a << 1) | carry(c)) & mask; set_flag(c, D30_SR_C, a & sign); break;
    case SH_RRNC: r = (a >> 1) | ((a & 1) ? sign : 0); break;
    case SH_RRC:  r = (a >> 1) | (carry(c) ? sign : 0); set_flag(c, D30_SR_C, a & 1); break;
    }
    set_nz(c, r, byte);
    return r;
}

/* ------------------------------------------------------------------ */
/* DO loops                                                            */
/* ------------------------------------------------------------------ */

/* The last iteration runs without loop-back, so it starts by leaving the loop: the outer
 * loop is restored from the shadows (nesting) or DA is cleared (as sim30 and the hardware). */
static void do_last_iteration(dspic30_state *s)
{
    if(s->do_level && s->family33e) {
        int l = --s->do_level;
        s->dcount = s->dcount_stk[l];
        s->dostart = s->dostart_stk[l];
        s->doend = s->doend_stk[l];
        s->corcon = (uint16_t)((s->corcon & ~D30_CORCON_DL) | ((uint16_t)(l + 1) << 8));
    } else if(s->do_level) {
        s->dcount = s->dcount_sh;
        s->dostart = s->dostart_sh;
        s->doend = s->doend_sh;
        s->do_level = 0;
    } else {
        s->sr &= (uint16_t)~D30_SR_DA;
        if(s->family33e) s->corcon &= (uint16_t)~D30_CORCON_DL;
    }
}

static void do_start(ctx_t *c, uint16_t count, uint32_t end)
{
    dspic30_state *s = c->s;
    if(s->sr & D30_SR_DA) {                       /* nest: save the outer loop */
        if(s->family33e) {
            /* dsPIC33E: 4-level DO stack (3 saved outer loops) */
            int l = s->do_level < 3 ? s->do_level : 2;
            s->dcount_stk[l] = s->dcount;
            s->dostart_stk[l] = s->dostart;
            s->doend_stk[l] = s->doend;
            s->do_level = (uint8_t)(l + 1);
        } else {
            s->dcount_sh = s->dcount;
            s->dostart_sh = s->dostart;
            s->doend_sh = s->doend;
            s->do_level = 1;
        }
    }
    if(s->family33e) s->corcon = (uint16_t)((s->corcon & ~D30_CORCON_DL) | ((uint16_t)(s->do_level + 1) << 8));
    s->dcount = count & (s->family33e ? 0x7FFF : 0x3FFF);
    s->dostart = (s->pc + 4) & 0x7FFFFEu;
    s->doend = end & 0x7FFFFEu;
    s->sr |= D30_SR_DA;
    if(s->dcount == 0) do_last_iteration(s);
}

static void do_end_check(ctx_t *c, uint32_t executed_pc)
{
    dspic30_state *s = c->s;
    if(!(s->sr & D30_SR_DA) || c->jumped || executed_pc != s->doend) {
        return;
    }
    c->next_pc = s->dostart;
    c->jumped = 1;
    if(--s->dcount == 0) do_last_iteration(s);
}

/* ------------------------------------------------------------------ */
/* Instruction groups                                                  */
/* ------------------------------------------------------------------ */

#define F(hi, lo) ((insn >> (lo)) & ((1u << ((hi) - (lo) + 1)) - 1u))

/* 3-operand math: Wb, Ws/#lit5, Wd (ADD, ADDC, SUB, SUBB, SUBR, SUBBR, AND, XOR, IOR) */
static void op_math3(ctx_t *c, uint32_t insn, int op)
{
    int byte = F(14, 14);
    uint32_t a = byte ? (c->s->w[F(18, 15)] & 0xFF) : c->s->w[F(18, 15)];
    uint32_t b;
    if(F(6, 5) == 3) {
        b = F(4, 0);
    } else {
        opnd_t src = ea(c, F(6, 4), F(3, 0), byte, 0);
        b = opnd_rd(c, src, byte);
    }
    opnd_t dst = ea_dst(c, F(13, 11), F(10, 7), byte, 0);
    opnd_wr(c, dst, math(c, op, a, b, byte), byte);
}

/* f, WREG ops: result to f (D=1) or WREG (D=0) */
static void op_fwreg(ctx_t *c, uint32_t insn, int op)
{
    int byte = F(14, 14), to_f = F(13, 13);
    uint32_t f = F(12, 0);
    uint32_t fv = rd(c, f, byte);
    uint32_t wv = byte ? (c->s->w[0] & 0xFF) : c->s->w[0];
    /* f is the first operand: ADD f = f + WREG, SUB f = f - WREG, SUBR f = WREG - f */
    uint32_t r = math(c, op, fv, wv, byte);
    if(to_f) wr(c, f, r, byte);
    else opnd_wr(c, (opnd_t){ 1, 0, 0 }, r, byte);
}

/* #lit10 ops on Wn: Wn = Wn op lit */
static void op_lit10(ctx_t *c, uint32_t insn, int op)
{
    int byte = F(14, 14);
    int n = F(3, 0);
    uint32_t lit = byte ? F(11, 4) : F(13, 4);
    uint32_t a = byte ? (c->s->w[n] & 0xFF) : c->s->w[n];
    uint32_t r = math(c, op, a, lit, byte);
    opnd_wr(c, (opnd_t){ 1, n, 0 }, r, byte);
}

static void op_bits_ws(ctx_t *c, uint32_t insn)
{
    uint8_t op = (uint8_t)(insn >> 16);
    int byte = (op <= 0xA2) && F(10, 10);
    int bit = byte ? (int)F(14, 12) : (int)F(15, 12);
    if(op == 0xA5 || op == 0xAD) bit = c->s->w[F(14, 11)] & 0xF;
    opnd_t o = ea(c, F(6, 4), F(3, 0), byte, 0);
    uint32_t v = opnd_rd(c, o, byte);
    uint32_t m = 1u << bit;
    switch(op) {
    case 0xA0: opnd_wr(c, o, v | m, byte); break;                    /* BSET */
    case 0xA1: opnd_wr(c, o, v & ~m, byte); break;                   /* BCLR */
    case 0xA2: opnd_wr(c, o, v ^ m, byte); break;                    /* BTG */
    case 0xA3:                                                        /* BTST.C / .Z */
    case 0xA5:
        if((op == 0xA3 && F(11, 11)) || (op == 0xA5 && F(15, 15))) set_flag(c, D30_SR_Z, !(v & m));
        else set_flag(c, D30_SR_C, (v & m) != 0);
        break;
    case 0xA4:                                                        /* BTSTS.C / .Z */
        if(F(11, 11)) set_flag(c, D30_SR_Z, !(v & m)); else set_flag(c, D30_SR_C, (v & m) != 0);
        opnd_wr(c, o, v | m, byte);
        break;
    case 0xA6: if(v & m) c->skip = 1; break;                          /* BTSS */
    case 0xA7: if(!(v & m)) c->skip = 1; break;                       /* BTSC */
    case 0xAD:                                                        /* BSW.C / BSW.Z */
        if(F(15, 15) ? !(SR(c) & D30_SR_Z) : (SR(c) & D30_SR_C)) v |= m; else v &= ~m;
        opnd_wr(c, o, v, byte);
        break;
    }
}

static void op_bits_f(ctx_t *c, uint32_t insn)
{
    uint8_t op = (uint8_t)(insn >> 16);
    uint32_t f = F(12, 0);
    uint32_t m = 1u << F(15, 13);
    uint32_t v = rd8(c, f);
    switch(op) {
    case 0xA8: wr8(c, f, (uint8_t)(v | m)); break;
    case 0xA9: wr8(c, f, (uint8_t)(v & ~m)); break;
    case 0xAA: wr8(c, f, (uint8_t)(v ^ m)); break;
    case 0xAB: set_flag(c, D30_SR_Z, !(v & m)); break;
    case 0xAC: set_flag(c, D30_SR_Z, !(v & m)); wr8(c, f, (uint8_t)(v | m)); break;
    case 0xAE: if(v & m) c->skip = 1; break;
    case 0xAF: if(!(v & m)) c->skip = 1; break;
    }
}

static void op_mul(ctx_t *c, uint32_t insn)
{
    uint32_t wb = c->s->w[F(14, 11)];
    int dfield = F(10, 7);
    int d = dfield & ~1;
    int su = F(16, 15);   /* 0 UU, 1 US, 2 SU, 3 SS  (B8:0 UU, B8:1 US, B9:0 SU, B9:1 SS) */
    uint32_t ws;
    int lit = F(6, 5) == 3;
    if(lit) ws = F(4, 0);
    else ws = opnd_rd(c, ea(c, F(6, 4), F(3, 0), 0, 0), 0);
    int64_t a = (su & 2) ? (int16_t)wb : (int64_t)(uint16_t)wb;
    int64_t b = (su & 1) && !lit ? (int16_t)ws : (int64_t)(uint16_t)ws;
    uint32_t r = (uint32_t)(a * b);
    if(c->s->family33e && dfield >= 14) {
        /* MUL.xx Wb, Ws, Acc (DS70157): the 32-bit product (sign per operand types, CORCON.US has
         * no effect), shifted left as a fractional product unless CORCON.IF, sign-extended to 40 bits */
        int64_t p = a * b;
        if(!(c->s->corcon & D30_CORCON_IF)) p *= 2;
        c->s->acc[dfield & 1] = p;                /* status bits are not affected */
        return;
    }
    if(c->s->family33e && (dfield & 1)) {
        c->s->w[d] = (uint16_t)r;                 /* MULW: 16-bit result in W(d) */
        return;
    }
    c->s->w[d] = (uint16_t)r;
    c->s->w[d + 1] = (uint16_t)(r >> 16);
}

static void op_div(ctx_t *c, uint32_t insn, int *repeat_first)
{
    dspic30_state *s = c->s;
    if(!*repeat_first) return;                    /* computed on the first REPEAT iteration */
    int unsig = F(15, 15), dbl = F(6, 6);
    int m = F(10, 7), n = F(3, 0);
    uint32_t divisor = s->w[n];
    int ov = 0;
    uint32_t q, r;
    if(divisor == 0 || (!unsig && (uint16_t)divisor == 0)) {
        if(s->family33f) { s->intcon1 |= D30_INTCON1_DIV0ERR; }
        trap(c, D30_TRAP_MATH);
        return;
    }
    if(unsig) {
        uint32_t dividend = dbl ? ((uint32_t)s->w[(m + 1) & 15] << 16) | s->w[m] : s->w[m];
        uint32_t qq = dividend / divisor;
        r = dividend % divisor;
        ov = qq > 0xFFFF;
        q = qq;
    } else {
        int32_t dividend = dbl ? (int32_t)(((uint32_t)s->w[(m + 1) & 15] << 16) | s->w[m]) : (int16_t)s->w[m];
        int32_t dv = (int16_t)divisor;
        if(dividend == INT32_MIN && dv == -1) { ov = 1; q = 0; r = 0; }
        else {
            int32_t qq = dividend / dv;
            r = (uint32_t)(dividend % dv);
            ov = qq > 32767 || qq < -32768;
            q = (uint32_t)qq;
        }
    }
    s->w[0] = (uint16_t)q;
    s->w[1] = (uint16_t)r;
    set_flag(c, D30_SR_OV, ov);
    set_flag(c, D30_SR_N, (q & 0x8000) != 0);
    set_flag(c, D30_SR_Z, (uint16_t)r == 0);
    set_flag(c, D30_SR_C, 0);
}

static void op_tbl(ctx_t *c, uint32_t insn)
{
    uint8_t op = (uint8_t)(insn >> 16);
    int byte = F(14, 14), high = F(15, 15);
    if(op == 0xBA) {                                                  /* TBLRDL/H */
        opnd_t src = ea(c, F(6, 4), F(3, 0), byte, 0);
        uint32_t ws = src.direct ? c->s->w[src.reg] : src.addr;
        uint32_t pa = ((uint32_t)(c->s->tblpag & 0xFF) << 16) | (ws & 0xFFFE);
        uint32_t word = c->b->prog_rd(c->b->ctx, pa) & 0xFFFFFF;
        uint32_t v;
        if(!high) v = byte ? ((ws & 1) ? (word >> 8) & 0xFF : word & 0xFF) : (word & 0xFFFF);
        else v = byte ? ((ws & 1) ? 0 : (word >> 16) & 0xFF) : ((word >> 16) & 0xFF);
        opnd_wr(c, ea_dst(c, F(13, 11), F(10, 7), byte, 0), v, byte);
    } else {                                                          /* TBLWTL/H */
        uint32_t v = opnd_rd(c, ea(c, F(6, 4), F(3, 0), byte, 0), byte);
        opnd_t dst = ea_dst(c, F(13, 11), F(10, 7), byte, 0);
        uint32_t wd = dst.direct ? c->s->w[dst.reg] : dst.addr;
        uint32_t pa = ((uint32_t)(c->s->tblpag & 0xFF) << 16) | (wd & 0xFFFF);
        if(c->b->prog_wr) c->b->prog_wr(c->b->ctx, pa, (uint16_t)v, high, byte);
    }
    c->cycles = 2;
}

static void op_movd(ctx_t *c, uint32_t insn)
{
    if(!F(15, 15)) {                                                  /* MOV.D Ws, Wnd */
        int d = F(10, 7) & ~1;
        int mode = F(6, 4), reg = F(3, 0);
        if(mode == 0) {
            c->s->w[d] = c->s->w[reg & ~1];
            c->s->w[d + 1] = c->s->w[(reg & ~1) + 1];
        } else {
            /* the whole double word moves; pre/post modify by 4 */
            uint16_t *w = c->s->w;
            uint32_t addr;
            switch(mode) {
            case 2: addr = w[reg]; w_step(c, reg, -4, 0, 0); break;
            case 3: addr = w[reg]; w_step(c, reg, 4, 0, 0); break;
            case 4: w_step(c, reg, -4, 0, 0); addr = w[reg]; break;
            case 5: w_step(c, reg, 4, 0, 0); addr = w[reg]; break;
            default: addr = w[reg]; break;
            }
            uint16_t lo = rd16(c, addr), hi = rd16(c, addr + 2);
            c->s->w[d] = lo;
            c->s->w[d + 1] = hi;
        }
    } else {                                                          /* MOV.D Wns, Wd */
        int sreg = F(3, 0) & ~1;
        uint16_t lo = c->s->w[sreg], hi = c->s->w[sreg + 1];
        int mode = F(13, 11), reg = F(10, 7);
        if(mode == 0) {
            c->s->w[reg & ~1] = lo;
            c->s->w[(reg & ~1) + 1] = hi;
        } else {
            uint16_t *w = c->s->w;
            uint32_t addr;
            switch(mode) {
            case 2: addr = w[reg]; w_step(c, reg, -4, 0, 0); break;
            case 3: addr = w[reg]; w_step(c, reg, 4, 0, 0); break;
            case 4: w_step(c, reg, -4, 0, 0); addr = w[reg]; break;
            case 5: w_step(c, reg, 4, 0, 0); addr = w[reg]; break;
            default: addr = w[reg]; break;
            }
            wr16(c, addr, lo);
            wr16(c, addr + 2, hi);
        }
    }
    c->cycles = 2;
}

static void op_shift_ws(ctx_t *c, uint32_t insn, int kind)
{
    int byte = F(14, 14);
    uint32_t v = opnd_rd(c, ea(c, F(6, 4), F(3, 0), byte, 0), byte);
    opnd_wr(c, ea_dst(c, F(13, 11), F(10, 7), byte, 0), shift1(c, kind, v, byte), byte);
}

static void op_shift_f(ctx_t *c, uint32_t insn, int kind)
{
    int byte = F(14, 14), to_f = F(13, 13);
    uint32_t f = F(12, 0);
    uint32_t r = shift1(c, kind, rd(c, f, byte), byte);
    if(to_f) wr(c, f, r, byte); else opnd_wr(c, (opnd_t){ 1, 0, 0 }, r, byte);
}

static void op_shift_multi(ctx_t *c, uint32_t insn)
{
    uint8_t op = (uint8_t)(insn >> 16);
    uint32_t v = c->s->w[F(14, 11)];
    /* #lit4, or Wns<4:0> (DS70157); a count above 15 empties the register (ASR fills with
     * the sign). sim30 is inconsistent for counts above 15, so those are not compared. */
    int sh = F(6, 6) ? (int)F(3, 0) : (int)(c->s->w[F(3, 0)] & 0x1F);
    uint32_t r;
    if(sh > 15) r = (op == 0xDE && F(15, 15) && (v & 0x8000)) ? 0xFFFF : 0;
    else if(op == 0xDD) r = (v << sh) & 0xFFFF;                       /* SL */
    else if(!F(15, 15)) r = v >> sh;                                  /* LSR */
    else r = (uint32_t)((int16_t)v >> sh) & 0xFFFF;                   /* ASR */
    c->s->w[F(10, 7)] = (uint16_t)r;
    set_nz(c, r, 0);
}

/* INC, INC2, DEC, DEC2, NEG, COM, CLR, SETM */
static uint32_t unary(ctx_t *c, int k, uint32_t v, int byte)
{
    uint32_t mask = byte ? 0xFFu : 0xFFFFu, r;
    switch(k) {
    case 0: return alu_add(c, v, 1, 0, byte, 0);
    case 1: return alu_add(c, v, 2, 0, byte, 0);
    case 2: return alu_sub(c, v, 1, 1, byte, 0);
    case 3: return alu_sub(c, v, 2, 1, byte, 0);
    case 4: return alu_sub(c, 0, v, 1, byte, 0);
    case 5: r = (~v) & mask; set_nz(c, r, byte); return r;
    case 6: return 0;
    default: return mask;
    }
}

static void op_unary_ws(ctx_t *c, uint32_t insn)
{
    int byte = F(14, 14), k = (int)((insn >> 15) & 7);
    uint32_t v = 0;
    if(k < 6) v = opnd_rd(c, ea(c, F(6, 4), F(3, 0), byte, 0), byte);
    opnd_wr(c, ea_dst(c, F(13, 11), F(10, 7), byte, 0), unary(c, k, v, byte), byte);
}

static void op_unary_f(ctx_t *c, uint32_t insn)
{
    int byte = F(14, 14), to_f = F(13, 13);
    int k = (int)((insn >> 15) & 7);
    uint32_t f = F(12, 0);
    uint32_t v = (k < 6) ? rd(c, f, byte) : 0;
    uint32_t r = unary(c, k, v, byte);
    if(to_f) wr(c, f, r, byte); else opnd_wr(c, (opnd_t){ 1, 0, 0 }, r, byte);
}

static void op_compare(ctx_t *c, uint32_t insn)
{
    uint8_t op = (uint8_t)(insn >> 16);
    if(op == 0xE0) {                                                  /* CP0 Ws */
        int byte = F(10, 10);
        uint32_t v = opnd_rd(c, ea(c, F(6, 4), F(3, 0), byte, 0), byte);
        alu_sub(c, v, 0, 1, byte, 0);
    } else if(op == 0xE1) {                                           /* CP / CPB Wb, Ws|#lit5 */
        int byte = F(10, 10), borrow = F(15, 15);
        uint32_t a = c->s->w[F(14, 11)];
        uint32_t lit = c->s->family33e ? ((F(9, 7) << 5) | F(4, 0)) : F(4, 0);    /* dsPIC33E: lit8 */
        uint32_t b = (F(6, 5) == 3) ? lit : opnd_rd(c, ea(c, F(6, 4), F(3, 0), byte, 0), byte);
        alu_sub(c, a, b, borrow ? carry(c) : 1, byte, borrow);
    } else if(op == 0xE2) {                                           /* CP0 f */
        int byte = F(14, 14);
        alu_sub(c, rd(c, F(12, 0), byte), 0, 1, byte, 0);
    } else {                                                          /* CP / CPB f (with WREG) */
        int byte = F(14, 14), borrow = F(15, 15);
        uint32_t wv = byte ? (c->s->w[0] & 0xFF) : c->s->w[0];
        alu_sub(c, rd(c, F(12, 0), byte), wv, borrow ? carry(c) : 1, byte, borrow);
    }
}

static void op_compare_skip(ctx_t *c, uint32_t insn)
{
    uint8_t op = (uint8_t)(insn >> 16);
    int byte = F(10, 10);
    uint32_t a = c->s->w[F(14, 11)], b = c->s->w[F(3, 0)];
    int32_t sa = byte ? (int8_t)a : (int16_t)a, sb = byte ? (int8_t)b : (int16_t)b;
    if(byte) { a &= 0xFF; b &= 0xFF; }
    int take;
    if(op == 0xE6) take = F(15, 15) ? (sa < sb) : (sa > sb);           /* CPSLT : CPSGT */
    else take = F(15, 15) ? (a == b) : (a != b);                        /* CPSEQ : CPSNE */
    int n = (int)F(9, 4);
    if(c->s->family33e && n > 1) {
        /* dsPIC33E CPBxx: branch by the signed 6-bit word offset (0 and 1 are the CPSxx skips) */
        if(take) {
            int off = n >= 32 ? n - 64 : n;
            jump(c, c->s->pc + 2 + 2 * (uint32_t)(int32_t)off);
            c->cycles = 5;
        }
        return;
    }
    if(take) c->skip = 1;
}

/* ------------------------------------------------------------------ */
/* Step                                                                */
/* ------------------------------------------------------------------ */
/* DSP engine: 40-bit accumulators and the MAC class (DS70157 ch. 4)   */
/* ------------------------------------------------------------------ */

#define ACC40_MAX ((int64_t)0x7FFFFFFFFFll)
#define ACC40_MIN (-(int64_t)0x8000000000ll)
#define ACC32_MAX ((int64_t)0x7FFFFFFFll)
#define ACC32_MIN (-(int64_t)0x80000000ll)

static int64_t sext40(int64_t v) { return (int64_t)((uint64_t)v << 24) >> 24; }

static void math_error(ctx_t *c)
{
    trap(c, D30_TRAP_MATH);
}

/* dsPIC33F records why: DIV0ERR, SFTACERR, OVAERR/OVBERR, COVAERR/COVBERR */
static void math_error_cause(ctx_t *c, uint16_t cause)
{
    if(c->s->family33f) {
        c->s->intcon1 |= cause;
    }
    math_error(c);
}

static void acc_summary(ctx_t *c)
{
    uint16_t sr = (uint16_t)(SR(c) & ~(D30_SR_OAB | D30_SR_SAB));
    if(sr & (D30_SR_OA | D30_SR_OB)) sr |= D30_SR_OAB;
    if(sr & (D30_SR_SA | D30_SR_SB)) sr |= D30_SR_SAB;
    SR(c) = sr;
}

/* Store the exact result `r` into accumulator `b` (0 = A, 1 = B): saturation per SATA/SATB and
 * ACCSAT (1.31 or 9.31), OA/OB from the guard bits, SA/SB (sticky) on saturation or on a
 * catastrophic overflow of bit 39, and the overflow traps enabled in INTCON1. */
static void acc_store(ctx_t *c, int b, int64_t r)
{
    dspic30_state *s = c->s;
    uint16_t oflag = b ? D30_SR_OB : D30_SR_OA, sflag = b ? D30_SR_SB : D30_SR_SA;
    int ov40 = r > ACC40_MAX || r < ACC40_MIN, catastrophic = 0;
    if(s->corcon & (b ? D30_CORCON_SATB : D30_CORCON_SATA)) {
        if(s->corcon & D30_CORCON_ACCSAT) {
            if(ov40) { r = r < 0 ? ACC40_MIN : ACC40_MAX; SR(c) |= sflag; }
        } else if(r > ACC32_MAX || r < ACC32_MIN) {
            r = r < 0 ? ACC32_MIN : ACC32_MAX;
            SR(c) |= sflag;
        }
    } else if(ov40) {
        r = sext40(r);
        SR(c) |= sflag;
        catastrophic = 1;
        if(s->intcon1 & D30_INTCON1_COVTE) math_error_cause(c, b ? D30_INTCON1_COVBERR : D30_INTCON1_COVAERR);
    }
    int guard = catastrophic || r > ACC32_MAX || r < ACC32_MIN;
    set_flag(c, oflag, guard);
    if(guard && (s->intcon1 & (b ? D30_INTCON1_OVBTE : D30_INTCON1_OVATE))) math_error_cause(c, b ? D30_INTCON1_OVBERR : D30_INTCON1_OVAERR);
    s->acc[b] = r;
    acc_summary(c);
}

/* 16x16 multiply: signed or unsigned (CORCON.US), fractional (shifted left) unless CORCON.IF
 * selects integer. `wrap33`: the result is taken as a 33-bit signed value, as Microchip's
 * simulators do on the accumulate path (MAC, MSC, MPY, SQRAC, EDAC) but not for the
 * instructions that load the product directly (SQR, ED, MPY.N). */
static int64_t dsp_product(ctx_t *c, uint16_t a, uint16_t b, int wrap33)
{
    int64_t p;
    if(c->s->corcon & D30_CORCON_US) p = (int64_t)a * (int64_t)b;
    else p = (int64_t)(int16_t)a * (int64_t)(int16_t)b;
    if(!(c->s->corcon & D30_CORCON_IF)) {
        p *= 2;
        if(wrap33) p = (int64_t)((uint64_t)p << 31) >> 31;
    }
    return p;
}

/* Load a product directly (SQR, ED, MPY.N): no saturation, OA/OB cleared. */
static void acc_load_product(ctx_t *c, int b, int64_t p)
{
    c->s->acc[b] = sext40(p);
    SR(c) &= (uint16_t)~(b ? D30_SR_OB : D30_SR_OA);
    acc_summary(c);
}

/* Accumulator high word as SAC/SAC.R store it: shifted (positive = right), rounded
 * (RND: 1 conventional, 0 convergent), then saturated to 0x7FFF/0x8000 when SATDW is set
 * and bits 39:31 are not all equal. */
static uint16_t acc_out(ctx_t *c, int b, int shift, int round)
{
    int64_t v = c->s->acc[b];
    v = shift >= 0 ? v >> shift : (int64_t)((uint64_t)v << -shift);
    v = sext40(v);
    if(round) {
        if(!(c->s->corcon & D30_CORCON_RND) && (v & 0xFFFF) == 0x8000) {
            if(v & 0x10000) v += 0x10000;
        } else if(v & 0x8000) {
            v += 0x10000;
        }
        v = sext40(v & ~(int64_t)0xFFFF);
    }
    /* the saturation sign is that of the accumulator before the shift (as Microchip's simulators) */
    if((c->s->corcon & D30_CORCON_SATDW) && (v > ACC32_MAX || v < ACC32_MIN))
        return c->s->acc[b] < 0 ? 0x8000 : 0x7FFF;
    return (uint16_t)(v >> 16);
}

/* X (W8/W9) or Y (W10/W11) prefetch: iiii = 0..3 [Wx]+=0,2,4,6; 4 none; 5..7 -=6,4,2;
 * +8 selects W9/W11, and 12 is [W9+W12] / [W11+W12]. Returns 0 when there is none. */
static int dsp_fetch(ctx_t *c, int x, int iiii, uint16_t *value)
{
    static const int step[8] = { 0, 2, 4, 6, 0, -6, -4, -2 };
    uint16_t *w = c->s->w;
    if(iiii == 4) return 0;
    int reg = (x ? 8 : 10) + (iiii >> 3);
    uint16_t addr = iiii == 12 ? (uint16_t)(w[reg] + w[12]) : w[reg];
    int in_y = addr >= c->s->ydata_start && addr <= c->s->ydata_end;
    if(in_y == x) {                               /* X fetch from Y space or Y fetch outside it */
        trap(c, D30_TRAP_ADDR);
        *value = 0;
    } else {
        *value = rd16(c, addr);
    }
    if(iiii != 12 && step[iiii & 7]) w_step(c, reg, step[iiii & 7], !x, 0);
    return 1;
}

static void dsp_writeback(ctx_t *c, int b, int aa)
{
    if(aa > 1) return;
    uint16_t v = acc_out(c, !b, 0, 1);            /* the other accumulator, rounded */
    if(aa == 0) c->s->w[13] = v;
    else { wr16(c, c->s->w[13], v); c->s->w[13] = (uint16_t)(c->s->w[13] + 2); }
}

/* MAC, MSC, MPY, MPY.N, CLR, MOVSAC (0xC0-0xC7). Returns 0 for an undefined form. */
static int op_mac(ctx_t *c, uint32_t insn)
{
    static const uint8_t pair[8][2] = { {4, 5}, {4, 6}, {4, 7}, {0, 0}, {5, 6}, {5, 7}, {6, 7}, {0, 0} };
    dspic30_state *s = c->s;
    int mmm = F(18, 16), b = F(15, 15), neg = F(14, 14);
    int xd = 4 + F(13, 12), yd = 4 + F(11, 10), ii = F(9, 6), jj = F(5, 2), aa = F(1, 0);
    uint16_t xv, yv;
    if(mmm == 3 || mmm == 7) {                    /* CLR / MOVSAC */
        if(neg || aa == 3) return 0;
        if(mmm == 3) {
            s->acc[b] = 0;
            SR(c) &= (uint16_t)~(b ? (D30_SR_OB | D30_SR_SB) : (D30_SR_OA | D30_SR_SA));
            acc_summary(c);
        }
    } else {
        uint16_t m1 = s->w[pair[mmm][0]], m2 = s->w[pair[mmm][1]];
        if(aa == 3 && neg) {                      /* MPY.N */
            acc_load_product(c, b, -dsp_product(c, m1, m2, 0));
        } else {                                  /* MAC, MSC, MPY (aa == 3) */
            int64_t p = dsp_product(c, m1, m2, 1);
            if(neg) p = -p;
            acc_store(c, b, aa == 3 ? p : s->acc[b] + p);
        }
    }
    int hx = dsp_fetch(c, 1, ii, &xv), hy = dsp_fetch(c, 0, jj, &yv);
    if(hx) s->w[xd] = xv;
    if(hy) s->w[yd] = yv;
    dsp_writeback(c, b, aa);
    return 1;
}

/* Squares and Euclidean distance (0xF0-0xF3): MAC/MPY Wm*Wm, ED, EDAC. */
static int op_sqr(ctx_t *c, uint32_t insn)
{
    dspic30_state *s = c->s;
    int m = 4 + F(17, 16), b = F(15, 15), ed = F(14, 14);
    int xd = 4 + F(13, 12), yd = 4 + F(11, 10), ii = F(9, 6), jj = F(5, 2), aa = F(1, 0);
    uint16_t xv = 0, yv = 0;
    if(!ed) {
        if(aa > 1) return 0;
        if(aa == 1) acc_load_product(c, b, dsp_product(c, s->w[m], s->w[m], 0));     /* SQR */
        else acc_store(c, b, s->acc[b] + dsp_product(c, s->w[m], s->w[m], 1));     /* SQRAC */
        int hx = dsp_fetch(c, 1, ii, &xv), hy = dsp_fetch(c, 0, jj, &yv);
        if(hx) s->w[xd] = xv;
        if(hy) s->w[yd] = yv;
    } else {
        if(aa < 2) return 0;
        if(aa == 3) acc_load_product(c, b, dsp_product(c, s->w[m], s->w[m], 0));     /* ED */
        else acc_store(c, b, s->acc[b] + dsp_product(c, s->w[m], s->w[m], 1));     /* EDAC */
        dsp_fetch(c, 1, ii, &xv);
        dsp_fetch(c, 0, jj, &yv);
        /* Both Microchip simulators set C/Z/OV/N/DC from this subtraction (DS70157 lists only
         * the accumulator status bits); the core follows the simulators. */
        s->w[xd] = (uint16_t)alu_sub(c, xv, yv, 1, 0, 0);
    }
    return 1;
}

/* SFTAC: positive n shifts right, negative left. Saturation (SATA/SATB) applies only to left
 * shifts that overflow 32 bits (ACCSAT=0) or 40 bits (ACCSAT=1), with the sign of the original
 * value; without saturation a left shift past bit 39 sets SA/SB. OA/OB follow the guard bits.
 * |n| > 16 is a math error and leaves the accumulator unchanged. */
static void acc_shift(ctx_t *c, int b, int n)
{
    dspic30_state *s = c->s;
    uint16_t oflag = b ? D30_SR_OB : D30_SR_OA, sflag = b ? D30_SR_SB : D30_SR_SA;
    int64_t a = s->acc[b], r;
    int update = 1;
    if(n > 16 || n < -16) {
        math_error_cause(c, D30_INTCON1_SFTACERR);
        update = 0;
        n = n > 40 ? 40 : n < -40 ? -40 : n;
    }
    r = n >= 0 ? a >> n : a * ((int64_t)1 << -n);
    if(n < 0) {
        int ov32 = r > ACC32_MAX || r < ACC32_MIN, ov40 = r > ACC40_MAX || r < ACC40_MIN;
        if(s->corcon & (b ? D30_CORCON_SATB : D30_CORCON_SATA)) {
            if(s->corcon & D30_CORCON_ACCSAT) {
                if(ov40) { r = a < 0 ? ACC40_MIN : ACC40_MAX; SR(c) |= sflag; }
            } else if(ov32) {
                r = a < 0 ? ACC32_MIN : ACC32_MAX;
                SR(c) |= sflag;
            }
        } else if(ov40) {
            SR(c) |= sflag;
            if(s->intcon1 & D30_INTCON1_COVTE) math_error_cause(c, b ? D30_INTCON1_COVBERR : D30_INTCON1_COVAERR);
        }
    }
    r = sext40(r);
    int guard = r > ACC32_MAX || r < ACC32_MIN;
    set_flag(c, oflag, guard);
    if(guard && (s->intcon1 & (b ? D30_INTCON1_OVBTE : D30_INTCON1_OVATE))) math_error_cause(c, b ? D30_INTCON1_OVBERR : D30_INTCON1_OVAERR);
    if(update) s->acc[b] = r;
    acc_summary(c);
}

/* SFTAC, ADD/LAC Ws, ADD/SUB/NEG Acc, SAC, SAC.R (0xC8-0xCD). */
static int op_acc(ctx_t *c, uint32_t insn)
{
    dspic30_state *s = c->s;
    uint8_t op = (uint8_t)(insn >> 16);
    int b = F(15, 15);
    switch(op) {
    case 0xC8: {                                  /* SFTAC Acc, #Slit6 / Wb */
        int n = F(6, 6) ? (int)F(5, 0) - (F(5, 5) ? 64 : 0) : (int)(int16_t)s->w[F(3, 0)];
        acc_shift(c, b, n);
        return 1;
    }
    case 0xC9: case 0xCA: {                       /* ADD Ws,#Slit4,Acc / LAC Ws,#Slit4,Acc */
        int sh = (int)F(10, 7) - (F(10, 10) ? 16 : 0);
        uint16_t v = (uint16_t)opnd_rd(c, ea(c, F(6, 4), F(3, 0), 0, F(14, 11)), 0);
        int64_t o = (int64_t)(int16_t)v * 65536;
        o = sh >= 0 ? o >> sh : o * ((int64_t)1 << -sh);
        acc_store(c, b, op == 0xC9 ? s->acc[b] + o : o);
        return 1;
    }
    case 0xCB:                                    /* ADD / NEG / SUB Acc */
        if(F(14, 14) || F(11, 0)) return 0;
        switch(F(13, 12)) {
        case 0: acc_store(c, b, s->acc[b] + s->acc[!b]); return 1;
        case 1: acc_store(c, b, -s->acc[b]); return 1;
        case 3: acc_store(c, b, s->acc[b] - s->acc[!b]); return 1;
        default: return 0;
        }
    case 0xCC: case 0xCD: {                       /* SAC / SAC.R Acc,#Slit4,Wd */
        int sh = (int)F(10, 7) - (F(10, 10) ? 16 : 0);
        uint16_t v = acc_out(c, b, sh, op == 0xCD);
        opnd_wr(c, ea_dst(c, F(6, 4), F(3, 0), 0, F(14, 11)), v, 0);
        return 1;
    }
    default: return 0;
    }
}

/* ------------------------------------------------------------------ */

void dspic30_reset(dspic30_state *s)
{
    memset(s, 0, sizeof(*s));
    s->w[15] = 0x0800;
    s->corcon = D30_CORCON_SATDW;                 /* reset value 0x0020 */
    s->intcon1_mask = 0x871E;                     /* dsPIC30F; the glue sets the 33F values */
    s->aivt_base = 0x84;
    s->intcon1_addr = 0x0080;
    s->stack_base = 0x0800;
    s->ydata_start = 0x1000;
    s->ydata_end = 0x17FF;
    s->doend = 0;
    s->ymodsrt = 0;
}

int dspic30_cpu_priority(const dspic30_state *s)
{
    return ((s->sr >> D30_SR_IPL_SHIFT) & 7) | ((s->corcon & D30_CORCON_IPL3) ? 8 : 0);
}

static void vector_to(ctx_t *c, uint32_t vector_addr, int priority)
{
    dspic30_state *s = c->s;
    uint32_t ret = s->pc;
    push16(c, (uint16_t)ret);
    push16(c, (uint16_t)(((s->sr & 0xFF) << 8) | ((s->corcon & D30_CORCON_IPL3) ? 0x80 : 0) | ((ret >> 16) & 0x7F)));
    s->sr = (uint16_t)((s->sr & ~(D30_SR_IPL | D30_SR_RA)) | ((priority & 7) << D30_SR_IPL_SHIFT));
    if(priority >= 8) s->corcon |= D30_CORCON_IPL3; else s->corcon &= (uint16_t)~D30_CORCON_IPL3;
    s->pc = c->b->prog_rd(c->b->ctx, vector_addr) & 0x7FFFFEu;
}

void dspic30_take_interrupt(dspic30_state *s, const dspic30_bus *bus, int irq, int priority)
{
    ctx_t c = { s, bus, 0, 0, 0, 0, 0, 0 };
    uint32_t base = s->altivt ? s->aivt_base : 0x04u;
    vector_to(&c, base + 2u * (uint32_t)(8 + irq), priority);
}

int dspic30_service_traps(dspic30_state *s, const dspic30_bus *bus)
{
    static const int prio[8] = { 0, 14, 13, 12, 11, 10, 0, 0 };
    uint32_t pending = s->pending_traps;
    int best = -1;
    for(int n = 1; n <= 5; n++) {
        if((pending & (1u << n)) && (best < 0 || prio[n] > prio[best])) best = n;
    }
    if(best < 0 || prio[best] <= dspic30_cpu_priority(s)) {
        return 0;
    }
    s->pending_traps &= ~(1u << best);
    ctx_t c = { s, bus, 0, 0, 0, 0, 0, 0 };
    uint32_t base = s->altivt ? s->aivt_base : 0x04u;
    vector_to(&c, base + 2u * (uint32_t)best, prio[best]);
    return 1;
}

uint32_t dspic30_step(dspic30_state *s, const dspic30_bus *bus)
{
    ctx_t cx = { s, bus, 0, 0, 0, 0, 1, 0 };
    ctx_t *c = &cx;
    uint32_t pc = s->pc;
    uint32_t insn = bus->prog_rd(bus->ctx, pc) & 0xFFFFFF;
    uint8_t op = (uint8_t)(insn >> 16);
    int repeating = (s->sr & D30_SR_RA) != 0;
    /* DIV under REPEAT #17 rewrites W0/W1 on every iteration in hardware; here the result is
     * computed once, on the first iteration, and the remaining iterations only take time. */
    int div_first = !(repeating && s->div_done);
    s->last_insn = insn;
    c->next_pc = (pc + 2 * insn_words(insn)) & 0x7FFFFEu;

    switch(op) {
    case 0x00: break;                                                 /* NOP */
    case 0x01: {                                                      /* CALL/RCALL/GOTO/BRA Wn */
        uint16_t wn = s->w[F(3, 0)];
        if(s->family33e) {
            /* dsPIC33E: bits 10:9 select CALL/RCALL/GOTO/BRA; bit 15: CALL.L/GOTO.L, PC<22:16> in W(www) */
            if(F(15, 15)) {
                uint32_t target = ((uint32_t)(s->w[F(14, 11)] & 0x7F) << 16) | wn;
                if(F(10, 9) == 0) call_to(c, pc + 2, target); else jump(c, target);
                c->cycles = 4;
                break;
            }
            switch(F(10, 9)) {
            case 0: call_to(c, pc + 2, wn); break;
            case 1: call_to(c, pc + 2, pc + 2 + 2 * (uint32_t)(int32_t)(int16_t)wn); break;
            case 2: jump(c, wn); break;
            default: jump(c, pc + 2 + 2 * (uint32_t)(int32_t)(int16_t)wn); break;
            }
            c->cycles = 4;
            break;
        }
        switch(F(14, 13)) {
        case 0: call_to(c, pc + 2, wn); break;
        case 1: call_to(c, pc + 2, pc + 2 + 2 * (uint32_t)(int32_t)(int16_t)wn); break;
        case 2: jump(c, wn); break;
        default: jump(c, pc + 2 + 2 * (uint32_t)(int32_t)(int16_t)wn); break;
        }
        c->cycles = 2;
        break;
    }
    case 0x02: case 0x04: {                                           /* CALL / GOTO lit23 */
        uint32_t w2 = bus->prog_rd(bus->ctx, pc + 2) & 0xFFFFFF;
        uint32_t target = (insn & 0xFFFE) | ((w2 & 0x7F) << 16);
        if(op == 0x02) call_to(c, pc + 4, target); else jump(c, target);
        c->cycles = 2;
        break;
    }
    case 0x05: {                                                      /* RETLW */
        int byte = F(14, 14);
        uint32_t lit = byte ? F(11, 4) : F(13, 4);
        opnd_wr(c, (opnd_t){ 1, (int)F(3, 0), 0 }, lit, byte);
    }
    /* fall through */
    case 0x06:
        if(op == 0x06 && F(14, 14)) {                                 /* RETFIE */
            uint16_t hi = pop16(c), lo = pop16(c);
            s->sr = (uint16_t)((s->sr & 0xFF00) | (hi >> 8));
            if(hi & 0x80) s->corcon |= D30_CORCON_IPL3; else s->corcon &= (uint16_t)~D30_CORCON_IPL3;
            jump(c, ((uint32_t)(hi & 0x7F) << 16) | lo);
        } else {                                                      /* RETURN, RETLW */
            uint16_t hi = pop16(c), lo = pop16(c);
            jump(c, ((uint32_t)(hi & 0x7F) << 16) | lo);
        }
        c->cycles = 3;
        break;
    case 0x07:                                                        /* RCALL slit16 */
        call_to(c, pc + 2, pc + 2 + 2 * (uint32_t)(int32_t)(int16_t)F(15, 0));
        c->cycles = 2;
        break;
    case 0x08: {                                                      /* DO #lit14 / DO Wn */
        uint32_t w2 = bus->prog_rd(bus->ctx, pc + 2) & 0xFFFF;
        uint16_t count = F(15, 15) ? s->w[F(3, 0)] : (uint16_t)(s->family33e ? F(14, 0) : F(13, 0));
        do_start(c, count, pc + 4 + 2 * (uint32_t)(int32_t)(int16_t)w2);
        c->cycles = 2;
        break;
    }
    case 0x09:                                                        /* REPEAT */
        if(s->family33e) s->rcount = F(15, 15) ? (s->w[F(3, 0)] & 0x7FFF) : (uint16_t)F(14, 0);
        else s->rcount = F(15, 15) ? (s->w[F(3, 0)] & 0x3FFF) : (uint16_t)F(13, 0);
        s->sr |= D30_SR_RA;
        s->div_done = 0;
        break;
    case 0x0C: case 0x0D: case 0x0E: case 0x0F: {                     /* BRA OA/OB/SA/SB */
        static const uint16_t bit[4] = { D30_SR_OA, D30_SR_OB, D30_SR_SA, D30_SR_SB };
        if(s->sr & bit[op - 0x0C]) { jump(c, pc + 2 + 2 * (uint32_t)(int32_t)(int16_t)F(15, 0)); c->cycles = 2; }
        break;
    }
    case 0x10: case 0x11: case 0x12: case 0x13: case 0x14: case 0x15: case 0x16: case 0x17:
        op_math3(c, insn, M_SUBR); break;
    case 0x18: case 0x19: case 0x1A: case 0x1B: case 0x1C: case 0x1D: case 0x1E: case 0x1F:
        op_math3(c, insn, M_SUBBR); break;
    case 0x20: case 0x21: case 0x22: case 0x23: case 0x24: case 0x25: case 0x26: case 0x27:
    case 0x28: case 0x29: case 0x2A: case 0x2B: case 0x2C: case 0x2D: case 0x2E: case 0x2F:
        s->w[F(3, 0)] = (uint16_t)F(19, 4);                           /* MOV #lit16, Wn */
        break;
    case 0x30: case 0x31: case 0x32: case 0x33: case 0x34: case 0x35: case 0x36: case 0x37:
    case 0x38: case 0x39: case 0x3A: case 0x3B: case 0x3C: case 0x3D: case 0x3E: case 0x3F:
        if(cond_true(c, op & 0xF)) { jump(c, pc + 2 + 2 * (uint32_t)(int32_t)(int16_t)F(15, 0)); c->cycles = 2; }
        break;
    case 0x40: case 0x41: case 0x42: case 0x43: case 0x44: case 0x45: case 0x46: case 0x47:
        op_math3(c, insn, M_ADD); break;
    case 0x48: case 0x49: case 0x4A: case 0x4B: case 0x4C: case 0x4D: case 0x4E: case 0x4F:
        op_math3(c, insn, M_ADDC); break;
    case 0x50: case 0x51: case 0x52: case 0x53: case 0x54: case 0x55: case 0x56: case 0x57:
        op_math3(c, insn, M_SUB); break;
    case 0x58: case 0x59: case 0x5A: case 0x5B: case 0x5C: case 0x5D: case 0x5E: case 0x5F:
        op_math3(c, insn, M_SUBB); break;
    case 0x60: case 0x61: case 0x62: case 0x63: case 0x64: case 0x65: case 0x66: case 0x67:
        op_math3(c, insn, M_AND); break;
    case 0x68: case 0x69: case 0x6A: case 0x6B: case 0x6C: case 0x6D: case 0x6E: case 0x6F:
        op_math3(c, insn, M_XOR); break;
    case 0x70: case 0x71: case 0x72: case 0x73: case 0x74: case 0x75: case 0x76: case 0x77:
        op_math3(c, insn, M_IOR); break;
    case 0x78: case 0x79: case 0x7A: case 0x7B: case 0x7C: case 0x7D: case 0x7E: case 0x7F: {
        int byte = F(14, 14), wb = F(18, 15);                         /* MOV Ws, Wd */
        uint32_t v = opnd_rd(c, ea(c, F(6, 4), F(3, 0), byte, wb), byte);
        opnd_wr(c, ea_dst(c, F(13, 11), F(10, 7), byte, wb), v, byte);
        break;
    }
    case 0x80: case 0x81: case 0x82: case 0x83: case 0x84: case 0x85: case 0x86: case 0x87:
        s->w[F(3, 0)] = rd16(c, F(18, 4) << 1);                       /* MOV f, Wnd */
        break;
    case 0x88: case 0x89: case 0x8A: case 0x8B: case 0x8C: case 0x8D: case 0x8E: case 0x8F:
        wr16(c, F(18, 4) << 1, s->w[F(3, 0)]);                         /* MOV Wns, f */
        break;
    case 0x90: case 0x91: case 0x92: case 0x93: case 0x94: case 0x95: case 0x96: case 0x97:
    case 0x98: case 0x99: case 0x9A: case 0x9B: case 0x9C: case 0x9D: case 0x9E: case 0x9F: {
        int byte = F(14, 14);                                          /* MOV [Ws+Slit10] <-> Wd */
        int32_t k = (int32_t)((F(18, 15) << 6) | (F(13, 11) << 3) | F(6, 4));
        if(k & 0x200) k -= 0x400;
        if(!byte) k *= 2;
        if(op < 0x98) {
            uint32_t addr = (uint16_t)(s->w[F(3, 0)] + k);
            opnd_wr(c, (opnd_t){ 1, (int)F(10, 7), 0 }, rd(c, addr, byte), byte);
        } else {
            uint32_t addr = (uint16_t)(s->w[F(10, 7)] + k);
            uint32_t v = byte ? (s->w[F(3, 0)] & 0xFF) : s->w[F(3, 0)];
            wr(c, addr, v, byte);
        }
        break;
    }
    case 0xA0: case 0xA1: case 0xA2: case 0xA3: case 0xA4: case 0xA5: case 0xA6: case 0xA7: case 0xAD:
        op_bits_ws(c, insn); break;
    case 0xA8: case 0xA9: case 0xAA: case 0xAB: case 0xAC: case 0xAE: case 0xAF:
        op_bits_f(c, insn); break;
    case 0xB0: case 0xB1: case 0xB2: case 0xB3: {
        static const int ops[8] = { M_ADD, M_ADDC, M_SUB, M_SUBB, M_AND, M_XOR, M_IOR, M_MOV };
        int k = (int)((insn >> 15) & 7);
        if(k == 7) {                                                   /* MOV #lit10 / MOV.B #lit8 */
            int byte = F(14, 14);
            opnd_wr(c, (opnd_t){ 1, (int)F(3, 0), 0 }, byte ? F(11, 4) : F(13, 4), byte);
        } else {
            op_lit10(c, insn, ops[k]);
        }
        break;
    }
    case 0xB4: case 0xB5: case 0xB6: case 0xB7: {
        static const int ops[8] = { M_ADD, M_ADDC, M_SUB, M_SUBB, M_AND, M_XOR, M_IOR, M_MOV };
        int k = (int)((insn >> 15) & 7);
        if(k == 7) {                                                   /* MOV WREG, f */
            int byte = F(14, 14);
            wr(c, F(12, 0), byte ? (s->w[0] & 0xFF) : s->w[0], byte);
        } else {
            op_fwreg(c, insn, ops[k]);
        }
        break;
    }
    case 0xB8: case 0xB9: op_mul(c, insn); break;
    case 0xBA: case 0xBB: op_tbl(c, insn); break;
    case 0xBC: {                                                      /* MUL f: W3:W2 = WREG * f */
        int byte = F(14, 14);
        uint32_t f = rd(c, F(12, 0), byte);
        uint32_t wv = byte ? (s->w[0] & 0xFF) : s->w[0];
        uint32_t r = f * wv;
        s->w[2] = (uint16_t)r;
        if(!byte) s->w[3] = (uint16_t)(r >> 16);
        break;
    }
    case 0xBD: op_fwreg(c, insn, F(15, 15) ? M_SUBBR : M_SUBR); break;
    case 0xBE: op_movd(c, insn); break;
    case 0xBF: {                                                      /* MOV f, WREG / MOV f */
        int byte = F(14, 14), to_f = F(13, 13);
        uint32_t f = F(12, 0);
        uint32_t v = rd(c, f, byte);
        set_nz(c, v, byte);
        if(to_f) wr(c, f, v, byte); else opnd_wr(c, (opnd_t){ 1, 0, 0 }, v, byte);
        break;
    }
    case 0xC0: case 0xC1: case 0xC2: case 0xC3: case 0xC4: case 0xC5: case 0xC6: case 0xC7:
        if(!op_mac(c, insn)) goto undefined;
        break;
    case 0xC8: case 0xC9: case 0xCA: case 0xCB: case 0xCC: case 0xCD:
        if(!op_acc(c, insn)) goto undefined;
        break;
    case 0xF0: case 0xF1: case 0xF2: case 0xF3:
        if(!op_sqr(c, insn)) goto undefined;
        break;
    case 0xCF: {                                                      /* FF1R / FF1L */
        uint32_t v = opnd_rd(c, ea(c, F(6, 4), F(3, 0), 0, 0), 0);
        uint32_t r = 0;
        if(v) {
            if(!F(15, 15)) { r = 1; while(!(v & 1)) { v >>= 1; r++; } }
            else { r = 1; while(!(v & 0x8000)) { v <<= 1; r++; } }
        }
        set_flag(c, D30_SR_C, r == 0);
        s->w[F(10, 7)] = (uint16_t)r;
        break;
    }
    case 0xD0: case 0xD1: case 0xD2: case 0xD3: {
        static const int kinds[8] = { SH_SL, -1, SH_LSR, SH_ASR, SH_RLNC, SH_RLC, SH_RRNC, SH_RRC };
        int k = kinds[(insn >> 15) & 7];
        if(k < 0) goto undefined;
        op_shift_ws(c, insn, k);
        break;
    }
    case 0xD4: case 0xD5: case 0xD6: case 0xD7: {
        static const int kinds[8] = { SH_SL, -1, SH_LSR, SH_ASR, SH_RLNC, SH_RLC, SH_RRNC, SH_RRC };
        int k = kinds[(insn >> 15) & 7];
        if(k < 0) goto undefined;
        op_shift_f(c, insn, k);
        break;
    }
    case 0xD8: op_div(c, insn, &div_first); if(repeating) s->div_done = 1; break;
    case 0xDA: c->ev |= D30_EV_BREAK; break;                          /* BREAK */
    case 0xDD: case 0xDE: op_shift_multi(c, insn); break;
    case 0xDF: {                                                      /* FBCL */
        uint32_t v = opnd_rd(c, ea(c, F(6, 4), F(3, 0), 0, 0), 0);
        int sign = (v >> 15) & 1, n = 0;
        for(int bit = 14; bit >= 0 && (int)((v >> bit) & 1) == sign; bit--) n++;
        set_flag(c, D30_SR_C, n == 15);
        s->w[F(10, 7)] = (uint16_t)(-(n < 15 ? n : 15));
        break;
    }
    case 0xE0: case 0xE1: case 0xE2: case 0xE3: op_compare(c, insn); break;
    case 0xE6: case 0xE7: op_compare_skip(c, insn); break;
    case 0xE8: case 0xE9: case 0xEA: case 0xEB: op_unary_ws(c, insn); break;
    case 0xEC: case 0xED: case 0xEE: case 0xEF: op_unary_f(c, insn); break;
    case 0xF8: push16(c, rd16(c, F(15, 0))); break;                   /* PUSH f */
    case 0xF9: wr16(c, F(15, 0), pop16(c)); break;                    /* POP f */
    case 0xFA:
        if(!F(15, 15)) {                                              /* LNK #lit14 */
            push16(c, s->w[14]);
            s->w[14] = s->w[15];
            s->w[15] = (uint16_t)(s->w[15] + F(13, 0));
        } else {                                                      /* ULNK */
            s->w[15] = s->w[14];
            s->w[14] = pop16(c);
        }
        break;
    case 0xFB: {                                                      /* SE / ZE */
        uint32_t v = opnd_rd(c, ea(c, F(6, 4), F(3, 0), 1, 0), 1);
        uint32_t r = F(15, 15) ? v : (uint32_t)(uint16_t)(int16_t)(int8_t)v;
        s->w[F(10, 7)] = (uint16_t)r;
        set_nz(c, r, 0);
        set_flag(c, D30_SR_C, F(15, 15) ? 1 : !(r & 0x8000));
        break;
    }
    case 0xFC: s->disicnt = (uint16_t)F(13, 0); break;                /* DISI */
    case 0xFD: {
        int n = F(3, 0);
        switch(F(15, 14)) {
        case 0: { uint16_t t = s->w[n]; s->w[n] = s->w[F(10, 7)]; s->w[F(10, 7)] = t; break; }   /* EXCH */
        case 1: {                                                     /* DAW.B */
            /* adjust each nibble that is above 9 or carried; C = carry out of the adjustment */
            uint32_t v = s->w[n] & 0xFF;
            if((v & 0xF) > 9 || (s->sr & D30_SR_DC)) v += 0x06;
            if(((v >> 4) & 0x1F) > 9 || (s->sr & D30_SR_C)) v += 0x60;
            set_flag(c, D30_SR_C, v > 0xFF);
            s->w[n] = (uint16_t)((s->w[n] & 0xFF00) | (v & 0xFF));
            break;
        }
        case 2: s->w[n] = (uint16_t)((s->w[n] << 8) | (s->w[n] >> 8)); break;                 /* SWAP.W */
        default: s->w[n] = (uint16_t)((s->w[n] & 0xFF00) | ((s->w[n] << 4) & 0xF0) | ((s->w[n] >> 4) & 0x0F)); break;
        }
        break;
    }
    case 0xFE:
        switch(F(15, 13)) {
        case 0: c->ev |= D30_EV_RESET; break;                         /* RESET */
        case 2: c->ev |= F(0, 0) ? D30_EV_IDLE : D30_EV_SLEEP; break; /* PWRSAV */
        case 3: c->ev |= D30_EV_CLRWDT; break;                        /* CLRWDT */
        case 4:                                                       /* POP.S */
            memcpy(s->w, s->shadow_w, sizeof(s->shadow_w));
            s->sr = (uint16_t)((s->sr & ~0x10Fu) | (s->shadow_sr & 0x10F));
            break;
        case 5:                                                       /* PUSH.S */
            memcpy(s->shadow_w, s->w, sizeof(s->shadow_w));
            s->shadow_sr = s->sr & 0x10F;
            break;
        case 1:                                                       /* BOOTSWP (no dual partition) */
            if(!s->family33e) goto undefined;
            break;
        case 6: {                                                     /* MOVPAG #lit10 / Wn, page */
            if(!s->family33e) goto undefined;
            uint16_t v = F(12, 12) ? s->w[F(3, 0)] : (uint16_t)F(9, 0);
            switch(F(11, 10)) {
            case 0: s->dsrpag = v & 0x3FF; break;
            case 1: s->dswpag = v & 0x1FF; break;
            case 2: s->tblpag = v & 0xFF; break;
            default: goto undefined;
            }
            break;
        }
        default: goto undefined;
        }
        break;
    case 0xFF: break;                                                 /* NOPR */
    default:
        goto undefined;
    }

    /* REPEAT: the following instruction executes RCOUNT+1 times. */
    if(op == 0x09) {
        s->pc = c->next_pc;
    } else if(repeating && !c->jumped) {
        if(s->rcount == 0) {
            s->sr &= (uint16_t)~D30_SR_RA;
            s->div_done = 0;
            s->pc = c->next_pc;
        } else {
            s->rcount--;
        }
    } else {
        if(c->skip) {
            uint32_t next = bus->prog_rd(bus->ctx, c->next_pc) & 0xFFFFFF;
            c->next_pc = (c->next_pc + 2 * insn_words(next)) & 0x7FFFFEu;
            c->cycles += insn_words(next);
        }
        do_end_check(c, pc);
        s->pc = c->next_pc;
    }
    if(s->disicnt) s->disicnt--;
    s->cycles = c->cycles;
    if(s->pending_traps) c->ev |= D30_EV_TRAP;
    return c->ev;

undefined:
    s->cycles = 1;
    return c->ev | D30_EV_UNDEF;
}
