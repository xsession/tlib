/*
 * Motorola CPU32 instruction interpreter (see cpu32_core.h). Written from the CPU32 Reference Manual: section 3
 * (addressing), 4 (instruction set), 5 (processing states), 6 (exceptions).
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include "cpu32_core.h"

#include <setjmp.h>
#include <stddef.h>

typedef const cpu32_bus bus_t;

#ifdef CPU32_DIFFTEST
int cpu32_full_format_illegal;               /* instrumentation for the out-of-tree difftest */
#endif

#define C CPU32_SR_C
#define V CPU32_SR_V
#define Z CPU32_SR_Z
#define N CPU32_SR_N
#define X CPU32_SR_X

/* faults leave the instruction through the step's jmp_buf */
enum { FAULT_NONE, FAULT_EXCEPTION };

typedef struct fault {
    jmp_buf jb;
    int vector;
    uint32_t address;           /* address error: the access */
    uint16_t ssw;
} fault_t;

static void raise(cpu32_state *s, int vector)
{
    fault_t *f = (fault_t *)s->jump;
    f->vector = vector;
    longjmp(f->jb, 1);
}

static inline uint32_t mask_of(int size)
{
    return size == 1 ? 0xFFu : size == 2 ? 0xFFFFu : 0xFFFFFFFFu;
}

static inline uint32_t msb_of(int size)
{
    return size == 1 ? 0x80u : size == 2 ? 0x8000u : 0x80000000u;
}

static inline int32_t sext(uint32_t v, int size)
{
    return size == 1 ? (int32_t)(int8_t)v : size == 2 ? (int32_t)(int16_t)v : (int32_t)v;
}

static inline int super(const cpu32_state *s)
{
    return (s->sr & CPU32_SR_S) != 0;
}

/* ---------------------------------------------------------------- bus */

static void address_error(cpu32_state *s, uint32_t a, int size, int fc, int read)
{
    fault_t *f = (fault_t *)s->jump;
    f->address = a;
    /* SSW: RW (bit 6), LG/SIZ (bits 5-3: 01 long ... simplified: SIZ 00 long, 01 byte, 10 word), FUNC (2-0) */
    f->ssw = (uint16_t)((read ? 0x40 : 0) | ((size == 4 ? 0 : size == 1 ? 1 : 2) << 4) | (fc & 7));
    raise(s, CPU32_VEC_ADDRESS_ERROR);
}

static uint32_t rd(cpu32_state *s, bus_t *b, uint32_t a, int size, int fc)
{
    if(s->coldfire && size > 1 && (a & (uint32_t)(size - 1)) && fc != CPU32_FC_SUP_PROG && fc != CPU32_FC_USER_PROG) {
        /* misaligned operands take several bus cycles */
        if(a & 1) {
            uint32_t v = 0;
            for(int i = 0; i < size; i++) {
                v = v << 8 | (b->read(b->ctx, a + (uint32_t)i, 1, fc) & 0xFF);
            }
            return v;
        }
        uint32_t h = b->read(b->ctx, a, 2, fc) & 0xFFFF;
        return h << 16 | (b->read(b->ctx, a + 2, 2, fc) & 0xFFFF);
    }
    if(size > 1 && (a & 1)) {
        address_error(s, a, size, fc, 1);
    }
    return b->read(b->ctx, a, size, fc) & mask_of(size);
}

static void wr(cpu32_state *s, bus_t *b, uint32_t a, uint32_t v, int size, int fc)
{
    if(s->coldfire && size > 1 && (a & (uint32_t)(size - 1))) {
        if(a & 1) {
            for(int i = 0; i < size; i++) {
                b->write(b->ctx, a + (uint32_t)i, v >> (8 * (size - 1 - i)) & 0xFF, 1, fc);
            }
        } else {
            b->write(b->ctx, a, v >> 16, 2, fc);
            b->write(b->ctx, a + 2, v & 0xFFFF, 2, fc);
        }
        return;
    }
    if(size > 1 && (a & 1)) {
        address_error(s, a, size, fc, 0);
    }
    b->write(b->ctx, a, v & mask_of(size), size, fc);
}

static inline int data_fc(const cpu32_state *s)
{
    return super(s) ? CPU32_FC_SUP_DATA : CPU32_FC_USER_DATA;
}

static inline int prog_fc(const cpu32_state *s)
{
    return super(s) ? CPU32_FC_SUP_PROG : CPU32_FC_USER_PROG;
}

static uint32_t rdd(cpu32_state *s, bus_t *b, uint32_t a, int size)
{
    return rd(s, b, a, size, data_fc(s));
}

static void wrd(cpu32_state *s, bus_t *b, uint32_t a, uint32_t v, int size)
{
    wr(s, b, a, v, size, data_fc(s));
}

static uint16_t fetch16(cpu32_state *s, bus_t *b)
{
    uint16_t w = (uint16_t)rd(s, b, s->pc, 2, prog_fc(s));
    s->pc += 2;
    return w;
}

static uint32_t fetch32(cpu32_state *s, bus_t *b)
{
    uint32_t hi = fetch16(s, b);
    return hi << 16 | fetch16(s, b);
}

static void push16(cpu32_state *s, bus_t *b, uint32_t v)
{
    s->a[7] -= 2;
    wrd(s, b, s->a[7], v, 2);
}

static void push32(cpu32_state *s, bus_t *b, uint32_t v)
{
    s->a[7] -= 4;
    wrd(s, b, s->a[7], v, 4);
}

static uint32_t pop16(cpu32_state *s, bus_t *b)
{
    uint32_t v = rdd(s, b, s->a[7], 2);
    s->a[7] += 2;
    return v;
}

static uint32_t pop32(cpu32_state *s, bus_t *b)
{
    uint32_t v = rdd(s, b, s->a[7], 4);
    s->a[7] += 4;
    return v;
}

/* ---------------------------------------------------------------- status register */

void cpu32_set_sr(cpu32_state *s, uint16_t sr)
{
    if(s->coldfire) {
        s->sr = sr & COLDFIRE_SR_MASK;      /* one stack pointer */
        return;
    }
    sr &= CPU32_SR_MASK;
    if((sr ^ s->sr) & CPU32_SR_S) {
        uint32_t t = s->a[7];
        s->a[7] = s->osp;
        s->osp = t;
    }
    s->sr = sr;
}

static inline void set_ccr(cpu32_state *s, uint32_t ccr)
{
    s->sr = (uint16_t)((s->sr & 0xFF00) | (ccr & 0x1F));
}

static inline void flags(cpu32_state *s, uint32_t clear, uint32_t set)
{
    s->sr = (uint16_t)((s->sr & ~clear) | set);
}

/* N and Z from a result, V and C cleared (logical operations, moves) */
static void logic_flags(cpu32_state *s, uint32_t r, int size)
{
    r &= mask_of(size);
    flags(s, N | Z | V | C, (r & msb_of(size) ? N : 0) | (r ? 0 : Z));
}

static int cond(const cpu32_state *s, int cc)
{
    uint16_t f = s->sr;
    int c = (f & C) != 0, v = (f & V) != 0, z = (f & Z) != 0, n = (f & N) != 0;
    switch(cc & 15) {
    case 0: return 1;                       /* T */
    case 1: return 0;                       /* F */
    case 2: return !c && !z;                /* HI */
    case 3: return c || z;                  /* LS */
    case 4: return !c;                      /* CC */
    case 5: return c;                       /* CS */
    case 6: return !z;                      /* NE */
    case 7: return z;                       /* EQ */
    case 8: return !v;                      /* VC */
    case 9: return v;                       /* VS */
    case 10: return !n;                     /* PL */
    case 11: return n;                      /* MI */
    case 12: return n == v;                 /* GE */
    case 13: return n != v;                 /* LT */
    case 14: return !z && n == v;           /* GT */
    default: return z || n != v;            /* LE */
    }
}

/* ---------------------------------------------------------------- arithmetic */

static uint32_t do_add(cpu32_state *s, uint32_t d, uint32_t src, int size, int extend, int setx)
{
    uint32_t m = mask_of(size), msb = msb_of(size);
    uint32_t x = extend ? ((s->sr & X) ? 1 : 0) : 0;
    d &= m;
    src &= m;
    uint64_t wide = (uint64_t)d + src + x;
    uint32_t r = (uint32_t)wide & m;
    uint32_t f = 0;
    if(wide > m) {
        f |= C | (setx ? X : 0);
    }
    if((src ^ r) & (d ^ r) & msb) {
        f |= V;
    }
    if(r & msb) {
        f |= N;
    }
    uint32_t clear = N | V | C | (setx ? X : 0);
    if(extend) {
        if(r) {
            clear |= Z;                     /* ADDX: Z cleared if nonzero, else unchanged */
        }
    } else {
        clear |= Z;
        f |= r ? 0 : Z;
    }
    flags(s, clear, f);
    return r;
}

/* d - src (- X); setx 0 for CMP */
static uint32_t do_sub(cpu32_state *s, uint32_t d, uint32_t src, int size, int extend, int setx)
{
    uint32_t m = mask_of(size), msb = msb_of(size);
    uint32_t x = extend ? ((s->sr & X) ? 1 : 0) : 0;
    d &= m;
    src &= m;
    uint32_t r = (d - src - x) & m;
    uint32_t f = 0;
    if((uint64_t)src + x > d) {
        f |= C | (setx ? X : 0);
    }
    if((src ^ d) & (r ^ d) & msb) {
        f |= V;
    }
    if(r & msb) {
        f |= N;
    }
    uint32_t clear = N | V | C | (setx ? X : 0);
    if(extend) {
        if(r) {
            clear |= Z;
        }
    } else {
        clear |= Z;
        f |= r ? 0 : Z;
    }
    flags(s, clear, f);
    return r;
}

/* ---------------------------------------------------------------- effective addresses */

enum { EA_DREG, EA_AREG, EA_MEM, EA_IMM };

typedef struct ea {
    int kind;
    int reg;
    uint32_t addr;              /* memory address, or the immediate value */
    int fc;
} ea_t;

/* mode classes: bit n for mode index n (Dn, An, (An), (An)+, -(An), (d16,An), (d8,An,Xn), abs.W, abs.L, (d16,PC),
 * (d8,PC,Xn), #imm) */
#define M_ALL   0xFFF
#define M_DATA  0xFFD
#define M_MEM   0xFFC
#define M_CTRL  0x7E4
#define M_ALT   0x1FF
#define M_DALT  0x1FD
#define M_MALT  0x1FC
#define M_CALT  0x1E4
#define M_DNPC  0x7FD           /* data modes without immediate */

static int mode_index(int mode, int reg)
{
    if(mode < 7) {
        return mode;
    }
    return reg <= 4 ? 7 + reg : -1;
}

static int ea_ok(int mode, int reg, int mask)
{
    int i = mode_index(mode, reg);
    return i >= 0 && (mask >> i) & 1;
}

/* indexed modes: brief or full extension word; base is An or the address of the extension word */
static uint32_t indexed(cpu32_state *s, bus_t *b, uint32_t base)
{
    uint16_t ext = fetch16(s, b);
    int r = (ext >> 12) & 7;
    uint32_t idx = (ext & 0x8000) ? s->a[r] : s->d[r];
    if(s->coldfire && (ext & 0x0F00) != 0x0800 && (ext & 0x0F00) != 0x0A00 && (ext & 0x0F00) != 0x0C00) {
        address_error(s, s->pc, 2, prog_fc(s), 1);      /* only long indexes, times 1, 2 or 4 */
    }
    if(!(ext & 0x0800)) {
        idx = (uint32_t)(int32_t)(int16_t)idx;
    }
    idx <<= (ext >> 9) & 3;
    if(!(ext & 0x0100)) {
        return base + (uint32_t)(int32_t)(int8_t)ext + idx;
    }
    /* full format: no memory indirection on the CPU32 (I/IS must be 0), BD size 00 is reserved */
    int bdsize = (ext >> 4) & 3;
    if((ext & 7) != 0 || bdsize == 0 || (ext & 8)) {
#ifdef CPU32_DIFFTEST
        cpu32_full_format_illegal = 1;
#endif
        raise(s, CPU32_VEC_ILLEGAL);
    }
    uint32_t bd = bdsize == 2 ? (uint32_t)(int32_t)(int16_t)fetch16(s, b) : bdsize == 3 ? fetch32(s, b) : 0;
    if(ext & 0x80) {
        base = 0;
    }
    if(ext & 0x40) {
        idx = 0;
    }
    return base + bd + idx;
}

/* Resolve an effective address (the caller checked the mode); post-increment/pre-decrement happen here. */
static ea_t resolve(cpu32_state *s, bus_t *b, int mode, int reg, int size)
{
    ea_t e;
    e.reg = reg;
    e.fc = data_fc(s);
    e.addr = 0;
    switch(mode) {
    case 0: e.kind = EA_DREG; return e;
    case 1: e.kind = EA_AREG; return e;
    case 2: e.kind = EA_MEM; e.addr = s->a[reg]; return e;
    case 3:
        e.kind = EA_MEM;
        e.addr = s->a[reg];
        s->a[reg] += (size == 1 && reg == 7) ? 2 : size;
        return e;
    case 4:
        e.kind = EA_MEM;
        s->a[reg] -= (size == 1 && reg == 7) ? 2 : size;
        e.addr = s->a[reg];
        return e;
    case 5:
        e.kind = EA_MEM;
        e.addr = s->a[reg] + (uint32_t)(int32_t)(int16_t)fetch16(s, b);
        return e;
    case 6:
        e.kind = EA_MEM;
        e.addr = indexed(s, b, s->a[reg]);
        return e;
    }
    e.kind = EA_MEM;
    switch(reg) {
    case 0: e.addr = (uint32_t)(int32_t)(int16_t)fetch16(s, b); break;
    case 1: e.addr = fetch32(s, b); break;
    case 2: {
        uint32_t base = s->pc;
        e.addr = base + (uint32_t)(int32_t)(int16_t)fetch16(s, b);
        e.fc = prog_fc(s);
        break;
    }
    case 3: {
        uint32_t base = s->pc;
        e.addr = indexed(s, b, base);
        e.fc = prog_fc(s);
        break;
    }
    case 4:
        e.kind = EA_IMM;
        e.addr = size == 4 ? fetch32(s, b) : size == 2 ? fetch16(s, b) : (fetch16(s, b) & 0xFF);
        break;
    default:
        raise(s, CPU32_VEC_ILLEGAL);
    }
    return e;
}

static uint32_t ea_read(cpu32_state *s, bus_t *b, const ea_t *e, int size)
{
    switch(e->kind) {
    case EA_DREG: return s->d[e->reg] & mask_of(size);
    case EA_AREG: return s->a[e->reg] & mask_of(size);
    case EA_IMM: return e->addr & mask_of(size);
    default: return rd(s, b, e->addr, size, e->fc);
    }
}

static void set_dreg(cpu32_state *s, int r, uint32_t v, int size)
{
    uint32_t m = mask_of(size);
    s->d[r] = (s->d[r] & ~m) | (v & m);
}

static void ea_write(cpu32_state *s, bus_t *b, const ea_t *e, uint32_t v, int size)
{
    switch(e->kind) {
    case EA_DREG: set_dreg(s, e->reg, v, size); break;
    case EA_AREG: s->a[e->reg] = (uint32_t)sext(v, size); break;
    case EA_IMM: raise(s, CPU32_VEC_ILLEGAL); break;
    default: wr(s, b, e->addr, v, size, e->fc); break;
    }
}

/* read <ea> with a mode check */
static uint32_t read_ea(cpu32_state *s, bus_t *b, int mode, int reg, int size, int allowed)
{
    if(!ea_ok(mode, reg, allowed)) {
        raise(s, CPU32_VEC_ILLEGAL);
    }
    ea_t e = resolve(s, b, mode, reg, size);
    return ea_read(s, b, &e, size);
}

static ea_t get_ea(cpu32_state *s, bus_t *b, int mode, int reg, int size, int allowed)
{
    if(!ea_ok(mode, reg, allowed)) {
        raise(s, CPU32_VEC_ILLEGAL);
    }
    return resolve(s, b, mode, reg, size);
}

/* control addressing modes: the address itself (LEA, PEA, JMP, JSR, MOVEM ...) */
static uint32_t control_address(cpu32_state *s, bus_t *b, int mode, int reg)
{
    ea_t e = get_ea(s, b, mode, reg, 4, M_CTRL);
    return e.addr;
}

static int size_of(int ss)
{
    return ss == 0 ? 1 : ss == 1 ? 2 : ss == 2 ? 4 : 0;
}

/* ---------------------------------------------------------------- exceptions */

static void privilege(cpu32_state *s)
{
    if(!super(s)) {
        raise(s, CPU32_VEC_PRIVILEGE);
    }
}

/* Build the stack frame and jump through the vector. format 0, 2 or 0xC. */
static void exception(cpu32_state *s, bus_t *b, int vector, int format, uint32_t pc, uint32_t faulted,
                      const fault_t *f)
{
    uint16_t old = s->sr;
    if(s->coldfire) {
        uint32_t sp = s->a[7];
        uint32_t status = !f || (vector != CPU32_VEC_ADDRESS_ERROR && vector != CPU32_VEC_BUS_ERROR) ? 0
                          : (f->ssw & 3) == 2 ? 4 : (f->ssw & 0x40) ? 12 : 8;
        s->sr = (uint16_t)((s->sr | CPU32_SR_S) & ~CPU32_SR_T1);
        s->a[7] &= ~3u;
        push32(s, b, pc);
        push32(s, b, (4 + (sp & 3)) << 28 | (status >> 2) << 26 | (uint32_t)vector << 18 | (status & 3) << 16 | old);
        s->pc = rd(s, b, s->vbr + (uint32_t)vector * 4, 4, CPU32_FC_SUP_DATA);
        s->last_vector = vector;
        s->state = CPU32_RUNNING;
        return;
    }
    cpu32_set_sr(s, (uint16_t)((s->sr | CPU32_SR_S) & ~(CPU32_SR_T0 | CPU32_SR_T1)));
    uint16_t fv = (uint16_t)(format << 12 | (vector * 4));
    if(format == 0xC) {
        push16(s, b, f ? f->ssw : 0);       /* +$16 SSW */
        push16(s, b, 0);                    /* +$14 internal transfer count */
        push32(s, b, faulted);              /* +$10 current instruction PC */
        push32(s, b, 0);                    /* +$0C DBUF */
        push32(s, b, f ? f->address : 0);   /* +$08 fault address */
    } else if(format == 2) {
        push32(s, b, faulted);
    }
    push16(s, b, fv);
    push32(s, b, pc);
    push16(s, b, old);
    s->pc = rd(s, b, s->vbr + (uint32_t)vector * 4, 4, CPU32_FC_SUP_DATA);
    s->last_vector = vector;
    s->state = CPU32_RUNNING;
}

void cpu32_interrupt(cpu32_state *s, const cpu32_bus *b, int level, int vector)
{
    fault_t f;
    void *outer = s->jump;
    s->jump = &f;
    if(setjmp(f.jb) == 0) {
        exception(s, b, vector, 0, s->pc, 0, NULL);
        s->sr = (uint16_t)((s->sr & ~(CPU32_SR_I | (s->coldfire ? COLDFIRE_SR_M : 0))) | ((level & 7) << 8));
    } else {
        s->state = CPU32_HALTED;            /* a fault while stacking: double bus fault */
    }
    s->jump = outer;
}

void cpu32_reset(cpu32_state *s, const cpu32_bus *b)
{
    for(int i = 0; i < 8; i++) {
        s->d[i] = 0;
        s->a[i] = 0;
    }
    s->osp = 0;
    s->sr = 0x2700;
    s->vbr = 0;
    s->sfc = s->dfc = 0;
    s->state = CPU32_RUNNING;
    s->last_vector = -1;
    s->ir = 0;
    s->a[7] = b->read(b->ctx, 0, 4, CPU32_FC_SUP_PROG);
    s->pc = b->read(b->ctx, 4, 4, CPU32_FC_SUP_PROG);
    s->ppc = s->pc;
}

/* ---------------------------------------------------------------- shifts and rotates */

/* kind: 0 AS, 1 LS, 2 ROX, 3 RO; left: direction */
static uint32_t shift(cpu32_state *s, uint32_t v, int size, int kind, int left, int count)
{
    uint32_t m = mask_of(size), msb = msb_of(size);
    v &= m;
    uint32_t f = 0;
    int xbit = (s->sr & X) ? 1 : 0;
    if(count == 0) {
        f = (kind == 2 && xbit) ? C : 0;    /* ROX: C = X; others: C cleared */
        flags(s, N | Z | V | C, f | ((v & msb) ? N : 0) | (v ? 0 : Z));
        return v;
    }
    int c = 0, vflag = 0;
    for(int i = 0; i < count; i++) {
        if(left) {
            c = (v & msb) != 0;
            uint32_t in = kind == 2 ? (uint32_t)xbit : kind == 3 ? (uint32_t)c : 0;
            uint32_t nv = ((v << 1) | in) & m;
            if(kind == 0 && ((nv ^ v) & msb)) {
                vflag = 1;
            }
            v = nv;
        } else {
            c = v & 1;
            uint32_t in;
            if(kind == 0) {
                in = v & msb;
            } else if(kind == 2) {
                in = xbit ? msb : 0;
            } else if(kind == 3) {
                in = c ? msb : 0;
            } else {
                in = 0;
            }
            v = ((v >> 1) | in) & m;
        }
        if(kind == 2) {
            xbit = c;
        }
    }
    f = (c ? C : 0) | (vflag && !s->coldfire ? V : 0) | ((v & msb) ? N : 0) | (v ? 0 : Z);
    if(kind == 3) {
        flags(s, N | Z | V | C, f);         /* RO: X not affected */
    } else {
        flags(s, X | N | Z | V | C, f | (c ? X : 0));
    }
    return v;
}

/* ---------------------------------------------------------------- BCD */

/* decimal add/subtract with the binary carries of each digit and the decimal correction (the hardware's method;
 * also defined for digits above 9). N and V are undefined on the CPU32; they follow the corrected result. */
static uint32_t bcd_add(cpu32_state *s, uint32_t d, uint32_t src)
{
    uint32_t x = (s->sr & X) ? 1 : 0;
    uint32_t ss = (d + src + x) & 0xFF;
    uint32_t bc = ((d & src) | (~ss & d) | (~ss & src)) & 0x88;     /* binary carries out of each digit */
    uint32_t dc = (((ss + 0x66) ^ ss) & 0x110) >> 1;                /* digits above 9 */
    uint32_t corf = (bc | dc) - ((bc | dc) >> 2);                   /* 6 for each digit that carries */
    uint32_t r = (ss + corf) & 0xFF;
    int carry = ((bc | (ss & ~r)) >> 7) & 1;
    int over = ((~ss & r) >> 7) & 1;
    flags(s, X | C | N | V | (r ? Z : 0), (carry ? (X | C) : 0) | ((r & 0x80) ? N : 0) | (over ? V : 0));
    return r;
}

static uint32_t bcd_sub(cpu32_state *s, uint32_t d, uint32_t src)
{
    uint32_t x = (s->sr & X) ? 1 : 0;
    uint32_t dd = (d - src - x) & 0xFF;
    uint32_t bc = ((~d & src) | (dd & ~d) | (dd & src)) & 0x88;      /* binary borrows into each digit */
    uint32_t corf = bc - (bc >> 2);
    uint32_t r = (dd - corf) & 0xFF;
    int borrow = ((bc | (~dd & r)) >> 7) & 1;
    int over = ((dd & ~r) >> 7) & 1;
    flags(s, X | C | N | V | (r ? Z : 0), (borrow ? (X | C) : 0) | ((r & 0x80) ? N : 0) | (over ? V : 0));
    return r;
}

/* ---------------------------------------------------------------- multiply and divide */

static void mul_long(cpu32_state *s, bus_t *b, uint16_t op)
{
    uint16_t ext = fetch16(s, b);             /* reserved bits are not decoded */
    uint32_t src = read_ea(s, b, (op >> 3) & 7, op & 7, 4, M_DATA);
    int dl = (ext >> 12) & 7, dh = ext & 7;
    int sign = (ext & 0x0800) != 0, wide = (ext & 0x0400) != 0;
    uint64_t r;
    int over;
    if(sign) {
        int64_t p = (int64_t)(int32_t)src * (int32_t)s->d[dl];
        r = (uint64_t)p;
        over = p != (int64_t)(int32_t)p;
    } else {
        r = (uint64_t)src * s->d[dl];
        over = (r >> 32) != 0;
    }
    if(s->coldfire) {
        if(wide) {
            raise(s, CPU32_VEC_ILLEGAL);
        }
        over = 0;
    }
    if(wide) {
        s->d[dh] = (uint32_t)(r >> 32);
        s->d[dl] = (uint32_t)r;
        flags(s, N | Z | V | C, ((r >> 63) ? N : 0) | (r ? 0 : Z));
    } else {
        s->d[dl] = (uint32_t)r;
        flags(s, N | Z | V | C, ((r & 0x80000000u) ? N : 0) | ((uint32_t)r ? 0 : Z) | (over ? V : 0));
    }
}

static void div_long(cpu32_state *s, bus_t *b, uint16_t op)
{
    uint16_t ext = fetch16(s, b);
    uint32_t src = read_ea(s, b, (op >> 3) & 7, op & 7, 4, M_DATA);
    int dq = (ext >> 12) & 7, dr = ext & 7;
    int sign = (ext & 0x0800) != 0, wide = (ext & 0x0400) != 0;
    if(src == 0) {
        flags(s, C, 0);
        raise(s, CPU32_VEC_ZERO_DIVIDE);
    }
    if(s->coldfire) {                               /* DIVS.L, DIVU.L; with another register REMS.L, REMU.L */
        uint32_t x = s->d[dq], q, rem;
        if(wide) {
            raise(s, CPU32_VEC_ILLEGAL);
        }
        if(sign && x == 0x80000000u && src == 0xFFFFFFFFu) {
            flags(s, N | Z | V | C, V);
            return;
        }
        q = sign ? (uint32_t)((int32_t)x / (int32_t)src) : x / src;
        rem = sign ? (uint32_t)((int32_t)x % (int32_t)src) : x % src;
        s->d[dr] = dr != dq ? rem : q;
        flags(s, N | Z | V | C, ((q & 0x80000000u) ? N : 0) | (q ? 0 : Z));
        return;
    }
    if(sign) {
        int64_t dividend = wide ? (int64_t)((uint64_t)s->d[dr] << 32 | s->d[dq]) : (int64_t)(int32_t)s->d[dq];
        int64_t divisor = (int32_t)src;
        if(dividend == INT64_MIN && divisor == -1) {
            flags(s, V | C, V);
            return;
        }
        int64_t q = dividend / divisor, rem = dividend % divisor;
        if(q != (int64_t)(int32_t)q) {
            flags(s, V | C, V);
            return;
        }
        if(dr != dq) {
            s->d[dr] = (uint32_t)rem;
        }
        s->d[dq] = (uint32_t)q;
        flags(s, N | Z | V | C, (((uint32_t)q & 0x80000000u) ? N : 0) | ((uint32_t)q ? 0 : Z));
    } else {
        uint64_t dividend = wide ? ((uint64_t)s->d[dr] << 32 | s->d[dq]) : s->d[dq];
        uint64_t q = dividend / src, rem = dividend % src;
        if(q >> 32) {
            flags(s, V | C, V);
            return;
        }
        if(dr != dq) {
            s->d[dr] = (uint32_t)rem;
        }
        s->d[dq] = (uint32_t)q;
        flags(s, N | Z | V | C, (((uint32_t)q & 0x80000000u) ? N : 0) | ((uint32_t)q ? 0 : Z));
    }
}

static void div_word(cpu32_state *s, bus_t *b, uint16_t op, int sign)
{
    int r = (op >> 9) & 7;
    uint32_t src = read_ea(s, b, (op >> 3) & 7, op & 7, 2, M_DATA);
    if(src == 0) {
        flags(s, C, 0);
        raise(s, CPU32_VEC_ZERO_DIVIDE);
    }
    if(sign) {
        int32_t dividend = (int32_t)s->d[r];
        int32_t divisor = (int16_t)src;
        if(dividend == INT32_MIN && divisor == -1) {
            flags(s, V | C, V);
            return;
        }
        int32_t q = dividend / divisor, rem = dividend % divisor;
        if(q != (int16_t)q) {
            flags(s, V | C, V);
            return;
        }
        s->d[r] = ((uint32_t)rem & 0xFFFF) << 16 | ((uint32_t)q & 0xFFFF);
        flags(s, N | Z | V | C, ((q & 0x8000) ? N : 0) | ((q & 0xFFFF) ? 0 : Z));
    } else {
        uint32_t q = s->d[r] / src, rem = s->d[r] % src;
        if(q > 0xFFFF) {
            flags(s, V | C, V);
            return;
        }
        s->d[r] = rem << 16 | q;
        flags(s, N | Z | V | C, ((q & 0x8000) ? N : 0) | (q ? 0 : Z));
    }
}

/* ---------------------------------------------------------------- table lookup and interpolate */

static void tbl(cpu32_state *s, bus_t *b, uint16_t op)
{
    uint16_t ext = fetch16(s, b);
    int dx = (ext >> 12) & 7;
    int sign = (ext & 0x0800) != 0, noround = (ext & 0x0400) != 0;
    int size = size_of((ext >> 6) & 3);
    if(!size || (ext & 0x8200)) {
        raise(s, CPU32_VEC_ILLEGAL);
    }
    int64_t e0, e1;
    if(ext & 0x0100) {
        if(ext & 0x3F) {
            raise(s, CPU32_VEC_ILLEGAL);
        }
        if(!ea_ok((op >> 3) & 7, op & 7, M_CTRL)) {
            raise(s, CPU32_VEC_ILLEGAL);
        }
        uint32_t base = control_address(s, b, (op >> 3) & 7, op & 7);
        uint32_t at = base + ((s->d[dx] >> 8) & 0xFF) * (uint32_t)size;
        uint32_t w0 = rdd(s, b, at, size), w1 = rdd(s, b, at + (uint32_t)size, size);
        e0 = sign ? sext(w0, size) : (int64_t)w0;
        e1 = sign ? sext(w1, size) : (int64_t)w1;
    } else {
        if((op & 0x38) != 0 || (ext & 0x38)) {
            raise(s, CPU32_VEC_ILLEGAL);
        }
        uint32_t w0 = s->d[op & 7] & mask_of(size), w1 = s->d[ext & 7] & mask_of(size);
        e0 = sign ? sext(w0, size) : (int64_t)w0;
        e1 = sign ? sext(w1, size) : (int64_t)w1;
    }
    int64_t frac = s->d[dx] & 0xFF;
    int64_t adj = (e1 - e0) * frac;                 /* the adjusted difference, 8 fraction bits */
    uint32_t f = 0;
    if(noround) {
        int64_t r = e0 * 256 + adj;
        uint32_t out;
        if(size == 4) {
            out = (uint32_t)r;                      /* 24 integer bits and the fraction */
            int64_t ip = r >> 8;
            if(sign ? (ip < -(1 << 23) || ip > (1 << 23) - 1) : (ip > 0xFFFFFF || ip < 0)) {
                f |= V;
            }
        } else if(size == 1) {
            out = sign ? (uint32_t)(int32_t)(int16_t)r : (uint32_t)(r & 0xFFFF);
        } else {
            out = sign ? (uint32_t)(((int32_t)((uint32_t)r << 8)) >> 8) : (uint32_t)(r & 0xFFFFFF);
        }
        s->d[dx] = out;
        f |= ((out & 0x80000000u) ? N : 0) | (out ? 0 : Z);
    } else {
        /* round to nearest: an adjusted fraction of one half or more away from zero moves one unit */
        int64_t q = adj >= 0 ? (adj + 128) >> 8 : -((-adj + 128) >> 8);
        int64_t r = e0 + q;
        uint32_t m = mask_of(size);
        uint32_t out = (uint32_t)r & m;
        set_dreg(s, dx, out, size);
        f |= ((out & msb_of(size)) ? N : 0) | (out ? 0 : Z);
    }
    flags(s, N | Z | V | C, f);
}

/* ---------------------------------------------------------------- instruction groups */

static void move_group(cpu32_state *s, bus_t *b, uint16_t op)
{
    int size = (op >> 12) == 1 ? 1 : (op >> 12) == 3 ? 2 : 4;
    int smode = (op >> 3) & 7, sreg = op & 7;
    int dmode = (op >> 6) & 7, dreg = (op >> 9) & 7;
    if(dmode == 1) {                                /* MOVEA */
        if(size == 1) {
            raise(s, CPU32_VEC_ILLEGAL);
        }
        if(!ea_ok(smode, sreg, M_ALL)) {
            raise(s, CPU32_VEC_ILLEGAL);
        }
        uint32_t v = read_ea(s, b, smode, sreg, size, M_ALL);
        s->a[dreg] = (uint32_t)sext(v, size);
        return;
    }
    if(!ea_ok(smode, sreg, size == 1 ? M_DATA : M_ALL) || !ea_ok(dmode, dreg, M_DALT)) {
        raise(s, CPU32_VEC_ILLEGAL);
    }
    uint32_t v = read_ea(s, b, smode, sreg, size, M_ALL);
    ea_t d = resolve(s, b, dmode, dreg, size);
    ea_write(s, b, &d, v, size);
    logic_flags(s, v, size);
}

/* immediate to CCR/SR: kind 0 OR, 1 AND, 5 EOR */
static int imm_to_sr(cpu32_state *s, bus_t *b, uint16_t op, int kind)
{
    int to_sr = (op & 0x40) != 0;
    if(to_sr) {
        privilege(s);
    }
    uint16_t imm = fetch16(s, b);
    uint16_t cur = to_sr ? s->sr : (uint16_t)(s->sr & 0xFF);
    uint16_t v = kind == 0 ? (cur | imm) : kind == 1 ? (cur & imm) : (cur ^ imm);
    if(to_sr) {
        cpu32_set_sr(s, v);
    } else {
        set_ccr(s, v);
    }
    return 0;
}

static int group0(cpu32_state *s, bus_t *b, uint16_t op)
{
    int mode = (op >> 3) & 7, reg = op & 7;
    if(op & 0x0100) {
        if(mode == 1) {                             /* MOVEP */
            int dr = (op >> 9) & 7, opm = (op >> 6) & 3;
            uint32_t a = s->a[reg] + (uint32_t)(int32_t)(int16_t)fetch16(s, b);
            int n = (opm & 1) ? 4 : 2;
            if(opm & 2) {
                for(int i = 0; i < n; i++) {
                    wrd(s, b, a + 2 * (uint32_t)i, s->d[dr] >> (8 * (n - 1 - i)), 1);
                }
            } else {
                uint32_t v = 0;
                for(int i = 0; i < n; i++) {
                    v = v << 8 | rdd(s, b, a + 2 * (uint32_t)i, 1);
                }
                set_dreg(s, dr, v, n);
            }
            return 1;
        }
        /* dynamic bit operations */
        int type = (op >> 6) & 3;
        uint32_t bit = s->d[(op >> 9) & 7];
        if(mode == 0) {
            bit &= 31;
            uint32_t v = s->d[reg];
            flags(s, Z, (v >> bit) & 1 ? 0 : Z);
            if(type == 1) {
                s->d[reg] = v ^ (1u << bit);
            } else if(type == 2) {
                s->d[reg] = v & ~(1u << bit);
            } else if(type == 3) {
                s->d[reg] = v | (1u << bit);
            }
            return 1;
        }
        bit &= 7;
        ea_t e = get_ea(s, b, mode, reg, 1, type == 0 ? M_DATA : M_DALT);
        uint32_t v = ea_read(s, b, &e, 1);
        flags(s, Z, (v >> bit) & 1 ? 0 : Z);
        if(type == 1) {
            ea_write(s, b, &e, v ^ (1u << bit), 1);
        } else if(type == 2) {
            ea_write(s, b, &e, v & ~(1u << bit), 1);
        } else if(type == 3) {
            ea_write(s, b, &e, v | (1u << bit), 1);
        }
        return 1;
    }
    int kind = (op >> 9) & 7;
    int ss = (op >> 6) & 3;
    if(kind == 4) {                                 /* static bit operations */
        uint16_t ext = fetch16(s, b);         /* bit number: the upper byte is not decoded */
        int type = ss;
        if(mode != 0 && !ea_ok(mode, reg, type == 0 ? M_DNPC : M_DALT)) {
            raise(s, CPU32_VEC_ILLEGAL);
        }
        if(mode == 0) {
            uint32_t bit = ext & 31;
            uint32_t v = s->d[reg];
            flags(s, Z, (v >> bit) & 1 ? 0 : Z);
            if(type == 1) {
                s->d[reg] = v ^ (1u << bit);
            } else if(type == 2) {
                s->d[reg] = v & ~(1u << bit);
            } else if(type == 3) {
                s->d[reg] = v | (1u << bit);
            }
            return 1;
        }
        uint32_t bit = ext & 7;
        ea_t e = get_ea(s, b, mode, reg, 1, type == 0 ? M_DNPC : M_DALT);
        uint32_t v = ea_read(s, b, &e, 1);
        flags(s, Z, (v >> bit) & 1 ? 0 : Z);
        if(type == 1) {
            ea_write(s, b, &e, v ^ (1u << bit), 1);
        } else if(type == 2) {
            ea_write(s, b, &e, v & ~(1u << bit), 1);
        } else if(type == 3) {
            ea_write(s, b, &e, v | (1u << bit), 1);
        }
        return 1;
    }
    if(ss == 3) {
        if(kind <= 2) {                             /* CMP2 / CHK2 */
            int size = size_of(kind);
            uint16_t ext = fetch16(s, b);
            uint32_t a = control_address(s, b, mode, reg);
            uint32_t lo = rdd(s, b, a, size), hi = rdd(s, b, a + (uint32_t)size, size);
            int r = (ext >> 12) & 7;
            uint32_t v, m;
            if(ext & 0x8000) {
                v = s->a[r];
                lo = (uint32_t)sext(lo, size);
                hi = (uint32_t)sext(hi, size);
                m = 0xFFFFFFFFu;
            } else {
                m = mask_of(size);
                v = s->d[r] & m;
            }
            /* out of bounds when (Rn - lower) > (upper - lower), modulo the size: works for signed and unsigned pairs */
            int out = ((v - lo) & m) > ((hi - lo) & m);
            int eq = v == (lo & m) || v == (hi & m);
            flags(s, Z | C, (eq ? Z : 0) | (out ? C : 0));
            if(out && (ext & 0x0800)) {
                raise(s, CPU32_VEC_CHK);
            }
            return 1;
        }
        raise(s, CPU32_VEC_ILLEGAL);                /* CALLM/RTM/CAS/CAS2: not on the CPU32 */
    }
    if(kind == 7) {                                 /* MOVES */
        if(!ea_ok(mode, reg, M_MALT)) {
            raise(s, CPU32_VEC_ILLEGAL);
        }
        privilege(s);
        int size = size_of(ss);
        uint16_t ext = fetch16(s, b);
        ea_t e = get_ea(s, b, mode, reg, size, M_MALT);
        int r = (ext >> 12) & 7;
        if(ext & 0x0800) {
            uint32_t v = (ext & 0x8000) ? s->a[r] : s->d[r];
            wr(s, b, e.addr, v, size, (int)(s->dfc & 7));
        } else {
            uint32_t v = rd(s, b, e.addr, size, (int)(s->sfc & 7));
            if(ext & 0x8000) {
                s->a[r] = (uint32_t)sext(v, size);
            } else {
                set_dreg(s, r, v, size);
            }
        }
        return 1;
    }
    if(kind == 6 || (kind <= 5 && kind != 4)) {
        if((op & 0x3F) == 0x3C && (kind == 0 || kind == 1 || kind == 5)) {
            if(ss == 0 || ss == 1) {                /* to CCR (byte) / to SR (word) */
                imm_to_sr(s, b, op, kind);
                return 0;
            }
            raise(s, CPU32_VEC_ILLEGAL);
        }
        int size = size_of(ss);
        uint32_t imm = size == 4 ? fetch32(s, b) : size == 2 ? fetch16(s, b) : (fetch16(s, b) & 0xFF);
        ea_t e = get_ea(s, b, mode, reg, size, kind == 6 ? M_DNPC : M_DALT);
        uint32_t v = ea_read(s, b, &e, size);
        switch(kind) {
        case 0: v |= imm; logic_flags(s, v, size); break;
        case 1: v &= imm; logic_flags(s, v, size); break;
        case 5: v ^= imm; logic_flags(s, v, size); break;
        case 2: v = do_sub(s, v, imm, size, 0, 1); break;
        case 3: v = do_add(s, v, imm, size, 0, 1); break;
        case 6: do_sub(s, v, imm, size, 0, 0); return 1;
        }
        ea_write(s, b, &e, v, size);
        return 1;
    }
    raise(s, CPU32_VEC_ILLEGAL);
    return 1;
}

static void movem(cpu32_state *s, bus_t *b, uint16_t op)
{
    int size = (op & 0x40) ? 4 : 2;
    int to_regs = (op & 0x0400) != 0;
    int mode = (op >> 3) & 7, reg = op & 7;
    uint16_t list = fetch16(s, b);
    if(to_regs) {
        if(!ea_ok(mode, reg, M_CTRL | (1 << 3))) {
            raise(s, CPU32_VEC_ILLEGAL);
        }
        uint32_t a = mode == 3 ? s->a[reg] : control_address(s, b, mode, reg);
        int fc = (mode == 7 && (reg == 2 || reg == 3)) ? prog_fc(s) : data_fc(s);
        for(int i = 0; i < 16; i++) {
            if(list & (1 << i)) {
                uint32_t v = (uint32_t)sext(rd(s, b, a, size, fc), size);
                a += (uint32_t)size;
                if(i < 8) {
                    s->d[i] = v;
                } else {
                    s->a[i - 8] = v;
                }
            }
        }
        if(mode == 3) {
            /* the CPU32 keeps the loaded value plus the operand length when An is in the list */
            if(list & (1 << (8 + reg))) {
                s->a[reg] += (uint32_t)size;
            } else {
                s->a[reg] = a;
            }
        }
        return;
    }
    if(mode == 4) {
        uint32_t a = s->a[reg];
        uint32_t written_an = s->a[reg] - (uint32_t)size;
        for(int i = 0; i < 16; i++) {           /* bit 0 = A7 ... bit 15 = D0 */
            if(list & (1 << i)) {
                a -= (uint32_t)size;
                int r = 15 - i;
                uint32_t v = r < 8 ? s->d[r] : (r - 8 == reg ? written_an : s->a[r - 8]);
                wrd(s, b, a, v, size);
            }
        }
        s->a[reg] = a;
        return;
    }
    if(!ea_ok(mode, reg, M_CALT)) {
        raise(s, CPU32_VEC_ILLEGAL);
    }
    uint32_t a = control_address(s, b, mode, reg);
    for(int i = 0; i < 16; i++) {
        if(list & (1 << i)) {
            wrd(s, b, a, i < 8 ? s->d[i] : s->a[i - 8], size);
            a += (uint32_t)size;
        }
    }
}

static int movec(cpu32_state *s, bus_t *b, uint16_t op)
{
    privilege(s);
    uint16_t ext = fetch16(s, b);
    int r = (ext >> 12) & 7;
    uint32_t *gen = (ext & 0x8000) ? &s->a[r] : &s->d[r];
    uint32_t *ctl;
    if(s->coldfire) {
        switch(ext & 0x0FFF) {
        case 0x002: ctl = &s->cacr; break;
        case 0x004: ctl = &s->acr0; break;
        case 0x005: ctl = &s->acr1; break;
        case 0x801: ctl = &s->vbr; break;
        case 0xC04: ctl = &s->rambar; break;
        case 0xC0F: ctl = &s->mbar; break;
        default: raise(s, CPU32_VEC_ILLEGAL); return 0;
        }
        *ctl = ctl == &s->vbr ? *gen & 0xFFF00000u : *gen;
        if(b->control) {
            b->control(b->ctx, ext & 0x0FFF, *ctl);
        }
        return 0;
    }
    switch(ext & 0x0FFF) {
    case 0x000: ctl = &s->sfc; break;
    case 0x001: ctl = &s->dfc; break;
    case 0x800: ctl = &s->osp; break;          /* USP (in supervisor mode the inactive stack pointer) */
    case 0x801: ctl = &s->vbr; break;
    default: raise(s, CPU32_VEC_ILLEGAL); return 0;
    }
    if(op & 1) {
        uint32_t v = *gen;
        *ctl = (ctl == &s->sfc || ctl == &s->dfc) ? (v & 7) : v;
    } else {
        *gen = *ctl;
    }
    return 1;
}

static int group4(cpu32_state *s, bus_t *b, uint16_t op)
{
    int mode = (op >> 3) & 7, reg = op & 7;
    if((op & 0xFFF8) == 0x49C0) {                   /* EXTB.L */
        s->d[reg] = (uint32_t)(int32_t)(int8_t)s->d[reg];
        logic_flags(s, s->d[reg], 4);
        return 1;
    }
    if(op & 0x0100) {
        int r = (op >> 9) & 7;
        if((op & 0x01C0) == 0x01C0) {               /* LEA */
            s->a[r] = control_address(s, b, mode, reg);
            return 1;
        }
        if((op & 0x01C0) == 0x0180 || (op & 0x01C0) == 0x0100) {   /* CHK.W / CHK.L */
            int size = (op & 0x0080) ? 2 : 4;
            uint32_t bound = read_ea(s, b, mode, reg, size, M_DATA);
            int32_t v = sext(s->d[r], size), u = sext(bound, size);
            if(v < 0) {
                flags(s, N, N);
                raise(s, CPU32_VEC_CHK);
            }
            if(v > u) {
                flags(s, N, 0);
                raise(s, CPU32_VEC_CHK);
            }
            return 1;
        }
        raise(s, CPU32_VEC_ILLEGAL);
    }
    switch((op >> 8) & 0xF) {
    case 0x0: case 0x2: case 0x4: case 0x6: {
        int ss = (op >> 6) & 3;
        int sub = (op >> 9) & 3;                    /* 0 NEGX, 1 CLR, 2 NEG, 3 NOT */
        if(ss == 3) {
            switch(sub) {
            case 0: {                               /* MOVE from SR */
                if(!ea_ok(mode, reg, M_DALT)) {
                    raise(s, CPU32_VEC_ILLEGAL);
                }
                privilege(s);
                ea_t e = get_ea(s, b, mode, reg, 2, M_DALT);
                ea_write(s, b, &e, s->sr, 2);
                return 1;
            }
            case 1: {                               /* MOVE from CCR */
                ea_t e = get_ea(s, b, mode, reg, 2, M_DALT);
                ea_write(s, b, &e, s->sr & 0x1F, 2);
                return 1;
            }
            case 2:                                 /* MOVE to CCR */
                set_ccr(s, read_ea(s, b, mode, reg, 2, M_DATA));
                return 0;
            default: {                              /* MOVE to SR */
                if(!ea_ok(mode, reg, M_DATA)) {
                    raise(s, CPU32_VEC_ILLEGAL);
                }
                privilege(s);
                uint32_t v = read_ea(s, b, mode, reg, 2, M_DATA);
                cpu32_set_sr(s, (uint16_t)v);
                return 0;
            }
            }
        }
        int size = size_of(ss);
        ea_t e = get_ea(s, b, mode, reg, size, M_DALT);
        if(sub == 1) {
            ea_write(s, b, &e, 0, size);
            flags(s, N | Z | V | C, Z);
            return 1;
        }
        uint32_t v = ea_read(s, b, &e, size);
        if(sub == 0) {
            v = do_sub(s, 0, v, size, 1, 1);
        } else if(sub == 2) {
            v = do_sub(s, 0, v, size, 0, 1);
        } else {
            v = ~v;
            logic_flags(s, v, size);
        }
        ea_write(s, b, &e, v, size);
        return 1;
    }
    case 0x8: {
        int ss = (op >> 6) & 3;
        if(ss == 0) {
            if(mode == 1) {                         /* LINK.L */
                int32_t d = (int32_t)fetch32(s, b);
                push32(s, b, s->a[reg]);
                s->a[reg] = s->a[7];
                s->a[7] += (uint32_t)d;
                return 1;
            }
            ea_t e = get_ea(s, b, mode, reg, 1, M_DALT);    /* NBCD */
            uint32_t v = ea_read(s, b, &e, 1);
            ea_write(s, b, &e, bcd_sub(s, 0, v), 1);
            return 1;
        }
        if(ss == 1) {
            if(mode == 0) {                         /* SWAP */
                uint32_t v = s->d[reg];
                s->d[reg] = v << 16 | v >> 16;
                logic_flags(s, s->d[reg], 4);
                return 1;
            }
            if(mode == 1) {                         /* BKPT: no breakpoint acknowledge: illegal instruction */
                raise(s, CPU32_VEC_ILLEGAL);
            }
            push32(s, b, control_address(s, b, mode, reg));   /* PEA */
            return 1;
        }
        if(mode == 0) {                             /* EXT.W / EXT.L */
            if(ss == 2) {
                set_dreg(s, reg, (uint32_t)(int32_t)(int8_t)s->d[reg], 2);
                logic_flags(s, s->d[reg], 2);
            } else {
                s->d[reg] = (uint32_t)(int32_t)(int16_t)s->d[reg];
                logic_flags(s, s->d[reg], 4);
            }
            return 1;
        }
        movem(s, b, op);
        return 1;
    }
    case 0xA: {
        int ss = (op >> 6) & 3;
        if(op == 0x4AFC) {
            raise(s, CPU32_VEC_ILLEGAL);
        }
        if(op == 0x4AFA) {                          /* BGND: background mode is not enabled */
            raise(s, CPU32_VEC_ILLEGAL);
        }
        if(ss == 3) {                               /* TAS */
            ea_t e = get_ea(s, b, mode, reg, 1, M_DALT);
            uint32_t v = ea_read(s, b, &e, 1);
            logic_flags(s, v, 1);
            ea_write(s, b, &e, v | 0x80, 1);
            return 1;
        }
        int size = size_of(ss);
        uint32_t v = read_ea(s, b, mode, reg, size, size == 1 ? M_DATA : M_ALL);   /* TST */
        logic_flags(s, v, size);
        return 1;
    }
    case 0xC: {
        int ss = (op >> 6) & 3;
        if(ss == 0) {
            mul_long(s, b, op);
            return 1;
        }
        if(ss == 1) {
            div_long(s, b, op);
            return 1;
        }
        movem(s, b, op);
        return 1;
    }
    case 0xE: {
        if((op & 0x00C0) == 0x0080) {               /* JSR */
            uint32_t t = control_address(s, b, mode, reg);
            push32(s, b, s->pc);
            s->pc = t;
            return 0;
        }
        if((op & 0x00C0) == 0x00C0) {               /* JMP */
            s->pc = control_address(s, b, mode, reg);
            return 0;
        }
        if((op & 0x00F0) == 0x0040) {               /* TRAP #n */
            raise(s, CPU32_VEC_TRAP + (op & 15));
        }
        switch(op & 0x00F8) {
        case 0x50: {                                /* LINK.W */
            int32_t d = (int16_t)fetch16(s, b);
            push32(s, b, s->a[reg]);
            s->a[reg] = s->a[7];
            s->a[7] += (uint32_t)d;
            return 1;
        }
        case 0x58: {                                /* UNLK */
            s->a[7] = s->a[reg];
            uint32_t v = pop32(s, b);
            s->a[reg] = v;
            return 1;
        }
        case 0x60:                                  /* MOVE An,USP */
            privilege(s);
            s->osp = s->a[reg];
            return 1;
        case 0x68:                                  /* MOVE USP,An */
            privilege(s);
            s->a[reg] = s->osp;
            return 1;
        }
        switch(op) {
        case 0x4E70:                                /* RESET */
            privilege(s);
            if(b->reset_out) {
                b->reset_out(b->ctx);
            }
            return 1;
        case 0x4E71:
            return 1;
        case 0x4E72: {                              /* STOP */
            privilege(s);
            uint16_t v = fetch16(s, b);
            cpu32_set_sr(s, v);
            s->state = CPU32_STOPPED;
            return 0;
        }
        case 0x4E73: {                              /* RTE */
            privilege(s);
            uint32_t sp = s->a[7];
            if(s->coldfire) {
                uint32_t w = rdd(s, b, sp, 4);
                uint32_t to = rdd(s, b, sp + 4, 4);
                if((w >> 28) < 4 || (w >> 28) > 7) {
                    raise(s, CPU32_VEC_FORMAT);
                }
                s->a[7] = sp + 8 + (w >> 28) - 4;
                cpu32_set_sr(s, (uint16_t)w);
                s->pc = to;
                return 0;
            }
            uint16_t sr = (uint16_t)rdd(s, b, sp, 2);
            uint32_t pc = rdd(s, b, sp + 2, 4);
            uint16_t fv = (uint16_t)rdd(s, b, sp + 6, 2);
            int len;
            switch(fv >> 12) {
            case 0: len = 8; break;
            case 2: len = 12; break;
            case 0xC: len = 24; break;
            default: raise(s, CPU32_VEC_FORMAT); return 0;
            }
            s->a[7] = sp + (uint32_t)len;
            cpu32_set_sr(s, sr);
            s->pc = pc;
            return 0;
        }
        case 0x4E74: {                              /* RTD */
            int32_t d = (int16_t)fetch16(s, b);
            s->pc = pop32(s, b);
            s->a[7] += (uint32_t)d;
            return 0;
        }
        case 0x4E75:                                /* RTS */
            s->pc = pop32(s, b);
            return 0;
        case 0x4E76:                                /* TRAPV */
            if(s->sr & V) {
                raise(s, CPU32_VEC_TRAPCC);
            }
            return 1;
        case 0x4E77: {                              /* RTR */
            uint32_t ccr = pop16(s, b);
            set_ccr(s, ccr);
            s->pc = pop32(s, b);
            return 0;
        }
        case 0x4E7A: case 0x4E7B:
            return movec(s, b, op);
        }
        raise(s, CPU32_VEC_ILLEGAL);
        return 1;
    }
    }
    raise(s, CPU32_VEC_ILLEGAL);
    return 1;
}

static int group5(cpu32_state *s, bus_t *b, uint16_t op)
{
    int mode = (op >> 3) & 7, reg = op & 7;
    int ss = (op >> 6) & 3;
    if(ss == 3) {
        int cc = (op >> 8) & 15;
        if(mode == 1) {                             /* DBcc */
            int16_t d = (int16_t)fetch16(s, b);
            if(cond(s, cc)) {
                return 1;
            }
            uint16_t w = (uint16_t)(s->d[reg] - 1);
            set_dreg(s, reg, w, 2);
            if(w != 0xFFFF) {
                s->pc = s->ppc + 2 + (uint32_t)(int32_t)d;
                return 0;
            }
            return 1;
        }
        if(mode == 7 && reg >= 2) {                 /* TRAPcc */
            if(reg == 2) {
                fetch16(s, b);
            } else if(reg == 3) {
                fetch32(s, b);
            } else if(reg != 4) {
                raise(s, CPU32_VEC_ILLEGAL);
            }
            if(cond(s, cc)) {
                raise(s, CPU32_VEC_TRAPCC);
            }
            return 1;
        }
        ea_t e = get_ea(s, b, mode, reg, 1, M_DALT);  /* Scc */
        ea_write(s, b, &e, cond(s, cc) ? 0xFF : 0x00, 1);
        return 1;
    }
    int size = size_of(ss);
    uint32_t q = (op >> 9) & 7;
    if(q == 0) {
        q = 8;
    }
    if(mode == 1) {
        if(size == 1) {
            raise(s, CPU32_VEC_ILLEGAL);
        }
        s->a[reg] = (op & 0x0100) ? s->a[reg] - q : s->a[reg] + q;
        return 1;
    }
    ea_t e = get_ea(s, b, mode, reg, size, M_DALT);
    uint32_t v = ea_read(s, b, &e, size);
    v = (op & 0x0100) ? do_sub(s, v, q, size, 0, 1) : do_add(s, v, q, size, 0, 1);
    ea_write(s, b, &e, v, size);
    return 1;
}

static int group6(cpu32_state *s, bus_t *b, uint16_t op)
{
    int cc = (op >> 8) & 15;
    uint32_t base = s->pc;
    int32_t d = (int8_t)(op & 0xFF);
    if(d == 0) {
        d = (int16_t)fetch16(s, b);
    } else if(d == -1) {
        d = (int32_t)fetch32(s, b);
    }
    if(cc == 1) {                                   /* BSR */
        push32(s, b, s->pc);
        s->pc = base + (uint32_t)d;
        return 0;
    }
    if(cond(s, cc)) {
        s->pc = base + (uint32_t)d;
        return 0;
    }
    return 1;
}

/* OR/AND/SUB/ADD/CMP/EOR with a data register; group 8, 9, B, C, D */
static int arith(cpu32_state *s, bus_t *b, uint16_t op)
{
    int line = op >> 12;
    int r = (op >> 9) & 7, opm = (op >> 6) & 7, mode = (op >> 3) & 7, reg = op & 7;
    if(opm == 3 || opm == 7) {
        if(line == 0x9 || line == 0xD || line == 0xB) {   /* SUBA / ADDA / CMPA */
            int size = opm == 3 ? 2 : 4;
            uint32_t v = (uint32_t)sext(read_ea(s, b, mode, reg, size, M_ALL), size);
            if(line == 0x9) {
                s->a[r] -= v;
            } else if(line == 0xD) {
                s->a[r] += v;
            } else {
                do_sub(s, s->a[r], v, 4, 0, 0);
            }
            return 1;
        }
        if(line == 0x8) {                           /* DIVU.W / DIVS.W */
            div_word(s, b, op, opm == 7);
            return 1;
        }
        /* MULU.W / MULS.W */
        uint32_t v = read_ea(s, b, mode, reg, 2, M_DATA);
        uint32_t res = opm == 7 ? (uint32_t)((int32_t)(int16_t)v * (int32_t)(int16_t)s->d[r])
                                : (v & 0xFFFF) * (s->d[r] & 0xFFFF);
        s->d[r] = res;
        logic_flags(s, res, 4);
        return 1;
    }
    int size = size_of(opm & 3);
    int to_ea = (opm & 4) != 0;
    if(to_ea && (mode == 0 || mode == 1)) {
        if(line == 0xB) {
            if(mode == 1) {                         /* CMPM (Ay)+,(Ax)+ */
                ea_t src = resolve(s, b, 3, reg, size);
                uint32_t sv = ea_read(s, b, &src, size);
                ea_t dst = resolve(s, b, 3, r, size);
                uint32_t dv = ea_read(s, b, &dst, size);
                do_sub(s, dv, sv, size, 0, 0);
                return 1;
            }
            /* EOR Dn,Dm */
            uint32_t v = (s->d[reg] ^ s->d[r]) & mask_of(size);
            set_dreg(s, reg, v, size);
            logic_flags(s, v, size);
            return 1;
        }
        if(line == 0x9 || line == 0xD) {            /* SUBX / ADDX */
            uint32_t sv, dv;
            ea_t dst;
            if(mode == 1) {
                ea_t src = resolve(s, b, 4, reg, size);
                sv = ea_read(s, b, &src, size);
                dst = resolve(s, b, 4, r, size);
                dv = ea_read(s, b, &dst, size);
            } else {
                sv = s->d[reg];
                dst.kind = EA_DREG;
                dst.reg = r;
                dv = s->d[r];
            }
            uint32_t v = line == 0x9 ? do_sub(s, dv, sv, size, 1, 1) : do_add(s, dv, sv, size, 1, 1);
            ea_write(s, b, &dst, v, size);
            return 1;
        }
        if(line == 0xC && opm >= 5) {               /* EXG */
            if(opm == 5 && mode == 0) {
                uint32_t t = s->d[r]; s->d[r] = s->d[reg]; s->d[reg] = t;
            } else if(opm == 5 && mode == 1) {
                uint32_t t = s->a[r]; s->a[r] = s->a[reg]; s->a[reg] = t;
            } else if(opm == 6 && mode == 1) {
                uint32_t t = s->d[r]; s->d[r] = s->a[reg]; s->a[reg] = t;
            } else {
                raise(s, CPU32_VEC_ILLEGAL);
            }
            return 1;
        }
        if(opm == 4) {                              /* SBCD / ABCD */
            if(line != 0x8 && line != 0xC) {
                raise(s, CPU32_VEC_ILLEGAL);
            }
            uint32_t sv, dv;
            ea_t dst;
            if(mode == 1) {
                ea_t src = resolve(s, b, 4, reg, 1);
                sv = ea_read(s, b, &src, 1);
                dst = resolve(s, b, 4, r, 1);
                dv = ea_read(s, b, &dst, 1);
            } else {
                sv = s->d[reg] & 0xFF;
                dst.kind = EA_DREG;
                dst.reg = r;
                dv = s->d[r] & 0xFF;
            }
            uint32_t v = line == 0x8 ? bcd_sub(s, dv, sv) : bcd_add(s, dv, sv);
            ea_write(s, b, &dst, v, 1);
            return 1;
        }
        raise(s, CPU32_VEC_ILLEGAL);                /* PACK/UNPK: not on the CPU32 */
    }
    if(!to_ea) {
        int allowed = (line == 0x8 || line == 0xC) ? M_DATA : (size == 1 ? M_DATA : M_ALL);
        uint32_t v = read_ea(s, b, mode, reg, size, allowed);
        uint32_t d = s->d[r];
        switch(line) {
        case 0x8: d |= v; logic_flags(s, d, size); break;
        case 0xC: d &= v; logic_flags(s, d, size); break;
        case 0x9: d = do_sub(s, d, v, size, 0, 1); break;
        case 0xD: d = do_add(s, d, v, size, 0, 1); break;
        case 0xB: do_sub(s, d, v, size, 0, 0); return 1;
        }
        set_dreg(s, r, d, size);
        return 1;
    }
    ea_t e = get_ea(s, b, mode, reg, size, line == 0xB ? M_DALT : M_MALT);
    uint32_t v = ea_read(s, b, &e, size);
    uint32_t d = s->d[r];
    switch(line) {
    case 0x8: v |= d; logic_flags(s, v, size); break;
    case 0xC: v &= d; logic_flags(s, v, size); break;
    case 0xB: v ^= d; logic_flags(s, v, size); break;
    case 0x9: v = do_sub(s, v, d, size, 0, 1); break;
    case 0xD: v = do_add(s, v, d, size, 0, 1); break;
    }
    ea_write(s, b, &e, v, size);
    return 1;
}

static int groupE(cpu32_state *s, bus_t *b, uint16_t op)
{
    int ss = (op >> 6) & 3;
    int left = (op & 0x0100) != 0;
    if(ss == 3) {
        if(op & 0x0800) {
            raise(s, CPU32_VEC_ILLEGAL);            /* bit field instructions: not on the CPU32 */
        }
        int kind = (op >> 9) & 3;
        ea_t e = get_ea(s, b, (op >> 3) & 7, op & 7, 2, M_MALT);
        uint32_t v = ea_read(s, b, &e, 2);
        ea_write(s, b, &e, shift(s, v, 2, kind, left, 1), 2);
        return 1;
    }
    int size = size_of(ss);
    int r = op & 7;
    int kind = (op >> 3) & 3;
    int count = (op >> 9) & 7;
    if(op & 0x20) {
        count = (int)(s->d[count] & 63);
    } else if(count == 0) {
        count = 8;
    }
    set_dreg(s, r, shift(s, s->d[r], size, kind, left, count), size);
    return 1;
}

/* ---------------------------------------------------------------- ColdFire */

/* The multiply-accumulate unit. MACSR: OMC 80, S/U 40, F/I 20, R/T 10, N 8, Z 4, V 2. */
static void mac_flags(cpu32_state *s)
{
    s->macsr = (s->macsr & ~0x0Cu) | (s->acc & 0x80000000u ? 8 : 0) | (s->acc ? 0 : 4);
}

static uint32_t any_reg(cpu32_state *s, int r)
{
    return r < 8 ? s->d[r] : s->a[r - 8];
}

static void set_any(cpu32_state *s, int r, uint32_t v)
{
    if(r < 8) {
        s->d[r] = v;
    } else {
        s->a[r - 8] = v;
    }
}

static int mac(cpu32_state *s, bus_t *b, uint16_t op)
{
    int mode = (op >> 3) & 7, reg = op & 7;
    if(op & 0x0100) {                               /* moves from and to ACC, MACSR, MASK */
        int which = (op >> 9) & 7;
        uint32_t *r = which == 0 ? &s->acc : which == 4 ? &s->macsr : which == 6 ? &s->mask : NULL;
        if(op == 0xA9C0) {
            set_ccr(s, s->macsr & 0x0E);
            return 0;
        }
        if(!r || (op & 0x40)) {
            raise(s, CPU32_VEC_LINE_A);
        }
        if(op & 0x80) {
            uint32_t v = *r;
            if(r == &s->acc && (s->macsr & 0x60) == 0x60) {
                v = v >= 0x7FFF8000u && v < 0x80000000u ? 0x7FFF : ((v + 0x8000) >> 16) & 0xFFFF;
            }
            set_any(s, op & 15, v);
            return 1;
        }
        if(mode > 1 && !(mode == 7 && reg == 4)) {
            raise(s, CPU32_VEC_LINE_A);
        }
        uint32_t v = read_ea(s, b, mode, reg, 4, M_ALL);
        if(r == &s->mask) {
            s->mask = v | 0xFFFF0000u;
        } else if(r == &s->macsr) {
            s->macsr = v & 0xFE;
        } else {
            s->acc = v;
            s->macsr &= ~2u;
            mac_flags(s);
        }
        return 1;
    }
    int load = (op & 0x80) != 0;
    if(load ? mode < 2 || mode > 5 : (op & 0x30) != 0) {
        raise(s, CPU32_VEC_LINE_A);
    }
    uint16_t ext = fetch16(s, b);
    int rw = ((op >> 9) & 7) | (op & 0x40 ? 8 : 0);
    int rx = load ? ext >> 12 : rw, ry = load ? ext & 15 : op & 15;
    uint32_t x = any_reg(s, rx), y = any_reg(s, ry), loaded = 0;
    int is_long = (ext & 0x0800) != 0, scale = (ext >> 9) & 3, subtract = (ext & 0x0100) != 0;
    int fraction = (s->macsr & 0x20) != 0, is_unsigned = !fraction && (s->macsr & 0x40);
    if(load) {
        ea_t e = resolve(s, b, mode, reg, 4);
        loaded = rd(s, b, ext & 0x20 ? e.addr & s->mask : e.addr, 4, e.fc);
    }
    if(!is_long) {
        x = ext & 0x80 ? x >> 16 : x & 0xFFFF;
        y = ext & 0x40 ? y >> 16 : y & 0xFFFF;
        if(!is_unsigned) {
            x = (uint32_t)(int32_t)(int16_t)x;
            y = (uint32_t)(int32_t)(int16_t)y;
        }
    }
    int64_t p, sum, low, high;
    int over = 0;
    if(fraction) {
        p = (int64_t)(int32_t)x * (int32_t)y;
        if(is_long) {
            p = (p + ((s->macsr & 0x10) ? 0x40000000 : 0)) >> 31;
        } else {
            p *= 2;
        }
    } else if(is_unsigned) {
        uint64_t u = (uint64_t)x * y;
        u = scale == 1 ? u << 1 : scale == 3 ? u >> 1 : u;
        if(u >> 33) {
            over = 1;
            u = 0x1FFFFFFFFull;
        }
        p = (int64_t)u;
    } else {
        p = (int64_t)(int32_t)x * (int32_t)y;
        p = scale == 1 ? p * 2 : scale == 3 ? p >> 1 : p;
    }
    low = is_unsigned ? 0 : INT32_MIN;
    high = is_unsigned ? 0xFFFFFFFFll : INT32_MAX;
    over |= p < low || p > high;
    sum = is_unsigned ? (int64_t)s->acc : (int64_t)(int32_t)s->acc;
    sum = subtract ? sum - p : sum + p;
    if(sum < low || sum > high || over) {
        s->macsr |= 2;
        if(s->macsr & 0x80) {
            sum = (p < 0) == (subtract != 0) && !(is_unsigned && subtract) ? high : low;
        }
    }
    s->acc = (uint32_t)sum;
    mac_flags(s);
    if(load) {
        set_any(s, rw, loaded);
    }
    return 1;
}

/* is this first word an instruction of ISA_A? */
static int coldfire_legal(uint16_t op)
{
    int mode = (op >> 3) & 7, reg = op & 7, ss = (op >> 6) & 3, opm = (op >> 6) & 7;
    int simple = mode == 0 || (mode >= 2 && mode <= 5);         /* Dn and the modes with at most one extension word */
    int immediate = mode == 7 && reg == 4;
    switch(op >> 12) {
    case 0x0:
        if(op & 0x0100) {
            return mode != 1;
        }
        if(((op >> 9) & 7) == 4) {
            return simple;
        }
        return ((op >> 9) & 7) != 7 && ss == 2 && mode == 0;
    case 0x1: case 0x2: case 0x3: {
        int dm = (op >> 6) & 7, dr = (op >> 9) & 7;
        int one = mode == 5 || (mode == 7 && reg == 2);
        int more = mode == 6 || (mode == 7 && reg != 2);
        int dst_more = dm == 6 || (dm == 7 && dr < 2);
        if((op >> 12) == 1 && mode == 1) {
            return 0;
        }
        return !(one && dst_more) && !(more && (dst_more || dm == 5));
    }
    case 0x4:
        if((op & 0xFFF8) == 0x49C0) {
            return 1;
        }
        if(op & 0x0100) {
            return (op & 0x01C0) == 0x01C0;
        }
        switch((op >> 8) & 0xF) {
        case 0x0: return mode == 0 && ss >= 2;
        case 0x2: return ss != 3 || mode == 0;
        case 0x4: return ss == 2 ? mode == 0 : ss == 3 && (mode == 0 || immediate);
        case 0x6: return ss == 2 ? mode == 0 : ss == 3 && (mode == 0 || immediate);
        case 0x8: return ss == 1 ? mode != 1 : ss == 2 ? mode == 0 : ss == 3 && (mode == 0 || mode == 2 || mode == 5);
        case 0xA: return ss != 3 || op == 0x4AFC;
        case 0xC: return ss < 2 ? simple : ss == 3 && (mode == 2 || mode == 5);
        case 0xE:
            if(ss >= 2) {
                return 1;
            }
            return (op & 0xF0) == 0x40 || (op & 0xF8) == 0x50 || (op & 0xF8) == 0x58 || op == 0x4E71 || op == 0x4E72 || op == 0x4E73
                   || op == 0x4E75 || op == 0x4E7B;
        default: return 0;
        }
    case 0x5: return ss == 2 || (ss == 3 && (mode == 0 || op == 0x51FA || op == 0x51FB || op == 0x51FC));
    case 0x6: return (op & 0xFF) != 0xFF;
    case 0x7: return !(op & 0x0100);
    case 0x8: case 0xC: return opm == 3 || opm == 7 || opm == 2 || (opm == 6 && mode > 1);
    case 0x9: case 0xD: return opm == 7 || opm == 2 || (opm == 6 && mode != 1);
    case 0xB: return opm == 7 || opm == 2 || (opm == 6 && mode != 1);
    case 0xE: return ss == 2 && !(op & 0x10);
    default: return 1;
    }
}

static int coldfire_execute(cpu32_state *s, bus_t *b, uint16_t op, int *done)
{
    *done = 1;
    if(!coldfire_legal(op)) {
        if(op == 0x4ACC) {                          /* PULSE */
            return 1;
        }
        if(op == 0x4AC8) {                          /* HALT: for the debug module; only a reset goes on */
            privilege(s);
            s->state = CPU32_HALTED;
            return 0;
        }
        raise(s, CPU32_VEC_ILLEGAL);
    }
    switch(op >> 12) {
    case 0xA: return mac(s, b, op);
    case 0xF:
        if((op & 0xFF38) == 0xF428) {               /* CPUSHL: the cache is not modelled */
            privilege(s);
            return 1;
        }
        if((op & 0xFFC0) == 0xFBC0) {               /* WDEBUG */
            privilege(s);
            fetch16(s, b);
            read_ea(s, b, (op >> 3) & 7, op & 7, 4, (1 << 2) | (1 << 5));
            return 1;
        }
        if((op & 0xFF00) == 0xFB00) {               /* WDDATA */
            read_ea(s, b, (op >> 3) & 7, op & 7, size_of((op >> 6) & 3), M_MALT);
            return 1;
        }
        raise(s, CPU32_VEC_LINE_F);
        return 0;
    default:
        *done = 0;
        return 1;
    }
}

static int execute(cpu32_state *s, bus_t *b, uint16_t op)
{
    if(s->coldfire) {
        int done;
        int sequential = coldfire_execute(s, b, op, &done);
        if(done) {
            return sequential;
        }
    }
    switch(op >> 12) {
    case 0x0: return group0(s, b, op);
    case 0x1: case 0x2: case 0x3: move_group(s, b, op); return 1;
    case 0x4: return group4(s, b, op);
    case 0x5: return group5(s, b, op);
    case 0x6: return group6(s, b, op);
    case 0x7:
        if(op & 0x0100) {
            raise(s, CPU32_VEC_ILLEGAL);
        }
        s->d[(op >> 9) & 7] = (uint32_t)(int32_t)(int8_t)op;      /* MOVEQ */
        logic_flags(s, s->d[(op >> 9) & 7], 4);
        return 1;
    case 0xA:
        raise(s, CPU32_VEC_LINE_A);
        return 0;
    case 0xE: return groupE(s, b, op);
    case 0xF:
        if((op & 0xFFC0) == 0xF800) {
            if(op == 0xF800) {
                /* LPSTOP #imm: second word $01C0; otherwise the data register form of TBL */
                uint16_t ext = (uint16_t)rd(s, b, s->pc, 2, prog_fc(s));
                if(ext == 0x01C0) {
                    s->pc += 2;
                    privilege(s);
                    uint16_t v = fetch16(s, b);
                    cpu32_set_sr(s, v);
                    s->state = CPU32_LPSTOPPED;
                    return 0;
                }
            }
            tbl(s, b, op);
            return 1;
        }
        raise(s, CPU32_VEC_LINE_F);
        return 0;
    default:
        return arith(s, b, op);
    }
}

/* exceptions whose stacked PC is the faulting instruction rather than the next one */
static int restart_vector(int v)
{
    return v == CPU32_VEC_ILLEGAL || v == CPU32_VEC_PRIVILEGE || v == CPU32_VEC_LINE_A || v == CPU32_VEC_LINE_F
           || v == CPU32_VEC_FORMAT;
}

int cpu32_step(cpu32_state *s, const cpu32_bus *b)
{
    fault_t f;
    void *outer = s->jump;
    s->jump = &f;
    s->last_vector = -1;
    volatile int seq = 1;
    uint16_t sr_before = s->sr;
    int trace = (s->sr & CPU32_SR_T1) != 0;
    int trace_flow = !s->coldfire && (s->sr & CPU32_SR_T0) != 0;
    if(setjmp(f.jb) == 0) {
        s->ppc = s->pc;
        if(s->pc & 1) {
            address_error(s, s->pc, 2, prog_fc(s), 1);
        }
        uint16_t op = fetch16(s, b);
        s->ir = op;
        seq = execute(s, b, op);
        s->instructions++;
        if(s->sr != sr_before) {
            seq = 0;
        }
        if((trace || (trace_flow && !seq)) && s->state == CPU32_RUNNING) {
            exception(s, b, CPU32_VEC_TRACE, 2, s->pc, s->ppc, NULL);
            seq = 0;
        }
    } else {
        /* an exception from the instruction */
        int vector = f.vector;
        fault_t g = f;
        s->jump = &f;
        seq = 0;
        if(setjmp(f.jb) == 0) {
            s->instructions++;
            if(vector == CPU32_VEC_ADDRESS_ERROR || vector == CPU32_VEC_BUS_ERROR) {
                exception(s, b, vector, 0xC, s->ppc, s->ppc, &g);
            } else if(s->coldfire) {
                exception(s, b, vector, 0, restart_vector(vector) || vector == CPU32_VEC_ZERO_DIVIDE ? s->ppc : s->pc, 0, NULL);
            } else if(vector == CPU32_VEC_CHK || vector == CPU32_VEC_TRAPCC || vector == CPU32_VEC_ZERO_DIVIDE) {
                exception(s, b, vector, 2, s->pc, s->ppc, NULL);
            } else {
                exception(s, b, vector, 0, restart_vector(vector) ? s->ppc : s->pc, 0, NULL);
            }
            if(trace && !s->coldfire && !restart_vector(vector) && vector >= CPU32_VEC_TRAP && vector < CPU32_VEC_TRAP + 16) {
                /* TRAP #n with trace on: the trace exception follows (CPU32RM 6.3.x) */
                exception(s, b, CPU32_VEC_TRACE, 2, s->pc, s->ppc, NULL);
            }
        } else {
            s->state = CPU32_HALTED;                /* a fault while stacking */
        }
    }
    s->jump = outer;
    return seq;
}

/* ---------------------------------------------------------------- instruction length */

typedef struct lenctx {
    uint16_t (*read16)(void *ctx, uint32_t address);
    void *ctx;
    uint32_t pc;
    int len;                    /* bytes so far */
} lenctx;

static uint16_t len_word(lenctx *l, int at)
{
    return l->read16(l->ctx, l->pc + (uint32_t)at);
}

/* extension bytes of an effective address whose first extension word is at l->len */
static int ea_len(lenctx *l, int mode, int reg, int size)
{
    switch(mode) {
    case 0: case 1: case 2: case 3: case 4: return 0;
    case 5: return 2;
    case 6: goto indexed;
    }
    switch(reg) {
    case 0: return 2;
    case 1: return 4;
    case 2: return 2;
    case 3: goto indexed;
    case 4: return size == 4 ? 4 : 2;
    default: return 0;
    }
indexed: {
        uint16_t ext = len_word(l, l->len);
        if(!(ext & 0x0100)) {
            return 2;
        }
        int bd = (ext >> 4) & 3;
        return 2 + (bd == 2 ? 2 : bd == 3 ? 4 : 0);
    }
}

static int add_ea(lenctx *l, int mode, int reg, int size)
{
    l->len += ea_len(l, mode, reg, size);
    return l->len;
}

int cpu32_length(uint16_t (*read16)(void *ctx, uint32_t address), void *ctx, uint32_t pc)
{
    lenctx l = { read16, ctx, pc, 2 };
    uint16_t op = len_word(&l, 0);
    int mode = (op >> 3) & 7, reg = op & 7;
    int ss = (op >> 6) & 3;
    int size = size_of(ss);
    switch(op >> 12) {
    case 0x0:
        if(op & 0x0100) {
            return mode == 1 ? 4 : add_ea(&l, mode, reg, 1);
        }
        switch((op >> 9) & 7) {
        case 4: l.len = 4; return add_ea(&l, mode, reg, 1);
        case 7: l.len = 4; return add_ea(&l, mode, reg, size ? size : 4);
        }
        if(ss == 3) {
            l.len = 4;
            return add_ea(&l, mode, reg, 4);
        }
        if((op & 0x3F) == 0x3C) {
            return 4;
        }
        l.len += size == 4 ? 4 : 2;
        return add_ea(&l, mode, reg, size);
    case 0x1: case 0x2: case 0x3: {
        int msize = (op >> 12) == 1 ? 1 : (op >> 12) == 3 ? 2 : 4;
        add_ea(&l, mode, reg, msize);
        return add_ea(&l, (op >> 6) & 7, (op >> 9) & 7, msize);
    }
    case 0x4:
        if((op & 0xFFF8) == 0x49C0) {
            return 2;
        }
        if(op & 0x0100) {
            return add_ea(&l, mode, reg, (op & 0x01C0) == 0x0100 ? 4 : 2);
        }
        switch((op >> 8) & 0xF) {
        case 0x8:
            if(ss == 0 && mode == 1) {
                return 6;                                   /* LINK.L */
            }
            if(ss >= 2 && mode != 0) {
                l.len = 4;                                  /* MOVEM */
                return add_ea(&l, mode, reg, 2);
            }
            return mode <= 1 ? 2 : add_ea(&l, mode, reg, 1);
        case 0xC:
            l.len = 4;
            return add_ea(&l, mode, reg, ss <= 1 ? 4 : 2);
        case 0xE:
            if(ss >= 2) {
                return add_ea(&l, mode, reg, 4);            /* JSR / JMP */
            }
            switch(op) {
            case 0x4E72: case 0x4E74: case 0x4E7A: case 0x4E7B: return 4;
            }
            return (op & 0xFFF8) == 0x4E50 ? 4 : 2;         /* LINK.W */
        }
        return add_ea(&l, mode, reg, ss == 3 ? 2 : size);
    case 0x5:
        if(ss == 3) {
            if(mode == 1) {
                return 4;                                   /* DBcc */
            }
            if(mode == 7 && reg >= 2 && reg <= 4) {
                return reg == 2 ? 4 : reg == 3 ? 6 : 2;     /* TRAPcc */
            }
            return add_ea(&l, mode, reg, 1);
        }
        return add_ea(&l, mode, reg, size);
    case 0x6:
        return (op & 0xFF) == 0 ? 4 : (op & 0xFF) == 0xFF ? 6 : 2;
    case 0x7:
        return 2;
    case 0xA:                                               /* ColdFire's MAC */
        if(op & 0x0100) {
            return (op & 0xBF) == 0x3C ? 6 : 2;
        }
        l.len = 4;
        return (op & 0x80) ? add_ea(&l, mode, reg, 4) : 4;
    case 0xE:
        return ss == 3 ? add_ea(&l, mode, reg, 2) : 2;
    case 0xF:
        if((op & 0xFFC0) == 0xF800) {
            if(op == 0xF800 && len_word(&l, 2) == 0x01C0) {
                return 6;                                   /* LPSTOP */
            }
            l.len = 4;
            return (len_word(&l, 2) & 0x0100) ? add_ea(&l, mode, reg, 4) : 4;
        }
        return 2;
    default: {                                              /* 8, 9, B, C, D */
        int opm = (op >> 6) & 7;
        if(opm == 3 || opm == 7) {
            int line = op >> 12;
            int osize = (line == 0x9 || line == 0xD || line == 0xB) && opm == 7 ? 4 : 2;
            return add_ea(&l, mode, reg, osize);
        }
        if((opm & 4) && mode <= 1) {
            return 2;                                       /* ABCD/SBCD/ADDX/SUBX/CMPM/EXG */
        }
        return add_ea(&l, mode, reg, size);
    }
    }
}
