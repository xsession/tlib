/*
 * PIC18 instructions. Reference: DS39631 (PIC18F4520), sections 5, 24.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <string.h>
#include "pic18_core.h"

#ifndef CORE_EV_SLEEP
#define CORE_EV_SLEEP   0x01u
#define CORE_EV_INHIBIT 0x02u
#define CORE_EV_UNDEF   0x04u
#endif

/* option keys: below 0x10000 they set the map of that data address */
#define OPTION_ACCESS_SPLIT 0x10000
#define OPTION_EXTENDED     0x10001

#define PC_MASK 0x1FFFFEu
#define NOWHERE 0x10000u        /* an indirect access to a register that is itself indirect */

#define Z18(v) (((v) & 0xFF) ? 0 : PIC18_Z)
#define ZN(v)  (Z18(v) | (((v) & 0x80) ? PIC18_N : 0))

void core_init(pic18_state *s, const char *model)
{
    memset(s, 0, sizeof(*s));
    s->access_split = 0x80;
    for(int i = 0; i < 0x1000; i++) {
        s->map[i] = i;
    }
}

void core_reset(pic18_state *s)
{
    s->pc = 0;
    s->status = 0;
    s->bsr = 0;
    s->pclath = s->pclatu = 0;
    s->tblptr = s->tablat = 0;
    s->fsr[0] &= 0xFF;
    s->fsr[1] &= 0xFF;
    s->fsr[2] &= 0xFF;
    s->stkptr = 0;
}

static void push(pic18_state *s, uint32_t value)
{
    uint32_t depth = s->stkptr & 0x1F;
    if(depth == 31) {
        s->stkptr |= 0x80;
        s->events |= PIC18_EV_STKOVF;
        return;
    }
    depth++;
    s->stack[depth] = value;
    s->stkptr = (s->stkptr & 0xC0) | depth;
    if(depth == 31) {
        s->stkptr |= 0x80;
        s->events |= PIC18_EV_STKOVF;
    }
}

static uint32_t top(pic18_state *s)
{
    uint32_t depth = s->stkptr & 0x1F;
    return depth ? s->stack[depth] : 0;
}

static uint32_t pop(pic18_state *s)
{
    uint32_t value = top(s);
    if((s->stkptr & 0x1F) == 0) {
        s->stkptr |= 0x40;
        s->events |= PIC18_EV_STKUNF;
        return 0;
    }
    s->stkptr--;
    return value;
}

/* the data address an instruction reaches; pointers are modified here, once per instruction */
static uint32_t resolve(pic18_state *s, uint32_t a)
{
    a &= 0xFFF;
    if(a < 0xFDB || a > 0xFEF) {
        return a;
    }
    uint32_t n, kind;
    if(a >= 0xFEB) {
        n = 0;
        kind = a - 0xFEB;
    } else if(a >= 0xFE3 && a <= 0xFE7) {
        n = 1;
        kind = a - 0xFE3;
    } else if(a <= 0xFDF) {
        n = 2;
        kind = a - 0xFDB;
    } else {
        return a;
    }
    uint32_t *f = &s->fsr[n];
    uint32_t to;
    switch(kind) {
    case 0: to = *f + (int8_t)s->w; break;                  /* PLUSW */
    case 1: *f = (*f + 1) & 0xFFF; to = *f; break;          /* PREINC */
    case 2: to = *f; *f = (*f - 1) & 0xFFF; break;          /* POSTDEC */
    case 3: to = *f; *f = (*f + 1) & 0xFFF; break;          /* POSTINC */
    default: to = *f; break;                                /* INDF */
    }
    to &= 0xFFF;
    if((to >= 0xFEB && to <= 0xFEF) || (to >= 0xFE3 && to <= 0xFE7) || (to >= 0xFDB && to <= 0xFDF)) {
        return NOWHERE;
    }
    return to;
}

static uint32_t read8(pic18_state *s, uint32_t a)
{
    if(a >= 0xFD8 && a != NOWHERE) {
        switch(a) {
        case 0xFD8: return s->status;
        case 0xFD9: return s->fsr[2] & 0xFF;
        case 0xFDA: return s->fsr[2] >> 8;
        case 0xFE0: return s->bsr;
        case 0xFE1: return s->fsr[1] & 0xFF;
        case 0xFE2: return s->fsr[1] >> 8;
        case 0xFE8: return s->w;
        case 0xFE9: return s->fsr[0] & 0xFF;
        case 0xFEA: return s->fsr[0] >> 8;
        case 0xFF3: return s->prod & 0xFF;
        case 0xFF4: return s->prod >> 8;
        case 0xFF5: return s->tablat;
        case 0xFF6: return s->tblptr & 0xFF;
        case 0xFF7: return s->tblptr >> 8 & 0xFF;
        case 0xFF8: return s->tblptr >> 16;
        case 0xFF9:
            s->pclath = s->pc >> 8 & 0xFF;
            s->pclatu = s->pc >> 16 & 0x1F;
            return s->pc & 0xFF;
        case 0xFFA: return s->pclath;
        case 0xFFB: return s->pclatu;
        case 0xFFC: return s->stkptr;
        case 0xFFD: return top(s) & 0xFF;
        case 0xFFE: return top(s) >> 8 & 0xFF;
        case 0xFFF: return top(s) >> 16;
        default: break;
        }
    }
    if(a == NOWHERE) {
        return 0;
    }
    uint32_t m = s->map[a];
    if(m & PIC18_MAP_NONE) {
        return 0;
    }
    return m & PIC18_MAP_BUS ? core_bus_read(PIC18_DATA_BASE + (m & 0xFFF)) & 0xFF : s->ram[m & 0xFFF];
}

static void set_byte(uint32_t *r, int shift, uint32_t v)
{
    *r = (*r & ~(0xFFu << shift)) | v << shift;
}

static void write8(pic18_state *s, uint32_t a, uint32_t v)
{
    v &= 0xFF;
    if(a == NOWHERE) {
        return;
    }
    if(a >= 0xFD8) {
        uint32_t depth = s->stkptr & 0x1F;
        switch(a) {
        case 0xFD8:
            if(!s->sets_flags) {
                s->status = v & 0x1F;
            }
            return;
        case 0xFD9: set_byte(&s->fsr[2], 0, v); return;
        case 0xFDA: set_byte(&s->fsr[2], 8, v & 0xF); return;
        case 0xFE0: s->bsr = v & 0xF; return;
        case 0xFE1: set_byte(&s->fsr[1], 0, v); return;
        case 0xFE2: set_byte(&s->fsr[1], 8, v & 0xF); return;
        case 0xFE8: s->w = v; return;
        case 0xFE9: set_byte(&s->fsr[0], 0, v); return;
        case 0xFEA: set_byte(&s->fsr[0], 8, v & 0xF); return;
        case 0xFF3: set_byte(&s->prod, 0, v); return;
        case 0xFF4: set_byte(&s->prod, 8, v); return;
        case 0xFF5: s->tablat = v; return;
        case 0xFF6: set_byte(&s->tblptr, 0, v); return;
        case 0xFF7: set_byte(&s->tblptr, 8, v); return;
        case 0xFF8: set_byte(&s->tblptr, 16, v & 0x3F); return;
        case 0xFF9:
            s->pc = (v | s->pclath << 8 | s->pclatu << 16) & PC_MASK;
            s->cycles = 2;
            return;
        case 0xFFA: s->pclath = v; return;
        case 0xFFB: s->pclatu = v & 0x1F; return;
        case 0xFFC: s->stkptr = (s->stkptr & v & 0xC0) | (v & 0x1F); return;
        case 0xFFD: set_byte(&s->stack[depth], 0, v); return;
        case 0xFFE: set_byte(&s->stack[depth], 8, v); return;
        case 0xFFF: set_byte(&s->stack[depth], 16, v & 0x1F); return;
        default: break;
        }
    }
    uint32_t m = s->map[a];
    if(m & PIC18_MAP_NONE) {
        return;
    }
    if(m & PIC18_MAP_BUS) {
        core_bus_write(PIC18_DATA_BASE + (m & 0xFFF), v);
    } else {
        s->ram[m & 0xFFF] = v;
    }
}

static void flags(pic18_state *s, uint32_t mask, uint32_t value)
{
    s->status = (s->status & ~mask) | value;
}

/* a + b + c with all five flags */
static uint32_t add(pic18_state *s, uint32_t a, uint32_t b, uint32_t c, uint32_t *f)
{
    uint32_t r = a + b + c;
    *f = (r > 0xFF ? PIC18_C : 0) | ((a & 15) + (b & 15) + c > 15 ? PIC18_DC : 0) | ZN(r)
         | ((~(a ^ b) & (a ^ r) & 0x80) ? PIC18_OV : 0);
    return r & 0xFF;
}

static int is_long(pic18_state *s, uint32_t op)
{
    return (op & 0xF000) == 0xC000 || (op & 0xFC00) == 0xEC00 || (s->extended && (op & 0xFF00) == 0xEB00);
}

static void skip(pic18_state *s)
{
    if(is_long(s, core_fetch(s->pc))) {
        s->pc += 4;
        s->cycles = 3;
    } else {
        s->pc += 2;
        s->cycles = 2;
    }
}

static uint32_t operand(pic18_state *s, uint32_t op)
{
    uint32_t f = op & 0xFF;
    if(op & 0x100) {
        return resolve(s, f | s->bsr << 8);
    }
    if(s->extended && f < 0x60) {
        return (s->fsr[2] + f) & 0xFFF;
    }
    return resolve(s, f < s->access_split ? f : 0xF00 | f);
}

static void byte_op(pic18_state *s, uint32_t op)
{
    uint32_t a = operand(s, op);
    uint32_t v = read8(s, a), c = s->status & 1;
    uint32_t r, fl = 0, mask = PIC18_Z | PIC18_N;
    int skips = 0;
    switch(op >> 10) {
    case 0x01: r = add(s, v, 0xFF, 0, &fl); mask = 0x1F; break;                     /* DECF */
    case 0x04: r = v | s->w; fl = ZN(r); break;                                     /* IORWF */
    case 0x05: r = v & s->w; fl = ZN(r); break;                                     /* ANDWF */
    case 0x06: r = v ^ s->w; fl = ZN(r); break;                                     /* XORWF */
    case 0x07: r = v ^ 0xFF; fl = ZN(r); break;                                     /* COMF */
    case 0x08: r = add(s, v, s->w, c, &fl); mask = 0x1F; break;                     /* ADDWFC */
    case 0x09: r = add(s, v, s->w, 0, &fl); mask = 0x1F; break;                     /* ADDWF */
    case 0x0A: r = add(s, v, 1, 0, &fl); mask = 0x1F; break;                        /* INCF */
    case 0x0B: r = v - 1; mask = 0; skips = !(r & 0xFF); break;                     /* DECFSZ */
    case 0x0C: r = v >> 1 | c << 7; fl = ZN(r) | (v & 1); mask |= PIC18_C; break;   /* RRCF */
    case 0x0D: r = v << 1 | c; fl = ZN(r) | v >> 7; mask |= PIC18_C; break;         /* RLCF */
    case 0x0E: r = v << 4 | v >> 4; mask = 0; break;                                /* SWAPF */
    case 0x0F: r = v + 1; mask = 0; skips = !(r & 0xFF); break;                     /* INCFSZ */
    case 0x10: r = v >> 1 | v << 7; fl = ZN(r); break;                              /* RRNCF */
    case 0x11: r = v << 1 | v >> 7; fl = ZN(r); break;                              /* RLNCF */
    case 0x12: r = v + 1; mask = 0; skips = !!(r & 0xFF); break;                    /* INFSNZ */
    case 0x13: r = v - 1; mask = 0; skips = !!(r & 0xFF); break;                    /* DCFSNZ */
    case 0x14: r = v; fl = ZN(r); break;                                            /* MOVF */
    case 0x15: r = add(s, s->w, v ^ 0xFF, c, &fl); mask = 0x1F; break;              /* SUBFWB */
    case 0x16: r = add(s, v, s->w ^ 0xFF, c, &fl); mask = 0x1F; break;              /* SUBWFB */
    default: r = add(s, v, s->w ^ 0xFF, 1, &fl); mask = 0x1F; break;                /* SUBWF */
    }
    s->sets_flags = mask;
    if(op & 0x200) {
        write8(s, a, r);
    } else {
        s->w = r & 0xFF;
    }
    flags(s, mask, fl);
    if(skips) {
        skip(s);
    }
}

/* 0110 xxxa: compares, SETF, CLRF, NEGF, MOVWF */
static void file_op(pic18_state *s, uint32_t op)
{
    uint32_t a = operand(s, op), fl, r;
    switch(op >> 9 & 7) {
    case 0: if(read8(s, a) < s->w) { skip(s); } break;                              /* CPFSLT */
    case 1: if(read8(s, a) == s->w) { skip(s); } break;                             /* CPFSEQ */
    case 2: if(read8(s, a) > s->w) { skip(s); } break;                              /* CPFSGT */
    case 3: if(read8(s, a) == 0) { skip(s); } break;                                /* TSTFSZ */
    case 4: write8(s, a, 0xFF); break;                                              /* SETF */
    case 5:                                                                         /* CLRF */
        s->sets_flags = 1;
        write8(s, a, 0);
        flags(s, PIC18_Z, PIC18_Z);
        break;
    case 6:                                                                         /* NEGF */
        r = add(s, read8(s, a) ^ 0xFF, 0, 1, &fl);
        s->sets_flags = 1;
        write8(s, a, r);
        flags(s, 0x1F, fl);
        break;
    default: write8(s, a, s->w); break;                                             /* MOVWF */
    }
}

static void bit_op(pic18_state *s, uint32_t op)
{
    uint32_t a = operand(s, op), bit = 1u << (op >> 9 & 7), v = read8(s, a);
    switch(op >> 12) {
    case 7: write8(s, a, v ^ bit); break;                                           /* BTG */
    case 8: write8(s, a, v | bit); break;
    case 9: write8(s, a, v & ~bit); break;
    case 10: if(v & bit) { skip(s); } break;                                        /* BTFSS */
    default: if(!(v & bit)) { skip(s); } break;
    }
}

static void fast_restore(pic18_state *s)
{
    s->w = s->ws;
    s->status = s->statuss;
    s->bsr = s->bsrs;
}

static void fast_save(pic18_state *s)
{
    s->ws = s->w;
    s->statuss = s->status;
    s->bsrs = s->bsr;
}

static void control(pic18_state *s, uint32_t op)
{
    switch(op) {
    case 0x00: return;
    case 0x03:                                                                      /* SLEEP */
        s->events |= CORE_EV_SLEEP | PIC18_EV_SLEEP | PIC18_EV_CLRWDT;
        return;
    case 0x04: s->events |= PIC18_EV_CLRWDT; return;
    case 0x05: push(s, s->pc); return;                                              /* PUSH */
    case 0x06: pop(s); return;                                                      /* POP */
    case 0x07: {                                                                    /* DAW */
        uint32_t r = s->w, c = s->status & 1;
        if((r & 15) > 9 || (s->status & PIC18_DC)) {
            r += 6;
        }
        if(c || r > 0x9F) {
            r += 0x60;
            c = 1;
        }
        s->w = r & 0xFF;
        flags(s, PIC18_C, c);
        return;
    }
    case 0x08: case 0x09: case 0x0A: case 0x0B:                                     /* TBLRD */
    case 0x0C: case 0x0D: case 0x0E: case 0x0F: {                                   /* TBLWT */
        if((op & 3) == 3) {
            s->tblptr = (s->tblptr + 1) & 0x3FFFFF;
        }
        if(op & 4) {
            core_bus_write(PIC18_TABLE_WRITE, s->tablat);
        } else {
            s->tablat = core_fetch8(s->tblptr) & 0xFF;
        }
        if((op & 3) == 1) {
            s->tblptr = (s->tblptr + 1) & 0x3FFFFF;
        } else if((op & 3) == 2) {
            s->tblptr = (s->tblptr - 1) & 0x3FFFFF;
        }
        s->cycles = 2;
        return;
    }
    case 0x10: case 0x11:                                                           /* RETFIE */
        s->events |= PIC18_EV_RETFIE;
        /* fall through */
    case 0x12: case 0x13:                                                           /* RETURN */
        s->pc = pop(s) & PC_MASK;
        if(op & 1) {
            fast_restore(s);
        }
        s->cycles = 2;
        return;
    case 0x14:                                                                      /* CALLW */
        if(s->extended) {
            push(s, s->pc);
            s->pc = (s->w | s->pclath << 8 | s->pclatu << 16) & PC_MASK;
            s->cycles = 2;
            return;
        }
        break;
    case 0xFF: s->events |= PIC18_EV_RESET; return;
    default: break;
    }
    s->events |= CORE_EV_UNDEF;
}

static void literal(pic18_state *s, uint32_t op)
{
    uint32_t k = op & 0xFF, fl = 0, mask = PIC18_Z | PIC18_N;
    switch(op >> 8) {
    case 0x8: s->w = add(s, k, s->w ^ 0xFF, 1, &fl); mask = 0x1F; break;            /* SUBLW */
    case 0x9: s->w |= k; fl = ZN(s->w); break;
    case 0xA: s->w ^= k; fl = ZN(s->w); break;
    case 0xB: s->w &= k; fl = ZN(s->w); break;
    case 0xC: s->w = k; s->pc = pop(s) & PC_MASK; s->cycles = 2; return;            /* RETLW */
    case 0xD: s->prod = k * s->w; return;                                           /* MULLW */
    case 0xE: s->w = k; return;                                                     /* MOVLW */
    default: s->w = add(s, k, s->w, 0, &fl); mask = 0x1F; break;                    /* ADDLW */
    }
    flags(s, mask, fl);
}

static void group_e(pic18_state *s, uint32_t op)
{
    uint32_t k = op & 0xFF, second, n;
    if(op < 0xE800) {
        static const uint8_t bits[4] = { PIC18_Z, PIC18_C, PIC18_OV, PIC18_N };
        int set = !!(s->status & bits[op >> 9 & 3]);
        if(set != (int)(op >> 8 & 1)) {
            s->pc = (s->pc + 2 * (int8_t)k) & PC_MASK;                              /* BZ ... BNN */
            s->cycles = 2;
        }
        return;
    }
    switch(op >> 8 & 15) {
    case 0x8: case 0x9:                                                             /* ADDFSR, SUBFSR, ADDULNK, SUBULNK */
        if(!s->extended) {
            break;
        }
        n = k >> 6;
        {
            uint32_t *f = &s->fsr[n == 3 ? 2 : n];
            *f = (op & 0x100 ? *f - (k & 63) : *f + (k & 63)) & 0xFFF;
        }
        if(n == 3) {
            s->pc = pop(s) & PC_MASK;
            s->cycles = 2;
        }
        return;
    case 0xA:                                                                       /* PUSHL */
        if(!s->extended) {
            break;
        }
        write8(s, s->fsr[2], k);
        s->fsr[2] = (s->fsr[2] - 1) & 0xFFF;
        return;
    case 0xB:                                                                       /* MOVSF, MOVSS */
        if(!s->extended) {
            break;
        }
        second = core_fetch(s->pc);
        s->pc += 2;
        s->cycles = 2;
        n = read8(s, (s->fsr[2] + (k & 0x7F)) & 0xFFF);
        write8(s, k & 0x80 ? (s->fsr[2] + (second & 0x7F)) & 0xFFF : resolve(s, second), n);
        return;
    case 0xC: case 0xD:                                                             /* CALL */
        second = core_fetch(s->pc);
        push(s, s->pc + 2);
        if(op & 0x100) {
            fast_save(s);
        }
        s->pc = (k | (second & 0xFFF) << 8) << 1;
        s->cycles = 2;
        return;
    case 0xE:                                                                       /* LFSR */
        second = core_fetch(s->pc);
        s->pc += 2;
        s->cycles = 2;
        n = k >> 4 & 3;
        s->fsr[n == 3 ? 2 : n] = (k & 15) << 8 | (second & 0xFF);
        return;
    default:                                                                        /* GOTO */
        second = core_fetch(s->pc);
        s->pc = (k | (second & 0xFFF) << 8) << 1;
        s->cycles = 2;
        return;
    }
    s->events |= CORE_EV_UNDEF;
}

uint32_t core_execute(pic18_state *s, uint32_t pc, uint32_t *next, uint32_t *cycles)
{
    uint32_t op = core_fetch(pc);
    s->pc = (pc + 2) & PC_MASK;
    s->opcode = op;
    s->cycles = 1;
    s->events = 0;
    s->sets_flags = 0;
    switch(op >> 12) {
    case 0x0:
        if(op < 0x100) {
            control(s, op);
        } else if(op < 0x200) {
            s->bsr = op & 0xF;                                                      /* MOVLB */
        } else if(op < 0x400) {
            s->prod = read8(s, operand(s, op)) * s->w;                              /* MULWF */
        } else if(op < 0x800) {
            byte_op(s, op);
        } else {
            literal(s, op);
        }
        break;
    case 0x1: case 0x2: case 0x3: case 0x4: case 0x5: byte_op(s, op); break;
    case 0x6: file_op(s, op); break;
    case 0x7: case 0x8: case 0x9: case 0xA: case 0xB: bit_op(s, op); break;
    case 0xC: {                                                                     /* MOVFF */
        uint32_t second = core_fetch(s->pc);
        s->pc = (s->pc + 2) & PC_MASK;
        s->cycles = 2;
        uint32_t v = read8(s, resolve(s, op));
        write8(s, resolve(s, second), v);
        break;
    }
    case 0xD:
        if(op & 0x800) {
            push(s, s->pc);                                                         /* RCALL */
        }
        s->pc = (s->pc + 2 * (((op & 0x7FF) ^ 0x400) - 0x400)) & PC_MASK;
        s->cycles = 2;
        break;
    case 0xE: group_e(s, op); break;
    default: break;                                                                 /* NOP: a second word */
    }
    *next = s->pc;
    *cycles = s->cycles;
    return s->events;
}

/* vector: 0x08 or 0x18 */
int core_interrupt(pic18_state *s, int vector, uint32_t level, uint32_t pc, uint32_t *next, uint32_t *cycles)
{
    s->events = 0;
    push(s, pc);
    fast_save(s);
    s->pc = vector;
    *next = vector;
    *cycles = 2;
    return 1;
}

static int in_core(uint32_t a)
{
    return (a >= 0xFD8 && a <= 0xFEF) || a >= 0xFF3;
}

uint32_t core_peek(pic18_state *s, uint32_t a)
{
    if(a == 0x10000) {
        return s->w;
    }
    if(a == 0x10001) {
        return s->tblptr;
    }
    a &= 0xFFF;
    if(in_core(a) ? a == 0xFF9 || (a >= 0xFDB && a <= 0xFDF) || (a >= 0xFE3 && a <= 0xFE7) || (a >= 0xFEB && a <= 0xFEF)
                  : (s->map[a] & PIC18_MAP_BUS) != 0) {
        return a == 0xFF9 ? s->pc & 0xFF : 0;
    }
    return read8(s, a);
}

void core_poke(pic18_state *s, uint32_t a, uint32_t v)
{
    if(a == 0x10000) {
        s->w = v & 0xFF;
        return;
    }
    a &= 0xFFF;
    if(a == 0xFF9 || (!in_core(a) && (s->map[a] & PIC18_MAP_BUS))) {
        return;
    }
    s->sets_flags = 0;
    write8(s, a, v);
}

void core_set_option(pic18_state *s, uint32_t key, uint32_t value)
{
    if(key < 0x1000) {
        s->map[key] = value;
    } else if(key == OPTION_ACCESS_SPLIT) {
        s->access_split = value;
    } else if(key == OPTION_EXTENDED) {
        s->extended = value;
    }
}

int core_length(uint32_t pc, int *ends)
{
    uint32_t op = core_fetch(pc);
    *ends = (op & 0xF000) == 0xD000 || (op & 0xFE00) == 0xEC00 || (op & 0xFF00) == 0xEF00 || (op >= 0x10 && op <= 0x13)
            || (op & 0xFF00) == 0x0C00;
    return (op & 0xF000) == 0xC000 || (op & 0xFC00) == 0xEC00 ? 4 : 2;
}
