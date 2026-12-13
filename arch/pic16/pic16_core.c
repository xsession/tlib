/*
 * Baseline, mid-range and enhanced mid-range PIC instructions. References: DS40001239 (PIC10F200), DS31000
 * (mid-range reference manual), DS40001413 (PIC12F1822).
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <string.h>
#include "pic16_core.h"

#ifndef CORE_EV_SLEEP
#define CORE_EV_SLEEP   0x01u
#define CORE_EV_INHIBIT 0x02u
#define CORE_EV_UNDEF   0x04u
#endif

/* option keys: below 0x10000 they set the map of that data address */
#define OPTION_VARIANT     0x10000
#define OPTION_FLASH_WORDS 0x10001
#define OPTION_BANK_MASK   0x10002
#define OPTION_WAKE        0x10003  /* watchdog time-out while asleep: TO, PD = 0 */
#define OPTION_WDT_RESET   0x10004  /* STATUS after a watchdog reset */
#define OPTION_SLEEP_RESET 0x10005  /* baseline: STATUS after a reset out of sleep (value: the new upper bits) */

void core_init(pic16_state *s, const char *model)
{
    memset(s, 0, sizeof(*s));
    s->variant = PIC16_MIDRANGE;
    s->flash_mask = 0x1FFF;
    s->bank_mask = 0x1F;
    for(int i = 0; i < 0x2000; i++) {
        s->map[i] = i;
    }
}

void core_reset(pic16_state *s)
{
    int enhanced = s->variant == PIC16_ENHANCED;
    s->pc = 0;
    s->status = PIC16_TO | PIC16_PD;
    s->pclath = 0;
    s->bsr = 0;
    if(enhanced) {
        s->fsr[0] = s->fsr[1] = 0;
    }
    s->stkptr = enhanced ? 0x1F : 0;
    s->return_levels = enhanced ? 16 : s->variant == PIC16_MIDRANGE ? 8 : 2;
}

static uint32_t z8(uint32_t v)
{
    return (v & 0xFF) ? 0 : PIC16_Z;
}

static void push(pic16_state *s, uint32_t value)
{
    if(s->variant == PIC16_ENHANCED) {
        s->stkptr = (s->stkptr + 1) & 0x1F;
        if(s->stkptr == 0x10) {
            s->events |= PIC16_EV_STKOVF;
        }
        s->stack[s->stkptr & 15] = value;
    } else if(s->variant == PIC16_BASELINE) {
        s->stack[1] = s->stack[0];
        s->stack[0] = value;
    } else {
        s->stack[s->stkptr] = value;
        s->stkptr = (s->stkptr + 1) & 7;
    }
}

static uint32_t pop(pic16_state *s)
{
    uint32_t value;
    if(s->variant == PIC16_ENHANCED) {
        value = s->stack[s->stkptr & 15];
        if(s->stkptr == 0x1F) {
            s->events |= PIC16_EV_STKUNF;
        }
        s->stkptr = (s->stkptr - 1) & 0x1F;
    } else if(s->variant == PIC16_BASELINE) {
        value = s->stack[0];
        s->stack[0] = s->stack[1];
    } else {
        s->stkptr = (s->stkptr - 1) & 7;
        value = s->stack[s->stkptr];
    }
    return value;
}

static uint32_t plain_read(pic16_state *s, uint32_t a)
{
    uint32_t m = s->map[a & 0x1FFF];
    if(m & PIC16_MAP_NONE) {
        return 0;
    }
    if(m & PIC16_MAP_BUS) {
        return core_bus_read(PIC16_DATA_BASE + (m & PIC16_MAP_ADDRESS)) & 0xFF;
    }
    return s->ram[m & 0x1FFF];
}

static void plain_write(pic16_state *s, uint32_t a, uint32_t v)
{
    uint32_t m = s->map[a & 0x1FFF];
    if(m & PIC16_MAP_NONE) {
        return;
    }
    if(m & PIC16_MAP_BUS) {
        core_bus_write(PIC16_DATA_BASE + (m & PIC16_MAP_ADDRESS), v & 0xFF);
    } else {
        s->ram[m & 0x1FFF] = v;
    }
}

static uint32_t status_of(pic16_state *s)
{
    return s->variant == PIC16_ENHANCED ? s->status & 0x1F : s->status;
}

static void write_status(pic16_state *s, uint32_t v)
{
    uint32_t mask = s->variant == PIC16_ENHANCED ? 0x07 : 0xE7;
    if(s->sets_flags) {
        mask &= ~7u;    /* an instruction that sets flags does not write them as data: CLRF STATUS gives 000u u1uu */
    }
    s->status = (s->status & ~mask) | (v & mask);
}

static void write_pcl(pic16_state *s, uint32_t v)
{
    if(s->variant == PIC16_BASELINE) {
        s->pc = (v & 0xFF) | (s->status & 0x60) << 4;
    } else {
        s->pc = (v & 0xFF) | (s->pclath & (s->variant == PIC16_ENHANCED ? 0x7F : 0x1F)) << 8;
    }
    s->cycles = 2;
}

/* an access through an FSR of the enhanced core: 0x0000 banked, 0x2000 linear RAM, 0x8000 program memory */
static uint32_t data_read(pic16_state *s, uint32_t a, int indirect);
static void data_write(pic16_state *s, uint32_t a, uint32_t v, int indirect);

static uint32_t far_read(pic16_state *s, uint32_t a)
{
    if(a & 0x8000) {
        s->cycles++;
        return core_fetch((a & 0x7FFF & s->flash_mask) * 2) & 0xFF;
    }
    if(a >= 0x2000) {
        uint32_t n = a & 0x1FFF;
        return plain_read(s, (n / 80) * 128 + 0x20 + n % 80);
    }
    return data_read(s, a, 1);
}

static void far_write(pic16_state *s, uint32_t a, uint32_t v)
{
    if(a & 0x8000) {
        return;
    }
    if(a >= 0x2000) {
        uint32_t n = a & 0x1FFF;
        plain_write(s, (n / 80) * 128 + 0x20 + n % 80, v);
        return;
    }
    data_write(s, a, v, 1);
}

/* a: full data address (banks included) */
static uint32_t data_read(pic16_state *s, uint32_t a, int indirect)
{
    if(s->variant == PIC16_ENHANCED) {
        switch(a & 0x7F) {
        case 0: case 1: return indirect ? 0 : far_read(s, s->fsr[a & 1]);
        case 2: return s->pc & 0xFF;
        case 3: return status_of(s);
        case 4: case 6: return s->fsr[(a >> 1) & 1] & 0xFF;
        case 5: case 7: return s->fsr[(a >> 1) & 1] >> 8;
        case 8: return s->bsr;
        case 9: return s->w;
        case 10: return s->pclath;
        default: break;
        }
        if((a & 0x1FFF) >= s->bank_mask * 0x80 + 0x64) {
            switch(a & 0x7F) {
            case 0x64: return s->s_status;
            case 0x65: return s->s_w;
            case 0x66: return s->s_bsr;
            case 0x67: return s->s_pclath;
            case 0x68: return s->s_fsr[0] & 0xFF;
            case 0x69: return s->s_fsr[0] >> 8;
            case 0x6A: return s->s_fsr[1] & 0xFF;
            case 0x6B: return s->s_fsr[1] >> 8;
            case 0x6D: return s->stkptr;
            case 0x6E: return s->stack[s->stkptr & 15] & 0xFF;
            case 0x6F: return s->stack[s->stkptr & 15] >> 8;
            default: break;
            }
        }
        return plain_read(s, a);
    }
    uint32_t low = a & (s->variant == PIC16_BASELINE ? 0x1F : 0x7F);
    switch(low) {
    case 0:
        if(indirect) {
            return 0;
        }
        return data_read(s, s->variant == PIC16_BASELINE ? s->fsr[0] & (s->bank_mask | 0x1F) : (s->fsr[0] & 0xFF) | (s->status & 0x80) << 1, 1);
    case 2: return s->pc & 0xFF;
    case 3: return s->status;
    case 4: return s->variant == PIC16_BASELINE ? s->fsr[0] | (~s->bank_mask & 0xE0) : s->fsr[0] & 0xFF;
    case 10:
        if(s->variant == PIC16_MIDRANGE) {
            return s->pclath;
        }
        break;
    default: break;
    }
    return plain_read(s, a);
}

static void data_write(pic16_state *s, uint32_t a, uint32_t v, int indirect)
{
    v &= 0xFF;
    if(s->variant == PIC16_ENHANCED) {
        uint32_t *f = &s->fsr[(a >> 1) & 1];
        switch(a & 0x7F) {
        case 0: case 1:
            if(!indirect) {
                far_write(s, s->fsr[a & 1], v);
            }
            return;
        case 2: write_pcl(s, v); return;
        case 3: write_status(s, v); return;
        case 4: case 6: *f = (*f & 0xFF00) | v; return;
        case 5: case 7: *f = (*f & 0xFF) | v << 8; return;
        case 8: s->bsr = v & s->bank_mask; return;
        case 9: s->w = v; return;
        case 10: s->pclath = v & 0x7F; return;
        default: break;
        }
        if((a & 0x1FFF) >= s->bank_mask * 0x80 + 0x64) {
            uint32_t *top = &s->stack[s->stkptr & 15];
            switch(a & 0x7F) {
            case 0x64: s->s_status = v & 7; return;
            case 0x65: s->s_w = v; return;
            case 0x66: s->s_bsr = v & s->bank_mask; return;
            case 0x67: s->s_pclath = v & 0x7F; return;
            case 0x68: s->s_fsr[0] = (s->s_fsr[0] & 0xFF00) | v; return;
            case 0x69: s->s_fsr[0] = (s->s_fsr[0] & 0xFF) | v << 8; return;
            case 0x6A: s->s_fsr[1] = (s->s_fsr[1] & 0xFF00) | v; return;
            case 0x6B: s->s_fsr[1] = (s->s_fsr[1] & 0xFF) | v << 8; return;
            case 0x6D: s->stkptr = v & 0x1F; return;
            case 0x6E: *top = (*top & 0x7F00) | v; return;
            case 0x6F: *top = (*top & 0xFF) | (v & 0x7F) << 8; return;
            default: break;
            }
        }
        plain_write(s, a, v);
        return;
    }
    uint32_t low = a & (s->variant == PIC16_BASELINE ? 0x1F : 0x7F);
    switch(low) {
    case 0:
        if(!indirect) {
            data_write(s, s->variant == PIC16_BASELINE ? s->fsr[0] & (s->bank_mask | 0x1F) : (s->fsr[0] & 0xFF) | (s->status & 0x80) << 1, v, 1);
        }
        return;
    case 2: write_pcl(s, v); return;
    case 3: write_status(s, v); return;
    case 4: s->fsr[0] = v; return;
    case 10:
        if(s->variant == PIC16_MIDRANGE) {
            s->pclath = v & 0x1F;
            return;
        }
        break;
    default: break;
    }
    plain_write(s, a, v);
}

static void flags(pic16_state *s, uint32_t mask, uint32_t value)
{
    s->status = (s->status & ~mask) | value;
}

/* a + b + c; subtraction is the addition of the complement */
static uint32_t add(pic16_state *s, uint32_t a, uint32_t b, uint32_t c, uint32_t *f)
{
    uint32_t r = a + b + c;
    *f = (r > 0xFF ? PIC16_C : 0) | ((a & 15) + (b & 15) + c > 15 ? PIC16_DC : 0) | z8(r);
    return r & 0xFF;
}

static void skip(pic16_state *s)
{
    s->pc++;
    s->cycles = 2;
}

/* byte-oriented instructions with a destination bit, the same in all variants (op: their number in the 14-bit set) */
static void byte_op(pic16_state *s, uint32_t op, uint32_t f, int to_file)
{
    uint32_t v = data_read(s, f, 0);
    uint32_t r, fl = 0, mask = PIC16_Z;
    int skips = 0;
    switch(op) {
    case 0x02: r = add(s, v, s->w ^ 0xFF, 1, &fl); mask = 7; break;                 /* SUBWF */
    case 0x03: r = v - 1; fl = z8(r); break;                                        /* DECF */
    case 0x04: r = s->w | v; fl = z8(r); break;                                     /* IORWF */
    case 0x05: r = s->w & v; fl = z8(r); break;                                     /* ANDWF */
    case 0x06: r = s->w ^ v; fl = z8(r); break;                                     /* XORWF */
    case 0x07: r = add(s, v, s->w, 0, &fl); mask = 7; break;                        /* ADDWF */
    case 0x08: r = v; fl = z8(r); break;                                            /* MOVF */
    case 0x09: r = v ^ 0xFF; fl = z8(r); break;                                     /* COMF */
    case 0x0A: r = v + 1; fl = z8(r); break;                                        /* INCF */
    case 0x0B: r = v - 1; mask = 0; skips = !(r & 0xFF); break;                     /* DECFSZ */
    case 0x0C: r = v >> 1 | (s->status & 1) << 7; fl = v & 1; mask = PIC16_C; break;                /* RRF */
    case 0x0D: r = v << 1 | (s->status & 1); fl = v >> 7; mask = PIC16_C; break;                    /* RLF */
    case 0x0E: r = v >> 4 | v << 4; mask = 0; break;                                /* SWAPF */
    default: r = v + 1; mask = 0; skips = !(r & 0xFF); break;                       /* INCFSZ */
    }
    s->sets_flags = mask;
    if(to_file) {
        data_write(s, f, r, 0);
    } else {
        s->w = r & 0xFF;
    }
    flags(s, mask, fl);
    if(skips) {
        skip(s);
    }
}

static void bit_op(pic16_state *s, uint32_t op, uint32_t f, uint32_t bit)
{
    uint32_t v = data_read(s, f, 0);
    switch(op) {
    case 0: data_write(s, f, v & ~(1u << bit), 0); break;
    case 1: data_write(s, f, v | 1u << bit, 0); break;
    case 2:
        if(!(v >> bit & 1)) {
            skip(s);
        }
        break;
    default:
        if(v >> bit & 1) {
            skip(s);
        }
        break;
    }
}

static void do_sleep(pic16_state *s)
{
    flags(s, PIC16_PD, PIC16_TO);
    s->events |= CORE_EV_SLEEP | PIC16_EV_SLEEP | PIC16_EV_CLRWDT;
}

static void clear_watchdog(pic16_state *s)
{
    flags(s, 0, PIC16_TO | PIC16_PD);
    s->events |= PIC16_EV_CLRWDT;
}

static void baseline(pic16_state *s, uint32_t op)
{
    uint32_t f = op & 0x1F, k = op & 0xFF;
    uint32_t banked = f | (s->fsr[0] & s->bank_mask);
    switch(op >> 8) {
    case 0: case 1: case 2: case 3:
        if(op >> 6 == 0) {
            if(op & 0x20) {
                data_write(s, banked, s->w, 0);                                     /* MOVWF */
                return;
            }
            switch(op) {
            case 0: return;
            case 2: core_bus_write(PIC16_DATA_BASE + PIC16_BASELINE_OPTION, s->w); return;
            case 3: do_sleep(s); return;
            case 4: clear_watchdog(s); return;
            case 5: case 6: case 7: case 8: case 9:
                core_bus_write(PIC16_DATA_BASE + PIC16_BASELINE_TRIS + op, s->w);
                return;
            default: s->events |= CORE_EV_UNDEF; return;
            }
        }
        if(op >> 6 == 1) {
            s->sets_flags = 1;
            if(op & 0x20) {
                data_write(s, banked, 0, 0);                                        /* CLRF */
            } else {
                s->w = 0;                                                           /* CLRW */
            }
            flags(s, PIC16_Z, PIC16_Z);
            return;
        }
        byte_op(s, op >> 6, banked, op >> 5 & 1);
        return;
    case 4: case 5: case 6: case 7:
        bit_op(s, (op >> 8) & 3, banked, op >> 5 & 7);
        return;
    case 8:
        s->w = k;                                                                   /* RETLW */
        s->pc = pop(s);
        s->cycles = 2;
        return;
    case 9:
        push(s, s->pc);                                                             /* CALL */
        s->pc = k | (s->status & 0x60) << 4;
        s->cycles = 2;
        return;
    case 10: case 11:
        s->pc = (op & 0x1FF) | (s->status & 0x60) << 4;                             /* GOTO */
        s->cycles = 2;
        return;
    case 12: s->w = k; return;                                                      /* MOVLW */
    case 13: s->w |= k; break;
    case 14: s->w &= k; break;
    default: s->w ^= k; break;
    }
    flags(s, PIC16_Z, z8(s->w));
}

/* 00 0000 0xxx xxxx and the enhanced core's 00 0000 00xx xxxx */
static void control(pic16_state *s, uint32_t op)
{
    int enhanced = s->variant == PIC16_ENHANCED;
    switch(op) {
    case 0x00: case 0x20: case 0x40: case 0x60:
        if(!enhanced || op == 0) {
            return;                                                                 /* NOP */
        }
        break;
    case 0x08: s->pc = pop(s); s->cycles = 2; return;                               /* RETURN */
    case 0x09:                                                                      /* RETFIE */
        s->pc = pop(s);
        s->cycles = 2;
        if(enhanced) {
            s->w = s->s_w;
            s->status = (s->status & 0x18) | (s->s_status & 7);
            s->bsr = s->s_bsr;
            s->pclath = s->s_pclath;
            s->fsr[0] = s->s_fsr[0];
            s->fsr[1] = s->s_fsr[1];
        }
        s->events |= PIC16_EV_RETFIE;
        return;
    case 0x62: plain_write(s, enhanced ? 0x95 : 0x81, s->w); return;                /* OPTION */
    case 0x63: do_sleep(s); return;
    case 0x64: clear_watchdog(s); return;
    case 0x65: case 0x66: case 0x67:                                                /* TRIS */
        plain_write(s, (enhanced ? 0x87 : 0x80) + (op & 7), s->w);
        return;
    default: break;
    }
    if(enhanced) {
        if((op & ~0x1Fu) == 0x20) {
            s->bsr = op & 0x1F;                                                     /* MOVLB */
            return;
        }
        if((op & ~0x0Fu) == 0x10) {                                                 /* MOVIW, MOVWI with modification */
            uint32_t *f = &s->fsr[op >> 2 & 1];
            uint32_t mode = op & 3;
            if(mode < 2) {
                *f = (*f + (mode ? 0xFFFF : 1)) & 0xFFFF;
            }
            if(op & 8) {
                far_write(s, *f, s->w);
            } else {
                s->w = far_read(s, *f);
                flags(s, PIC16_Z, z8(s->w));
            }
            if(mode >= 2) {
                *f = (*f + (mode == 3 ? 0xFFFF : 1)) & 0xFFFF;
            }
            return;
        }
        switch(op) {
        case 0x01: s->events |= PIC16_EV_RESET; return;                             /* RESET */
        case 0x0A:                                                                  /* CALLW */
            push(s, s->pc);
            s->pc = s->w | s->pclath << 8;
            s->cycles = 2;
            return;
        case 0x0B: s->pc = (s->pc + s->w) & 0x7FFF; s->cycles = 2; return;          /* BRW */
        default: break;
        }
    }
    s->events |= CORE_EV_UNDEF;
}

static void literal(pic16_state *s, uint32_t op)
{
    int enhanced = s->variant == PIC16_ENHANCED;
    uint32_t group = op >> 8 & 15, k = op & 0xFF, fl = 0, mask = PIC16_Z;
    if(enhanced) {
        uint32_t f = k & 0x7F, v, r;
        int to_file = k >> 7;
        switch(group) {
        case 1:
            if(op & 0x80) {
                s->pclath = op & 0x7F;                                              /* MOVLP */
            } else {                                                                /* ADDFSR */
                uint32_t *p = &s->fsr[op >> 6 & 1];
                *p = (*p + ((op & 0x3F) ^ 0x20) - 0x20) & 0xFFFF;
            }
            return;
        case 2: case 3:                                                             /* BRA */
            s->pc = (s->pc + ((op & 0x1FF) ^ 0x100) - 0x100) & 0x7FFF;
            s->cycles = 2;
            return;
        case 5: case 6: case 7: case 11: case 13:
            f |= s->bsr << 7;
            v = data_read(s, f, 0);
            switch(group) {
            case 5: r = (v << 1) & 0xFF; fl = v >> 7 | z8(r); mask = 5; break;                              /* LSLF */
            case 6: r = v >> 1; fl = (v & 1) | z8(r); mask = 5; break;                                      /* LSRF */
            case 7: r = v >> 1 | (v & 0x80); fl = (v & 1) | z8(r); mask = 5; break;                         /* ASRF */
            case 11: r = add(s, v, s->w ^ 0xFF, s->status & 1, &fl); mask = 7; break;                       /* SUBWFB */
            default: r = add(s, v, s->w, s->status & 1, &fl); mask = 7; break;                              /* ADDWFC */
            }
            s->sets_flags = mask;
            if(to_file) {
                data_write(s, f, r, 0);
            } else {
                s->w = r;
            }
            flags(s, mask, fl);
            return;
        case 15: {                                                                  /* MOVIW k[FSRn], MOVWI */
            uint32_t a = (s->fsr[op >> 6 & 1] + ((op & 0x3F) ^ 0x20) - 0x20) & 0xFFFF;
            if(op & 0x80) {
                far_write(s, a, s->w);
            } else {
                s->w = far_read(s, a);
                flags(s, PIC16_Z, z8(s->w));
            }
            return;
        }
        default: break;
        }
    }
    switch(group) {
    case 0: case 1: case 2: case 3: s->w = k; return;                               /* MOVLW */
    case 4: case 5: case 6: case 7:                                                 /* RETLW */
        s->w = k;
        s->pc = pop(s);
        s->cycles = 2;
        return;
    case 8: s->w |= k; fl = z8(s->w); break;
    case 9: s->w &= k; fl = z8(s->w); break;
    case 10: s->w ^= k; fl = z8(s->w); break;
    case 12: case 13: s->w = add(s, k, s->w ^ 0xFF, 1, &fl); mask = 7; break;       /* SUBLW */
    case 14: case 15: s->w = add(s, k, s->w, 0, &fl); mask = 7; break;              /* ADDLW */
    default: s->events |= CORE_EV_UNDEF; return;
    }
    flags(s, mask, fl);
}

static void midrange(pic16_state *s, uint32_t op)
{
    int enhanced = s->variant == PIC16_ENHANCED;
    uint32_t f = (op & 0x7F) | (enhanced ? s->bsr << 7 : (s->status & 0x60) << 2);
    switch(op >> 12) {
    case 0:
        if(op < 0x80) {
            control(s, op);
        } else if(op < 0x100) {
            data_write(s, f, s->w, 0);                                              /* MOVWF */
        } else if(op < 0x200) {
            if(enhanced && (op & 0xC0) == 0x40) {
                s->bsr = op & s->bank_mask & 0x3F;                                  /* MOVLB of the parts with 64 banks */
                return;
            }
            s->sets_flags = 1;
            if(op & 0x80) {
                data_write(s, f, 0, 0);                                             /* CLRF */
            } else {
                s->w = 0;                                                           /* CLRW */
            }
            flags(s, PIC16_Z, PIC16_Z);
        } else {
            byte_op(s, op >> 8, f, op >> 7 & 1);
        }
        return;
    case 1: bit_op(s, op >> 10 & 3, f, op >> 7 & 7); return;
    case 2:
        if(!(op & 0x800)) {
            push(s, s->pc);                                                         /* CALL */
        }
        s->pc = (op & 0x7FF) | (s->pclath & (enhanced ? 0x78 : 0x18)) << 8;
        s->cycles = 2;
        return;
    default: literal(s, op); return;
    }
}

uint32_t core_execute(pic16_state *s, uint32_t pc, uint32_t *next, uint32_t *cycles)
{
    uint32_t op = core_fetch(pc);
    s->pc = (pc / 2 + 1) & s->flash_mask;
    s->opcode = op;
    s->cycles = 1;
    s->events = 0;
    s->sets_flags = 0;
    if(s->variant == PIC16_BASELINE) {
        baseline(s, op & 0xFFF);
    } else {
        midrange(s, op & 0x3FFF);
    }
    s->pc &= s->flash_mask;
    *next = s->pc * 2;
    *cycles = s->cycles;
    return s->events;
}

int core_interrupt(pic16_state *s, int vector, uint32_t level, uint32_t pc, uint32_t *next, uint32_t *cycles)
{
    s->events = 0;
    push(s, pc / 2);
    if(s->variant == PIC16_ENHANCED) {
        s->s_w = s->w;
        s->s_status = s->status & 7;
        s->s_bsr = s->bsr;
        s->s_pclath = s->pclath;
        s->s_fsr[0] = s->fsr[0];
        s->s_fsr[1] = s->fsr[1];
    }
    s->pc = 4;
    *next = 8;
    *cycles = 2;
    return 1;
}

uint32_t core_peek(pic16_state *s, uint32_t a)
{
    if(a == 0x10000) {
        return s->w;
    }
    uint32_t m = s->map[a & 0x1FFF];
    uint32_t low = a & (s->variant == PIC16_BASELINE ? 0x1F : 0x7F);
    if((low >= 2 && low <= 4) || (s->variant != PIC16_BASELINE && low <= 10) || (m & PIC16_MAP_BUS) == 0) {
        return low < 2 ? 0 : data_read(s, a & 0x1FFF, 1);
    }
    return 0;
}

void core_poke(pic16_state *s, uint32_t a, uint32_t v)
{
    if(a == 0x10000) {
        s->w = v & 0xFF;
        return;
    }
    uint32_t pc = s->pc, low = a & (s->variant == PIC16_BASELINE ? 0x1F : 0x7F);
    if(low == 3) {
        s->status = v & 0xFF;
    } else if(low > 2 && !(s->map[a & 0x1FFF] & PIC16_MAP_BUS)) {
        data_write(s, a & 0x1FFF, v, 1);
    }
    s->pc = pc;
}

void core_set_option(pic16_state *s, uint32_t key, uint32_t value)
{
    if(key < 0x2000) {
        s->map[key] = value;
        return;
    }
    switch(key) {
    case OPTION_VARIANT: s->variant = value; core_reset(s); break;
    case OPTION_FLASH_WORDS: s->flash_mask = value - 1; break;
    case OPTION_BANK_MASK: s->bank_mask = value; break;
    case OPTION_WAKE: flags(s, PIC16_TO | PIC16_PD, 0); break;
    case OPTION_WDT_RESET: flags(s, PIC16_TO, PIC16_PD); break;
    case OPTION_SLEEP_RESET: s->status = value & 0xFF; break;
    default: break;
    }
}

int core_length(uint32_t pc, int *ends)
{
    uint32_t op = core_fetch(pc);
    *ends = (op & 0x3000) == 0x2000;
    return 2;
}
