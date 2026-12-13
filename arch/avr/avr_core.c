/*
 * AVR 8-bit CPU interpreter. Instruction semantics and cycle counts follow the AVR Instruction Set Manual
 * (DS40002198): "AVRe" timings for classic megaAVR parts (with the extra stack cycle of the 22-bit PC
 * parts), "AVRxt" timings for megaAVR-0 / tinyAVR-0/1/2 and "AVRrc" timings and encodings for the reduced core
 * (ATtiny4/5/9/10/20/40/102/104). Loads from flash mapped into data space take one extra cycle (manual note 2).
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <string.h>

#include "avr_core.h"

#define R(n) (s->r[(n)])

void avr_reset(avr_state *s)
{
    memset(s->r, 0, sizeof(s->r));
    s->pc = s->vector_base;
    s->sreg = 0;
    s->rampz = s->eind = s->rampd = s->rampx = s->rampy = 0;
    s->sp = 0;  /* set by the platform (RAMEND) */
    s->cycles = 0;
    s->last_insn = 0;
}

int avr_insn_words(uint16_t w)
{
    if((w & 0xFC0F) == 0x9000) {
        return 2;   /* LDS, STS */
    }
    if((w & 0xFE0C) == 0x940C) {
        return 2;   /* JMP, CALL */
    }
    return 1;
}

/* ---- data space ---- */

static int core_reg(avr_state *s, uint32_t a, uint32_t **p)
{
    if(!s->xt && !s->rc && a < 0x20) {
        *p = &s->r[a];
        return 1;
    }
    uint32_t io = a - s->io_base;
    if(a < s->io_base || io > 0x3F) {
        return 0;
    }
    switch(io) {
    case 0x3F: *p = &s->sreg; return 1;
    case 0x3D: case 0x3E: *p = &s->sp; return 2 + (io == 0x3E);
    case 0x3B: if(s->has_rampz) { *p = &s->rampz; return 1; } return 0;
    case 0x3C: if(s->has_eind) { *p = &s->eind; return 1; } return 0;
    default: return 0;
    }
}

uint8_t avr_data_read(avr_state *s, const avr_bus *bus, uint32_t a)
{
    uint32_t *p;
    a &= 0xFFFF;
    switch(core_reg(s, a, &p)) {
    case 1: return (uint8_t)*p;
    case 2: return (uint8_t)s->sp;
    case 3: return (uint8_t)(s->sp >> 8);
    default: break;
    }
    if(s->flash_data_size && a >= s->flash_data_base && a < s->flash_data_base + s->flash_data_size) {
        uint32_t fa = a - s->flash_data_base;
        uint16_t w = bus->flash_rd16(bus->ctx, fa & ~1u);
        return (uint8_t)((fa & 1) ? w >> 8 : w);
    }
    return bus->rd8(bus->ctx, a);
}

void avr_data_write(avr_state *s, const avr_bus *bus, uint32_t a, uint8_t v)
{
    uint32_t *p;
    a &= 0xFFFF;
    switch(core_reg(s, a, &p)) {
    case 1: *p = v; return;
    case 2: s->sp = (s->sp & 0xFF00) | v; return;
    case 3: s->sp = (s->sp & 0x00FF) | ((uint32_t)v << 8); return;
    default: break;
    }
    if(s->flash_data_size && a >= s->flash_data_base && a < s->flash_data_base + s->flash_data_size) {
        return;     /* writes to mapped flash go to the NVM page buffer: not modelled */
    }
    bus->wr8(bus->ctx, a, v);
}

/* ---- stack ---- */

static void push8(avr_state *s, const avr_bus *bus, uint8_t v)
{
    avr_data_write(s, bus, s->sp, v);
    s->sp = (s->sp - 1) & 0xFFFF;
}

static uint8_t pop8(avr_state *s, const avr_bus *bus)
{
    s->sp = (s->sp + 1) & 0xFFFF;
    return avr_data_read(s, bus, s->sp);
}

static void push_pc(avr_state *s, const avr_bus *bus, uint32_t byte_pc)
{
    uint32_t w = byte_pc >> 1;
    push8(s, bus, (uint8_t)w);
    push8(s, bus, (uint8_t)(w >> 8));
    if(s->pc22) {
        push8(s, bus, (uint8_t)(w >> 16));
    }
}

static uint32_t pop_pc(avr_state *s, const avr_bus *bus)
{
    uint32_t w = 0;
    if(s->pc22) {
        w = (uint32_t)pop8(s, bus) << 16;
    }
    w |= (uint32_t)pop8(s, bus) << 8;
    w |= pop8(s, bus);
    return (w << 1) % (s->flash_size ? s->flash_size : 0x400000u);
}

/* ---- flags ---- */

static inline void set_flag(avr_state *s, uint32_t f, int on)
{
    if(on) {
        s->sreg |= f;
    } else {
        s->sreg &= ~f;
    }
}

static inline int flag(avr_state *s, uint32_t f)
{
    return (s->sreg & f) != 0;
}

static inline void nzs(avr_state *s, uint8_t r)
{
    set_flag(s, AVR_SREG_N, r & 0x80);
    set_flag(s, AVR_SREG_Z, r == 0);
    set_flag(s, AVR_SREG_S, flag(s, AVR_SREG_N) ^ flag(s, AVR_SREG_V));
}

static uint8_t do_add(avr_state *s, uint8_t d, uint8_t r, int carry)
{
    uint8_t res = (uint8_t)(d + r + carry);
    uint8_t c = (uint8_t)((d & r) | (r & ~res) | (~res & d));
    set_flag(s, AVR_SREG_H, c & 0x08);
    set_flag(s, AVR_SREG_C, c & 0x80);
    set_flag(s, AVR_SREG_V, ((d & r & ~res) | (~d & ~r & res)) & 0x80);
    nzs(s, res);
    return res;
}

/* keep_z: SBC/SBCI/CPC clear Z on a non-zero result but never set it */
static uint8_t do_sub(avr_state *s, uint8_t d, uint8_t r, int carry, int keep_z)
{
    uint8_t res = (uint8_t)(d - r - carry);
    uint8_t b = (uint8_t)((~d & r) | (r & res) | (res & ~d));
    int z = flag(s, AVR_SREG_Z);
    set_flag(s, AVR_SREG_H, b & 0x08);
    set_flag(s, AVR_SREG_C, b & 0x80);
    set_flag(s, AVR_SREG_V, ((d & ~r & ~res) | (~d & r & res)) & 0x80);
    nzs(s, res);
    if(keep_z) {
        set_flag(s, AVR_SREG_Z, res == 0 && z);
    }
    return res;
}

static uint8_t do_logic(avr_state *s, uint8_t res)
{
    set_flag(s, AVR_SREG_V, 0);
    nzs(s, res);
    return res;
}

static void mul_result(avr_state *s, uint32_t product, int fractional)
{
    product &= 0xFFFF;
    set_flag(s, AVR_SREG_C, product & 0x8000);
    if(fractional) {
        product = (product << 1) & 0xFFFF;
    }
    set_flag(s, AVR_SREG_Z, product == 0);
    R(0) = product & 0xFF;
    R(1) = product >> 8;
}

/* ---- program memory ---- */

static uint16_t fetch(avr_state *s, const avr_bus *bus, uint32_t byte_pc)
{
    return bus->flash_rd16(bus->ctx, byte_pc % (s->flash_size ? s->flash_size : 0x400000u));
}

static uint8_t flash_byte(avr_state *s, const avr_bus *bus, uint32_t a)
{
    uint16_t w = bus->flash_rd16(bus->ctx, a & ~1u);
    return (uint8_t)((a & 1) ? w >> 8 : w);
}

static uint16_t ptr(avr_state *s, int lo)
{
    return (uint16_t)(R(lo) | (R(lo + 1) << 8));
}

static void set_ptr(avr_state *s, int lo, uint16_t v)
{
    R(lo) = v & 0xFF;
    R(lo + 1) = v >> 8;
}

static void skip(avr_state *s, const avr_bus *bus)
{
    int words = s->rc ? 1 : avr_insn_words(fetch(s, bus, s->pc));
    s->pc += 2 * words;
    s->cycles += words;
}

/* call/ret/interrupt timing */
static uint32_t call_cycles(avr_state *s, uint32_t classic, uint32_t xt, uint32_t rc)
{
    return s->rc ? rc : s->xt ? xt : classic + (s->pc22 ? 1 : 0);
}

/* data load cycles: AVRrc loads from I/O take one cycle less (manual note 3); flash mapped into data space adds one */
static uint32_t load_cycles(avr_state *s, uint32_t base, uint16_t a)
{
    if(s->rc && a < 0x40) {
        base--;
    }
    if(s->flash_data_size && a >= s->flash_data_base && a < s->flash_data_base + s->flash_data_size) {
        base++;
    }
    return base;
}

void avr_take_interrupt(avr_state *s, const avr_bus *bus, int vector)
{
    push_pc(s, bus, s->pc);
    if(!s->xt) {
        s->sreg &= ~AVR_SREG_I;
    }
    s->pc = s->vector_base + (uint32_t)vector * s->vector_size;
    /* classic: the manual gives 4 cycles from the flag; one of them overlaps the instruction before (a program of known
     * length is 22 cycles longer with an interrupt whose own instructions take 19, measured on an ATmega328P) */
    s->cycles = s->xt ? 5 : 3 + (s->pc22 ? 1 : 0);
}

uint32_t avr_step(avr_state *s, const avr_bus *bus)
{
    uint32_t start = s->pc;
    uint16_t w = fetch(s, bus, start);
    uint32_t ev = 0;
    int d5 = (w >> 4) & 0x1F;
    int r5 = (w & 0x0F) | ((w >> 5) & 0x10);
    int d4 = 16 + ((w >> 4) & 0x0F);
    uint8_t k8 = (uint8_t)(((w >> 4) & 0xF0) | (w & 0x0F));

    s->last_insn = w;
    s->pc = start + 2;
    s->cycles = 1;

    if(s->rc) {
        /* register fields 0-15 name R16-R31 */
        d5 |= 0x10;
        r5 |= 0x10;
        if((w & 0xFC00) == 0x0000 && w != 0) {
            goto undef;     /* MOVW, MULS, MULSU, FMUL* */
        }
        if((w & 0xF000) == 0xA000) {    /* one-word LDS/STS: 1010 sk kk dddd kkkk, addresses 0x40-0xBF */
            uint16_t a = (uint16_t)((w & 0x0F) | ((w >> 5) & 0x30) | ((w & 0x0100) ? 0x40 : 0x80));
            if(w & 0x0800) {
                avr_data_write(s, bus, a, (uint8_t)R(d5));
                s->cycles = 1;
            } else {
                R(d5) = avr_data_read(s, bus, a);
                s->cycles = 2;
            }
            goto done;
        }
        if((w & 0xD000) == 0x8000 && ((w & 7) | (w & 0x2C00))) {
            goto undef;     /* LDD/STD with displacement */
        }
        if((w & 0xFC0F) == 0x9000 || (w & 0xFE0C) == 0x940C || (w & 0xFE0C) == 0x9004 || (w & 0xFE0E) == 0x9006
           || (w & 0xFFEF) == 0x95C8 || (w & 0xFFEF) == 0x95E8 || (w & 0xFE00) == 0x9600
           || (w & 0xFC00) == 0x9C00 || w == 0x9519 || w == 0x9419) {
            goto undef;     /* LDS/STS (2 words), JMP, CALL, LPM, ELPM, SPM, ADIW, SBIW, MUL, EICALL, EIJMP */
        }
    }

    switch(w >> 12) {
    case 0x0:
        switch((w >> 10) & 3) {
        case 0:
            switch((w >> 8) & 3) {
            case 0:
                if(w != 0) {
                    goto undef;
                }
                break;  /* NOP */
            case 1: {   /* MOVW */
                int d = ((w >> 4) & 0xF) * 2, r = (w & 0xF) * 2;
                R(d) = R(r);
                R(d + 1) = R(r + 1);
                break;
            }
            case 2: {   /* MULS */
                int16_t p = (int16_t)(int8_t)R(d4) * (int8_t)R(16 + (w & 0xF));
                mul_result(s, (uint16_t)p, 0);
                s->cycles = 2;
                break;
            }
            case 3: {   /* MULSU, FMUL, FMULS, FMULSU */
                int d = 16 + ((w >> 4) & 7), r = 16 + (w & 7);
                int32_t p;
                switch(((w >> 6) & 2) | ((w >> 3) & 1)) {
                case 0: p = (int8_t)R(d) * (int32_t)(uint8_t)R(r); mul_result(s, (uint32_t)p, 0); break;
                case 1: p = (int32_t)(uint8_t)R(d) * (uint8_t)R(r); mul_result(s, (uint32_t)p, 1); break;
                case 2: p = (int8_t)R(d) * (int32_t)(int8_t)R(r); mul_result(s, (uint32_t)p, 1); break;
                default: p = (int8_t)R(d) * (int32_t)(uint8_t)R(r); mul_result(s, (uint32_t)p, 1); break;
                }
                s->cycles = 2;
                break;
            }
            }
            break;
        case 1: do_sub(s, R(d5), R(r5), flag(s, AVR_SREG_C), 1); break;              /* CPC */
        case 2: R(d5) = do_sub(s, R(d5), R(r5), flag(s, AVR_SREG_C), 1); break;       /* SBC */
        case 3: R(d5) = do_add(s, R(d5), R(r5), 0); break;                            /* ADD */
        }
        break;
    case 0x1:
        switch((w >> 10) & 3) {
        case 0:     /* CPSE */
            if(R(d5) == R(r5)) {
                skip(s, bus);
            }
            break;
        case 1: do_sub(s, R(d5), R(r5), 0, 0); break;                                 /* CP */
        case 2: R(d5) = do_sub(s, R(d5), R(r5), 0, 0); break;                         /* SUB */
        case 3: R(d5) = do_add(s, R(d5), R(r5), flag(s, AVR_SREG_C)); break;          /* ADC */
        }
        break;
    case 0x2:
        switch((w >> 10) & 3) {
        case 0: R(d5) = do_logic(s, (uint8_t)(R(d5) & R(r5))); break;                 /* AND */
        case 1: R(d5) = do_logic(s, (uint8_t)(R(d5) ^ R(r5))); break;                 /* EOR */
        case 2: R(d5) = do_logic(s, (uint8_t)(R(d5) | R(r5))); break;                 /* OR */
        case 3: R(d5) = R(r5); break;                                                 /* MOV */
        }
        break;
    case 0x3: do_sub(s, R(d4), k8, 0, 0); break;                                      /* CPI */
    case 0x4: R(d4) = do_sub(s, R(d4), k8, flag(s, AVR_SREG_C), 1); break;            /* SBCI */
    case 0x5: R(d4) = do_sub(s, R(d4), k8, 0, 0); break;                              /* SUBI */
    case 0x6: R(d4) = do_logic(s, (uint8_t)(R(d4) | k8)); break;                      /* ORI */
    case 0x7: R(d4) = do_logic(s, (uint8_t)(R(d4) & k8)); break;                      /* ANDI */
    case 0x8: case 0xA: {   /* LDD/STD Y+q, Z+q (LD/ST Y, Z for q = 0) */
        int q = (w & 7) | ((w >> 7) & 0x18) | ((w >> 8) & 0x20);
        uint16_t a = (uint16_t)(ptr(s, (w & 8) ? 28 : 30) + q);
        if(w & 0x0200) {
            avr_data_write(s, bus, a, (uint8_t)R(d5));
            s->cycles = (s->xt || s->rc) ? 1 : 2;
        } else {
            R(d5) = avr_data_read(s, bus, a);
            s->cycles = load_cycles(s, 2, a);
        }
        break;
    }
    case 0x9:
        switch((w >> 9) & 7) {
        case 0: case 1: {   /* loads (000) and stores (001) */
            int store = (w >> 9) & 1;
            int mode = w & 0xF;
            uint16_t a;
            int preg;
            switch(mode) {
            case 0x0: {     /* LDS/STS */
                a = fetch(s, bus, s->pc);
                s->pc += 2;
                if(store) {
                    avr_data_write(s, bus, a, (uint8_t)R(d5));
                    s->cycles = 2;
                } else {
                    R(d5) = avr_data_read(s, bus, a);
                    s->cycles = load_cycles(s, s->xt ? 3 : 2, a);
                }
                goto done;
            }
            case 0x4: case 0x5: case 0x6: case 0x7: {
                if(store) {
                    goto undef;     /* XCH, LAS, LAC, LAT: XMEGA only */
                }
                uint32_t z = ptr(s, 30);
                if(mode >= 6) {     /* ELPM */
                    if(!s->has_rampz) {
                        goto undef;
                    }
                    z |= s->rampz << 16;
                }
                R(d5) = flash_byte(s, bus, z);
                if(mode & 1) {
                    z++;
                    set_ptr(s, 30, (uint16_t)z);
                    if(mode == 7) {
                        s->rampz = (z >> 16) & 0xFF;
                    }
                }
                s->cycles = 3;
                goto done;
            }
            case 0xF:       /* PUSH/POP */
                if(store) {
                    push8(s, bus, (uint8_t)R(d5));
                    s->cycles = (s->xt || s->rc) ? 1 : 2;
                } else {
                    R(d5) = pop8(s, bus);
                    s->cycles = s->rc ? 3 : 2;
                }
                goto done;
            case 0x1: case 0x2: preg = 30; break;
            case 0x9: case 0xA: preg = 28; break;
            case 0xC: case 0xD: case 0xE: preg = 26; break;
            default: goto undef;
            }
            a = ptr(s, preg);
            if((mode & 3) == 2) {
                a--;                /* pre-decrement */
            }
            if(store) {
                avr_data_write(s, bus, a, (uint8_t)R(d5));
                /* AVRrc: ST -Rp takes 2 */
                s->cycles = s->rc ? (((mode & 3) == 2) ? 2 : 1) : s->xt ? 1 : 2;
            } else {
                /* the result of LD Rd,X+ with Rd in the pointer is undefined; the hardware writes Rd last */
                uint8_t v = avr_data_read(s, bus, a);
                if((mode & 3) == 1) {
                    set_ptr(s, preg, (uint16_t)(a + 1));
                } else if((mode & 3) == 2) {
                    set_ptr(s, preg, a);
                }
                R(d5) = v;
                /* AVRrc: LD Rd,Rp 1/2, LD Rd,Rp+ and LD Rd,-Rp 2/3 (I/O/SRAM) */
                s->cycles = load_cycles(s, (s->rc && (mode & 3)) ? 3 : 2, a);
                goto done;
            }
            if((mode & 3) == 1) {
                set_ptr(s, preg, (uint16_t)(a + 1));
            } else if((mode & 3) == 2) {
                set_ptr(s, preg, a);
            }
            break;
        }
        case 2: {   /* 1001 010x: one-operand, jumps, misc */
            int low = w & 0xF;
            if(w & 0x0100) {
                /* 1001 0101 ... */
                if(low == 0x8) {
                    switch((w >> 4) & 0xF) {
                    case 0x0:   /* RET */
                        s->pc = pop_pc(s, bus);
                        s->cycles = call_cycles(s, 4, 4, 6);
                        goto done;
                    case 0x1:   /* RETI */
                        s->pc = pop_pc(s, bus);
                        if(!s->xt) {
                            s->sreg |= AVR_SREG_I;
                        }
                        s->cycles = call_cycles(s, 4, 4, 6);
                        ev |= AVR_EV_RETI | AVR_EV_INHIBIT;
                        goto done;
                    case 0x8: ev |= AVR_EV_SLEEP; goto done;
                    case 0x9: ev |= AVR_EV_BREAK; goto done;
                    case 0xA: ev |= AVR_EV_WDR; goto done;
                    case 0xC: case 0xD: {   /* LPM, ELPM: R0 <- (Z) */
                        uint32_t z = ptr(s, 30);
                        if((w >> 4) & 1) {
                            if(!s->has_rampz) {
                                goto undef;
                            }
                            z |= s->rampz << 16;
                        }
                        R(0) = flash_byte(s, bus, z);
                        s->cycles = 3;
                        goto done;
                    }
                    case 0xE: case 0xF: {   /* SPM, SPM Z+ */
                        uint32_t z = ptr(s, 30) | (s->has_rampz ? s->rampz << 16 : 0);
                        if(bus->spm) {
                            bus->spm(bus->ctx, z, (uint16_t)(R(0) | (R(1) << 8)));
                        }
                        if((w >> 4) & 1) {
                            z += 2;
                            set_ptr(s, 30, (uint16_t)z);
                        }
                        ev |= AVR_EV_SPM;
                        goto done;
                    }
                    default: goto undef;
                    }
                }
                if(low == 0x9) {    /* ICALL, EICALL */
                    uint32_t target = ptr(s, 30);
                    if((w >> 4) & 0xF) {
                        if(((w >> 4) & 0xF) != 1 || !s->has_eind) {
                            goto undef;
                        }
                        target |= s->eind << 16;
                        push_pc(s, bus, s->pc);
                        s->pc = target << 1;
                        s->cycles = s->xt ? 3 : 4;
                        goto done;
                    }
                    push_pc(s, bus, s->pc);
                    s->pc = target << 1;
                    s->cycles = call_cycles(s, 3, 2, 3);
                    goto done;
                }
            } else {
                if(low == 0x8) {    /* BSET, BCLR */
                    uint32_t bit = 1u << ((w >> 4) & 7);
                    if(w & 0x80) {
                        s->sreg &= ~bit;
                    } else {
                        if(bit == AVR_SREG_I && !(s->sreg & AVR_SREG_I)) {
                            ev |= AVR_EV_INHIBIT;
                        }
                        s->sreg |= bit;
                    }
                    goto done;
                }
                if(low == 0x9) {    /* IJMP, EIJMP */
                    uint32_t target = ptr(s, 30);
                    if((w >> 4) & 0xF) {
                        if(((w >> 4) & 0xF) != 1 || !s->has_eind) {
                            goto undef;
                        }
                        target |= s->eind << 16;
                    }
                    s->pc = target << 1;
                    s->cycles = 2;
                    goto done;
                }
            }
            if((low & 0xE) == 0xC || (low & 0xE) == 0xE) {     /* JMP, CALL */
                uint32_t k = ((uint32_t)(((w >> 3) & 0x3E) | (w & 1)) << 16) | fetch(s, bus, s->pc);
                s->pc += 2;
                if(low & 2) {
                    push_pc(s, bus, s->pc);
                    s->cycles = call_cycles(s, 4, 3, 3);
                } else {
                    s->cycles = 3;
                }
                s->pc = (k << 1) % (s->flash_size ? s->flash_size : 0x400000u);
                goto done;
            }
            uint8_t d = (uint8_t)R(d5), res;
            switch(low) {
            case 0x0:   /* COM */
                res = (uint8_t)~d;
                set_flag(s, AVR_SREG_C, 1);
                R(d5) = do_logic(s, res);
                break;
            case 0x1:   /* NEG */
                res = (uint8_t)(0 - d);
                set_flag(s, AVR_SREG_H, (res | d) & 0x08);
                set_flag(s, AVR_SREG_V, res == 0x80);
                set_flag(s, AVR_SREG_C, res != 0);
                nzs(s, res);
                R(d5) = res;
                break;
            case 0x2: R(d5) = (uint8_t)((d << 4) | (d >> 4)); break;   /* SWAP */
            case 0x3:   /* INC */
                res = (uint8_t)(d + 1);
                set_flag(s, AVR_SREG_V, res == 0x80);
                nzs(s, res);
                R(d5) = res;
                break;
            case 0x5:   /* ASR */
            case 0x6:   /* LSR */
            case 0x7:   /* ROR */
                res = (uint8_t)(d >> 1);
                if(low == 0x5) {
                    res |= d & 0x80;
                } else if(low == 0x7 && flag(s, AVR_SREG_C)) {
                    res |= 0x80;
                }
                set_flag(s, AVR_SREG_C, d & 1);
                set_flag(s, AVR_SREG_N, res & 0x80);
                set_flag(s, AVR_SREG_V, flag(s, AVR_SREG_N) ^ flag(s, AVR_SREG_C));
                set_flag(s, AVR_SREG_S, flag(s, AVR_SREG_N) ^ flag(s, AVR_SREG_V));
                set_flag(s, AVR_SREG_Z, res == 0);
                R(d5) = res;
                break;
            case 0xA:   /* DEC */
                res = (uint8_t)(d - 1);
                set_flag(s, AVR_SREG_V, res == 0x7F);
                nzs(s, res);
                R(d5) = res;
                break;
            case 0xB:   /* DES (XMEGA) */
            default:
                goto undef;
            }
            break;
        }
        case 3: {   /* ADIW, SBIW */
            int d = 24 + ((w >> 3) & 6);
            uint16_t k = (uint16_t)(((w >> 2) & 0x30) | (w & 0xF));
            uint16_t v = ptr(s, d), res;
            if(w & 0x0100) {
                res = (uint16_t)(v - k);
                set_flag(s, AVR_SREG_V, (v & ~res) & 0x8000);
                set_flag(s, AVR_SREG_C, (res & ~v) & 0x8000);
            } else {
                res = (uint16_t)(v + k);
                set_flag(s, AVR_SREG_V, (~v & res) & 0x8000);
                set_flag(s, AVR_SREG_C, (~res & v) & 0x8000);
            }
            set_flag(s, AVR_SREG_N, res & 0x8000);
            set_flag(s, AVR_SREG_Z, res == 0);
            set_flag(s, AVR_SREG_S, flag(s, AVR_SREG_N) ^ flag(s, AVR_SREG_V));
            set_ptr(s, d, res);
            s->cycles = 2;
            break;
        }
        case 4: case 5: {   /* CBI, SBIC, SBI, SBIS */
            uint32_t a = s->io_base + ((w >> 3) & 0x1F);
            uint8_t bit = (uint8_t)(1u << (w & 7));
            switch((w >> 8) & 3) {
            case 0:     /* CBI */
                avr_data_write(s, bus, a, (uint8_t)(avr_data_read(s, bus, a) & ~bit));
                s->cycles = (s->xt || s->rc) ? 1 : 2;
                break;
            case 1:     /* SBIC */
                if(!(avr_data_read(s, bus, a) & bit)) {
                    skip(s, bus);
                }
                break;
            case 2:     /* SBI */
                avr_data_write(s, bus, a, (uint8_t)(avr_data_read(s, bus, a) | bit));
                s->cycles = (s->xt || s->rc) ? 1 : 2;
                break;
            case 3:     /* SBIS */
                if(avr_data_read(s, bus, a) & bit) {
                    skip(s, bus);
                }
                break;
            }
            break;
        }
        case 6: case 7: {   /* MUL */
            mul_result(s, (uint32_t)R(d5) * R(r5), 0);
            s->cycles = 2;
            break;
        }
        }
        break;
    case 0xB: {     /* IN, OUT */
        uint32_t a = s->io_base + (((w >> 5) & 0x30) | (w & 0xF));
        if(w & 0x0800) {
            avr_data_write(s, bus, a, (uint8_t)R(d5));
        } else {
            R(d5) = avr_data_read(s, bus, a);
        }
        break;
    }
    case 0xC: case 0xD: {   /* RJMP, RCALL */
        int32_t k = (int32_t)(w & 0x0FFF);
        if(k & 0x800) {
            k -= 0x1000;
        }
        if(w & 0x1000) {
            push_pc(s, bus, s->pc);
            s->cycles = call_cycles(s, 3, 2, 3);
        } else {
            s->cycles = 2;
        }
        uint32_t size = s->flash_size ? s->flash_size : 0x400000u;
        s->pc = (uint32_t)((int32_t)s->pc + 2 * k + (int32_t)size) % size;
        break;
    }
    case 0xE: R(d4) = k8; break;    /* LDI */
    case 0xF:
        if(!(w & 0x0800)) {     /* BRBS, BRBC */
            int set = (s->sreg >> (w & 7)) & 1;
            if(set != ((w >> 10) & 1 ? 0 : 1)) {
                break;
            }
            int32_t k = (w >> 3) & 0x7F;
            if(k & 0x40) {
                k -= 0x80;
            }
            s->pc = (uint32_t)((int32_t)s->pc + 2 * k);
            s->cycles = 2;
            break;
        }
        if(w & 0x0008) {
            goto undef;
        }
        switch((w >> 9) & 3) {
        case 0: {   /* BLD */
            uint8_t bit = (uint8_t)(1u << (w & 7));
            R(d5) = flag(s, AVR_SREG_T) ? (R(d5) | bit) : (R(d5) & ~bit);
            break;
        }
        case 1: set_flag(s, AVR_SREG_T, R(d5) & (1u << (w & 7))); break;   /* BST */
        case 2: if(!(R(d5) & (1u << (w & 7)))) { skip(s, bus); } break;  /* SBRC */
        case 3: if(R(d5) & (1u << (w & 7))) { skip(s, bus); } break;     /* SBRS */
        }
        break;
    default:
        goto undef;
    }
done:
    return ev;
undef:
    s->pc = start;
    return AVR_EV_UNDEF;
}
