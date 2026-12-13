/*
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <string.h>

#include "mcs51_core.h"

#define EV_INHIBIT 0x02u
#define EV_UNDEF   0x04u

#define C_  0x80u
#define AC_ 0x40u
#define OV_ 0x04u

static const uint8_t lengths[256] = {
    1, 2, 3, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,  3, 2, 3, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    3, 2, 1, 1, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,  3, 2, 1, 1, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    2, 2, 2, 3, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,  2, 2, 2, 3, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    2, 2, 2, 3, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,  2, 2, 2, 1, 2, 3, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2,
    2, 2, 2, 1, 1, 3, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2,  3, 2, 2, 1, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    2, 2, 2, 1, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2,  2, 2, 2, 1, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3,
    2, 2, 2, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,  2, 2, 2, 1, 1, 3, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2,
    1, 2, 1, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,  1, 2, 1, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
};

uint32_t mcs51_dptr(mcs51_state *s)
{
    return s->dptr[s->dual && (s->auxr1 & 1)];
}

void mcs51_set_dptr(mcs51_state *s, uint32_t value)
{
    s->dptr[s->dual && (s->auxr1 & 1)] = value & 0xFFFF;
}

static uint32_t psw(mcs51_state *s)
{
    return (s->psw & 0xFE) | (__builtin_popcount(s->a & 0xFF) & 1);
}

/* registers inside the core; returns 0 for others */
static int own_sfr(mcs51_state *s, uint32_t a, uint32_t *v)
{
    switch(a) {
    case 0x81: *v = s->sp; return 1;
    case 0x82: *v = s->dptr[0] & 0xFF; return 1;
    case 0x83: *v = s->dptr[0] >> 8; return 1;
    case 0xD0: *v = psw(s); return 1;
    case 0xE0: *v = s->a; return 1;
    case 0xF0: *v = s->b; return 1;
    }
    if(s->dual) {
        switch(a) {
        case 0x84: *v = s->dptr[1] & 0xFF; return 1;
        case 0x85: *v = s->dptr[1] >> 8; return 1;
        case 0xA2: *v = s->auxr1; return 1;
        }
    }
    return 0;
}

static int set_own_sfr(mcs51_state *s, uint32_t a, uint32_t v)
{
    v &= 0xFF;
    switch(a) {
    case 0x81: s->sp = v; return 1;
    case 0x82: s->dptr[0] = (s->dptr[0] & 0xFF00) | v; return 1;
    case 0x83: s->dptr[0] = (s->dptr[0] & 0xFF) | v << 8; return 1;
    case 0xD0: s->psw = v; return 1;
    case 0xE0: s->a = v; return 1;
    case 0xF0: s->b = v; return 1;
    }
    if(s->dual) {
        switch(a) {
        case 0x84: s->dptr[1] = (s->dptr[1] & 0xFF00) | v; return 1;
        case 0x85: s->dptr[1] = (s->dptr[1] & 0xFF) | v << 8; return 1;
        case 0xA2: s->auxr1 = v & 1; return 1;
        }
    }
    return 0;
}

static uint32_t read_direct(mcs51_state *s, uint32_t a, uint32_t base)
{
    uint32_t v;
    if(a < 0x80) {
        return s->ram[a];
    }
    return own_sfr(s, a, &v) ? v : core_bus_read(base + a) & 0xFF;
}

static uint32_t get(mcs51_state *s, uint32_t a)
{
    return read_direct(s, a, MCS51_SFR_BASE);
}

/* ports: the output latch, not the pins */
static uint32_t get_latch(mcs51_state *s, uint32_t a)
{
    return read_direct(s, a, MCS51_LATCH_BASE);
}

static void put(mcs51_state *s, uint32_t a, uint32_t v)
{
    if(a < 0x80) {
        s->ram[a] = v;
    } else if(!set_own_sfr(s, a, v)) {
        if(a == 0xA8 || a == 0xB8) {
            s->events |= EV_INHIBIT;        /* IE, IP: one more instruction before an interrupt */
        }
        core_bus_write(MCS51_SFR_BASE + a, v & 0xFF);
    }
}

static uint32_t bit_address(uint32_t bit)
{
    return bit < 0x80 ? 0x20 + (bit >> 3) : bit & 0xF8;
}

static uint32_t get_bit(mcs51_state *s, uint32_t bit)
{
    return get(s, bit_address(bit)) >> (bit & 7) & 1;
}

static void put_bit(mcs51_state *s, uint32_t bit, uint32_t value)
{
    uint32_t a = bit_address(bit), m = 1u << (bit & 7), v = get_latch(s, a);
    put(s, a, value ? v | m : v & ~m);
}

static uint8_t *reg(mcs51_state *s, uint32_t n)
{
    return &s->ram[(s->psw & 0x18) + n];
}

static void push(mcs51_state *s, uint32_t v)
{
    s->sp = (s->sp + 1) & 0xFF;
    s->ram[s->sp] = v;
}

static uint32_t pop(mcs51_state *s)
{
    uint32_t v = s->ram[s->sp];
    s->sp = (s->sp - 1) & 0xFF;
    return v;
}

static void carry(mcs51_state *s, uint32_t c)
{
    s->psw = c ? s->psw | C_ : s->psw & ~C_;
}

static void add(mcs51_state *s, uint32_t v, uint32_t c)
{
    uint32_t r = s->a + v + c;
    uint32_t h = (s->a & 15) + (v & 15) + c;
    uint32_t o = ~(s->a ^ v) & (s->a ^ r) & 0x80;
    s->psw = (s->psw & ~(C_ | AC_ | OV_)) | (r > 0xFF ? C_ : 0) | (h > 15 ? AC_ : 0) | (o ? OV_ : 0);
    s->a = r & 0xFF;
}

static void subtract(mcs51_state *s, uint32_t v)
{
    uint32_t c = s->psw >> 7 & 1;
    uint32_t r = s->a - v - c;
    uint32_t o = (s->a ^ v) & (s->a ^ r) & 0x80;
    s->psw = (s->psw & ~(C_ | AC_ | OV_)) | (r & 0x100 ? C_ : 0) | ((s->a & 15) < (v & 15) + c ? AC_ : 0) | (o ? OV_ : 0);
    s->a = r & 0xFF;
}

/* the operand of the columns 5 (direct), 6, 7 (@Ri), 8-F (Rn) */
static uint32_t operand(mcs51_state *s, uint32_t op, uint32_t direct)
{
    uint32_t n = op & 15;
    return n >= 8 ? *reg(s, n - 8) : n >= 6 ? s->ram[*reg(s, n - 6)] : get(s, direct);
}

static void jump(mcs51_state *s, uint32_t offset)
{
    s->pc = (s->pc + (int8_t)offset) & 0xFFFF;
}

static void call(mcs51_state *s, uint32_t target)
{
    push(s, s->pc & 0xFF);
    push(s, s->pc >> 8);
    s->pc = target;
}

static void execute(mcs51_state *s, uint32_t op, uint32_t b1, uint32_t b2)
{
    uint32_t v;
    uint8_t *cell = (op & 15) >= 8 ? reg(s, op & 7) : &s->ram[*reg(s, op & 1)];
    if((op & 15) == 1) {                        /* AJMP, ACALL */
        s->cycles = 2;
        v = (s->pc & 0xF800) | (op & 0xE0) << 3 | b1;
        if(op & 0x10) {
            call(s, v);
        } else {
            s->pc = v;
        }
        return;
    }
    if((op & 15) >= 5) {                        /* the regular columns */
        switch(op >> 4) {
        case 0x0:
        case 0x1:
            if((op & 15) == 5) {
                put(s, b1, get_latch(s, b1) + (op & 0x10 ? -1 : 1));
            } else {
                *cell += op & 0x10 ? -1 : 1;
            }
            return;
        case 0x2: add(s, operand(s, op, b1), 0); return;
        case 0x3: add(s, operand(s, op, b1), s->psw >> 7 & 1); return;
        case 0x4: s->a |= operand(s, op, b1); return;
        case 0x5: s->a &= operand(s, op, b1); return;
        case 0x6: s->a ^= operand(s, op, b1); return;
        case 0x7:                               /* MOV x,#data */
            if((op & 15) == 5) {
                s->cycles = 2;
                put(s, b1, b2);
            } else {
                *cell = b1;
            }
            return;
        case 0x8:                               /* MOV direct,x */
            s->cycles = 2;
            if((op & 15) == 5) {
                put(s, b2, get(s, b1));
            } else {
                put(s, b1, *cell);
            }
            return;
        case 0x9: subtract(s, operand(s, op, b1)); return;
        case 0xA:                               /* MOV x,direct */
            if((op & 15) == 5) {
                s->events |= EV_UNDEF;
                return;
            }
            s->cycles = 2;
            *cell = get(s, b1);
            return;
        case 0xB:                               /* CJNE */
            s->cycles = 2;
            if((op & 15) == 5) {
                v = get(s, b1);
                carry(s, s->a < v);
                if(s->a != v) {
                    jump(s, b2);
                }
            } else {
                v = *cell;
                carry(s, v < b1);
                if(v != b1) {
                    jump(s, b2);
                }
            }
            return;
        case 0xC:                               /* XCH */
            if((op & 15) == 5) {
                v = get_latch(s, b1);
                put(s, b1, s->a);
                s->a = v;
            } else {
                v = *cell;
                *cell = s->a;
                s->a = v;
            }
            return;
        case 0xD:
            if((op & 15) == 6 || (op & 15) == 7) {      /* XCHD */
                v = *cell;
                *cell = (v & 0xF0) | (s->a & 15);
                s->a = (s->a & 0xF0) | (v & 15);
                return;
            }
            s->cycles = 2;                      /* DJNZ */
            if((op & 15) == 5) {
                v = (get_latch(s, b1) - 1) & 0xFF;
                put(s, b1, v);
                if(v) {
                    jump(s, b2);
                }
            } else if(--*cell) {
                jump(s, b1);
            }
            return;
        case 0xE: s->a = operand(s, op, b1); return;
        default:                                /* MOV x,A */
            if((op & 15) == 5) {
                put(s, b1, s->a);
            } else {
                *cell = s->a;
            }
            return;
        }
    }
    uint32_t c = s->psw >> 7 & 1;
    switch(op) {
    case 0x00: return;
    case 0x02: s->cycles = 2; s->pc = b1 << 8 | b2; return;
    case 0x12: s->cycles = 2; call(s, b1 << 8 | b2); return;
    case 0x22:
    case 0x32:
        s->cycles = 2;
        v = pop(s) << 8;
        s->pc = v | pop(s);
        if(op == 0x32) {
            s->events |= EV_INHIBIT | MCS51_EV_RETI;
        }
        return;
    case 0x03: s->a = (s->a >> 1 | s->a << 7) & 0xFF; return;
    case 0x13: carry(s, s->a & 1); s->a = s->a >> 1 | c << 7; return;
    case 0x23: s->a = (s->a << 1 | s->a >> 7) & 0xFF; return;
    case 0x33: carry(s, s->a & 0x80); s->a = (s->a << 1 | c) & 0xFF; return;
    case 0x04: s->a = (s->a + 1) & 0xFF; return;
    case 0x14: s->a = (s->a - 1) & 0xFF; return;
    case 0x24: add(s, b1, 0); return;
    case 0x34: add(s, b1, c); return;
    case 0x44: s->a |= b1; return;
    case 0x54: s->a &= b1; return;
    case 0x64: s->a ^= b1; return;
    case 0x74: s->a = b1; return;
    case 0x94: subtract(s, b1); return;
    case 0x42: put(s, b1, get_latch(s, b1) | s->a); return;
    case 0x52: put(s, b1, get_latch(s, b1) & s->a); return;
    case 0x62: put(s, b1, get_latch(s, b1) ^ s->a); return;
    case 0x43: s->cycles = 2; put(s, b1, get_latch(s, b1) | b2); return;
    case 0x53: s->cycles = 2; put(s, b1, get_latch(s, b1) & b2); return;
    case 0x63: s->cycles = 2; put(s, b1, get_latch(s, b1) ^ b2); return;
    case 0x10:                                  /* JBC */
        s->cycles = 2;
        if(get_latch(s, bit_address(b1)) >> (b1 & 7) & 1) {
            put_bit(s, b1, 0);
            jump(s, b2);
        }
        return;
    case 0x20: s->cycles = 2; if(get_bit(s, b1)) { jump(s, b2); } return;
    case 0x30: s->cycles = 2; if(!get_bit(s, b1)) { jump(s, b2); } return;
    case 0x40: s->cycles = 2; if(c) { jump(s, b1); } return;
    case 0x50: s->cycles = 2; if(!c) { jump(s, b1); } return;
    case 0x60: s->cycles = 2; if(!s->a) { jump(s, b1); } return;
    case 0x70: s->cycles = 2; if(s->a) { jump(s, b1); } return;
    case 0x80: s->cycles = 2; jump(s, b1); return;
    case 0x73: s->cycles = 2; s->pc = (s->a + mcs51_dptr(s)) & 0xFFFF; return;
    case 0x83: s->cycles = 2; s->a = core_fetch8((s->a + s->pc) & 0xFFFF) & 0xFF; return;
    case 0x93: s->cycles = 2; s->a = core_fetch8((s->a + mcs51_dptr(s)) & 0xFFFF) & 0xFF; return;
    case 0x72: s->cycles = 2; carry(s, c | get_bit(s, b1)); return;
    case 0xA0: s->cycles = 2; carry(s, c | !get_bit(s, b1)); return;
    case 0x82: s->cycles = 2; carry(s, c & get_bit(s, b1)); return;
    case 0xB0: s->cycles = 2; carry(s, c & !get_bit(s, b1)); return;
    case 0x92: s->cycles = 2; put_bit(s, b1, c); return;
    case 0xA2: carry(s, get_bit(s, b1)); return;
    case 0xB2: put_bit(s, b1, !(get_latch(s, bit_address(b1)) >> (b1 & 7) & 1)); return;
    case 0xC2: put_bit(s, b1, 0); return;
    case 0xD2: put_bit(s, b1, 1); return;
    case 0xB3: carry(s, !c); return;
    case 0xC3: carry(s, 0); return;
    case 0xD3: carry(s, 1); return;
    case 0x84:                                  /* DIV AB */
        s->cycles = 4;
        s->psw &= ~(C_ | OV_);
        if(s->b) {
            v = s->a / s->b;
            s->b = s->a % s->b;
            s->a = v;
        } else {
            s->psw |= OV_;
        }
        return;
    case 0xA4:                                  /* MUL AB */
        s->cycles = 4;
        v = s->a * s->b;
        s->psw = (s->psw & ~(C_ | OV_)) | (v > 0xFF ? OV_ : 0);
        s->a = v & 0xFF;
        s->b = v >> 8;
        return;
    case 0x90: s->cycles = 2; mcs51_set_dptr(s, b1 << 8 | b2); return;
    case 0xA3: s->cycles = 2; mcs51_set_dptr(s, mcs51_dptr(s) + 1); return;
    case 0xB4:
        s->cycles = 2;
        carry(s, s->a < b1);
        if(s->a != b1) {
            jump(s, b2);
        }
        return;
    case 0xC0: s->cycles = 2; v = get(s, b1); push(s, v); return;
    case 0xD0: s->cycles = 2; v = pop(s); put(s, b1, v); return;
    case 0xC4: s->a = (s->a >> 4 | s->a << 4) & 0xFF; return;
    case 0xD4:                                  /* DA A */
        v = s->a;
        if((v & 15) > 9 || (s->psw & AC_)) {
            v += 6;
        }
        if(v > 0xFF) {
            s->psw |= C_;
        }
        if((v >> 4 & 0x1F) > 9 || (s->psw & C_)) {
            v += 0x60;
        }
        if(v > 0xFF) {
            s->psw |= C_;
        }
        s->a = v & 0xFF;
        return;
    case 0xE4: s->a = 0; return;
    case 0xF4: s->a ^= 0xFF; return;
    case 0xE0: s->cycles = 2; s->a = core_bus_read(MCS51_XDATA_BASE + mcs51_dptr(s)) & 0xFF; return;
    case 0xF0: s->cycles = 2; core_bus_write(MCS51_XDATA_BASE + mcs51_dptr(s), s->a); return;
    case 0xE2:
    case 0xE3: s->cycles = 2; s->a = core_bus_read(MCS51_XDATA_BASE + (get_latch(s, 0xA0) << 8 | *reg(s, op & 1))) & 0xFF; return;
    case 0xF2:
    case 0xF3: s->cycles = 2; core_bus_write(MCS51_XDATA_BASE + (get_latch(s, 0xA0) << 8 | *reg(s, op & 1)), s->a); return;
    default: s->events |= EV_UNDEF; return;
    }
}

void core_init(mcs51_state *s, const char *model)
{
    (void)model;
    memset(s, 0, sizeof(*s));
}

void core_reset(mcs51_state *s)
{
    s->a = s->b = s->psw = s->auxr1 = 0;
    s->sp = 7;
    s->dptr[0] = s->dptr[1] = 0;
}

uint32_t core_execute(mcs51_state *s, uint32_t pc, uint32_t *next, uint32_t *cycles)
{
    uint32_t op = core_fetch8(pc) & 0xFF, length = lengths[op];
    uint32_t b1 = length > 1 ? core_fetch8((pc + 1) & 0xFFFF) & 0xFF : 0;
    uint32_t b2 = length > 2 ? core_fetch8((pc + 2) & 0xFFFF) & 0xFF : 0;
    s->opcode = op;
    s->cycles = 1;
    s->events = 0;
    s->pc = (pc + length) & 0xFFFF;
    execute(s, op, b1, b2);
    *next = s->pc;
    *cycles = s->cycles;
    return s->events;
}

int core_length(uint32_t pc, int *ends)
{
    uint32_t op = core_fetch8(pc) & 0xFF;
    *ends = (op & 15) == 1 || op == 0x02 || op == 0x12 || op == 0x22 || op == 0x32 || op == 0x73 || op == 0x80;
    return lengths[op];
}

int core_interrupt(mcs51_state *s, int vector, uint32_t level, uint32_t pc, uint32_t *next, uint32_t *cycles)
{
    (void)level;
    s->pc = pc;
    call(s, vector);
    *next = s->pc;
    *cycles = 2;
    return 1;
}

/* 0-0xFF: internal RAM; 0x180-0x1FF: registers of the core */
uint32_t core_peek(mcs51_state *s, uint32_t address)
{
    uint32_t v = 0;
    if(address < 0x100) {
        return s->ram[address];
    }
    own_sfr(s, address & 0xFF, &v);
    return v;
}

void core_poke(mcs51_state *s, uint32_t address, uint32_t value)
{
    if(address < 0x100) {
        s->ram[address] = value;
    } else {
        set_own_sfr(s, address & 0xFF, value);
    }
}

void core_set_option(mcs51_state *s, uint32_t key, uint32_t value)
{
    if(key == 0) {
        s->dual = value;
    }
}
