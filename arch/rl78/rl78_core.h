/*
 * Renesas RL78 core (RL78-S2, as in the RL78/G13): decoder, interpreter and disassembler, independent of tlib.
 *
 * Address space: 20 bits. The general registers (four banks of X A C B E D L H) are RAM at 0xFFEE0-0xFFEFF
 * (bank 0 at 0xFFEF8); SP, PSW, CS, ES, PMC and MEM are the special function registers at 0xFFFF8-0xFFFFF. The core
 * keeps both itself and serves them when an instruction addresses them.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#pragma once

#include <stdint.h>

#define RL78_PSW_CY   0x01
#define RL78_PSW_ISP0 0x02
#define RL78_PSW_ISP1 0x04
#define RL78_PSW_RBS0 0x08
#define RL78_PSW_AC   0x10
#define RL78_PSW_RBS1 0x20
#define RL78_PSW_Z    0x40
#define RL78_PSW_IE   0x80

/* register numbers of an 8-bit register field and of a register pair */
enum { RL78_X, RL78_A, RL78_C, RL78_B, RL78_E, RL78_D, RL78_L, RL78_H };
enum { RL78_AX, RL78_BC, RL78_DE, RL78_HL };

typedef struct rl78_state {
    uint32_t pc;                /* 20 bits */
    uint8_t gpr[32];            /* 0xFFEE0-0xFFEFF: bank 3 at [0], bank 0 at [24] */
    uint16_t sp;
    uint8_t psw, cs, es, pmc, mem;
    uint32_t cycles;            /* clocks of the last instruction (approximate) */
} rl78_state;

typedef struct rl78_bus {
    void *ctx;
    uint8_t (*rd8)(void *ctx, uint32_t a);
    void (*wr8)(void *ctx, uint32_t a, uint8_t v);
    uint16_t (*rd16)(void *ctx, uint32_t a);            /* a is even */
    void (*wr16)(void *ctx, uint32_t a, uint16_t v);
    uint8_t (*fetch)(void *ctx, uint32_t a);
} rl78_bus;

/* operand */
enum {
    RL78_OT_NONE, RL78_OT_R8, RL78_OT_R16, RL78_OT_IMM, RL78_OT_MEM, RL78_OT_CY, RL78_OT_SP
};
/* memory addressing modes (RL78_OT_MEM) */
enum {
    RL78_MM_FIXED,              /* val: the 20-bit address (saddr, sfr) */
    RL78_MM_ABS16,              /* !addr16 (val), in ES or 0xF0000 */
    RL78_MM_DE, RL78_MM_DE_D, RL78_MM_HL, RL78_MM_HL_D, RL78_MM_HL_B, RL78_MM_HL_C,
    RL78_MM_B_W, RL78_MM_C_W, RL78_MM_BC_W,             /* word[B], word[C], word[BC] (val: word) */
    RL78_MM_SP_D,               /* [SP+byte] */
    RL78_MM_CALLT,              /* [val] in the CALLT table */
};

typedef struct rl78_operand {
    uint8_t type;
    uint8_t reg;                /* R8 / R16 number */
    uint8_t mode;               /* MEM mode */
    int8_t bit;                 /* bit number, or -1 */
    uint8_t es;                 /* ES: prefix applies */
    uint8_t sfr;                /* printed as an SFR (disassembly only) */
    uint32_t val;               /* immediate, address or displacement */
} rl78_operand;

typedef struct rl78_insn {
    uint8_t op;
    uint8_t len;
    uint8_t word;               /* 16-bit operation */
    uint8_t flags;              /* PSW flags it sets: Z, AC, CY */
    uint8_t cond;
    uint8_t cnt;                /* shift count */
    const char *name;
    rl78_operand d, s;
    uint32_t target;            /* branch target (when constant) */
} rl78_insn;

/* events of a step */
#define RL78_EV_BRANCH  0x01    /* PC is not the next instruction */
#define RL78_EV_HALT    0x02
#define RL78_EV_STOP    0x04
#define RL78_EV_BRK     0x08
#define RL78_EV_ILLEGAL 0x10
#define RL78_EV_PSW     0x20    /* PSW (IE, ISP) changed: re-check interrupts */

/* Decode the instruction at pc (with an ES: prefix, if any): its length, 0 for an invalid encoding. */
int rl78_decode(const rl78_bus *bus, uint32_t pc, rl78_insn *in);
/* Execute one instruction; returns RL78_EV_* bits. */
uint32_t rl78_step(rl78_state *s, const rl78_bus *bus);
/* Take a maskable interrupt or BRK: push PSW and PC, IE off, ISP as given (< 0 keeps it), PC from the vector. */
void rl78_interrupt(rl78_state *s, const rl78_bus *bus, uint32_t vector_address, int isp);
void rl78_reset(rl78_state *s, const rl78_bus *bus);
/* Disassemble into buf (objdump's syntax for the mnemonic). */
int rl78_disasm(const rl78_bus *bus, uint32_t pc, char *buf, int size);

/* the current bank's registers */
static inline uint8_t *rl78_regs(rl78_state *s)
{
    int bank = ((s->psw & RL78_PSW_RBS1) ? 2 : 0) | ((s->psw & RL78_PSW_RBS0) ? 1 : 0);
    return &s->gpr[24 - 8 * bank];
}

static inline uint16_t rl78_rp(rl78_state *s, int rp)
{
    uint8_t *r = rl78_regs(s);
    return (uint16_t)(r[2 * rp] | (r[2 * rp + 1] << 8));
}

static inline void rl78_set_rp(rl78_state *s, int rp, uint16_t v)
{
    uint8_t *r = rl78_regs(s);
    r[2 * rp] = (uint8_t)v;
    r[2 * rp + 1] = (uint8_t)(v >> 8);
}
