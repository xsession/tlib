/*
 * dsPIC30F CPU core: an instruction-set interpreter with memory callbacks.
 *
 * Self-contained (no tlib dependencies) so the same file runs inside Renode's
 * tlib glue and natively in the differential tests against Microchip's sim30.
 *
 * Addresses: `pc` and every program address are ISA program addresses (each
 * 24-bit instruction word occupies two address units, so instructions sit at
 * even addresses). Data addresses are 16-bit byte addresses. The core
 * registers that dsPIC maps into data space (W0-W15, SPLIM, ACCx, PCL/PCH,
 * TBLPAG, PSVPAG, RCOUNT, DCOUNT, DOSTART, DOEND, SR, CORCON, MODCON,
 * XMODSRT..XBREV, DISICNT at 0x0000-0x0053, and INTCON1 at 0x0080) are served from this state;
 * everything else goes to the bus callbacks.
 *
 * Reference: dsPIC30F/33F Programmer's Reference Manual (DS70157); encodings
 * cross-checked with the XC16 v2.10 assembler (binutils pic30-opc).
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#pragma once

#include <stdint.h>

/* SR bits */
#define D30_SR_C    (1u << 0)
#define D30_SR_Z    (1u << 1)
#define D30_SR_OV   (1u << 2)
#define D30_SR_N    (1u << 3)
#define D30_SR_RA   (1u << 4)
#define D30_SR_IPL_SHIFT 5
#define D30_SR_IPL  (7u << 5)
#define D30_SR_DC   (1u << 8)
#define D30_SR_DA   (1u << 9)
#define D30_SR_SAB  (1u << 10)
#define D30_SR_OAB  (1u << 11)
#define D30_SR_SB   (1u << 12)
#define D30_SR_SA   (1u << 13)
#define D30_SR_OB   (1u << 14)
#define D30_SR_OA   (1u << 15)

/* CORCON bits */
#define D30_CORCON_IF     (1u << 0)
#define D30_CORCON_RND    (1u << 1)
#define D30_CORCON_PSV    (1u << 2)
#define D30_CORCON_IPL3   (1u << 3)
#define D30_CORCON_ACCSAT (1u << 4)
#define D30_CORCON_SATDW  (1u << 5)
#define D30_CORCON_SATB   (1u << 6)
#define D30_CORCON_SATA   (1u << 7)
#define D30_CORCON_DL     (7u << 8)
#define D30_CORCON_EDT    (1u << 11)
#define D30_CORCON_US     (1u << 12)

/* INTCON1 bits (dsPIC30F; served by the core at 0x0080) */
#define D30_INTCON1_OSCFAIL (1u << 1)
#define D30_INTCON1_STKERR  (1u << 2)
#define D30_INTCON1_ADDRERR (1u << 3)
#define D30_INTCON1_MATHERR (1u << 4)
#define D30_INTCON1_COVTE   (1u << 8)
#define D30_INTCON1_OVBTE   (1u << 9)
#define D30_INTCON1_OVATE   (1u << 10)
#define D30_INTCON1_NSTDIS  (1u << 15)
/* dsPIC33F only: trap cause bits */
#define D30_INTCON1_DMACERR  (1u << 5)
#define D30_INTCON1_DIV0ERR  (1u << 6)
#define D30_INTCON1_SFTACERR (1u << 7)
#define D30_INTCON1_COVBERR  (1u << 11)
#define D30_INTCON1_COVAERR  (1u << 12)
#define D30_INTCON1_OVBERR   (1u << 13)
#define D30_INTCON1_OVAERR   (1u << 14)

/* Traps (bit index = vector number in the IVT, address 0x000004 + 2*n) */
#define D30_TRAP_OSC    1
#define D30_TRAP_ADDR   2
#define D30_TRAP_STACK  3
#define D30_TRAP_MATH   4
#define D30_TRAP_DMA    5   /* dsPIC33F: DMA controller error */

/* Step results (bit flags) */
#define D30_EV_NONE      0u
#define D30_EV_SLEEP     (1u << 0)   /* PWRSAV #0 */
#define D30_EV_IDLE      (1u << 1)   /* PWRSAV #1 */
#define D30_EV_RESET     (1u << 2)   /* RESET instruction */
#define D30_EV_BREAK     (1u << 3)   /* BREAK instruction */
#define D30_EV_UNDEF     (1u << 4)   /* undefined/unimplemented opcode (pc not advanced) */
#define D30_EV_TRAP      (1u << 5)   /* a trap was taken */
#define D30_EV_CLRWDT    (1u << 6)   /* CLRWDT executed */

typedef struct dspic30_bus {
    void *ctx;
    uint8_t  (*rd8)(void *ctx, uint32_t addr);
    uint16_t (*rd16)(void *ctx, uint32_t addr);          /* addr even */
    void     (*wr8)(void *ctx, uint32_t addr, uint8_t value);
    void     (*wr16)(void *ctx, uint32_t addr, uint16_t value);
    uint32_t (*prog_rd)(void *ctx, uint32_t paddr);      /* 24-bit word at even program address */
    /* Table write into the program-memory write latches / EEPROM; `high` selects the upper byte. */
    void     (*prog_wr)(void *ctx, uint32_t paddr, uint16_t value, int high, int byte);
} dspic30_bus;

typedef struct dspic30_state {
    uint16_t w[16];
    uint32_t pc;            /* ISA program address of the next instruction */
    uint16_t sr;
    uint16_t corcon;
    uint16_t splim;
    uint16_t tblpag, psvpag;
    uint16_t rcount, dcount, disicnt;
    uint16_t modcon, xmodsrt, xmodend, ymodsrt, ymodend, xbrev;
    uint32_t dostart, doend;
    int64_t  acc[2];        /* 40-bit accumulators, sign-extended */
    /* DO loop nesting: dsPIC30 keeps one level of shadows */
    uint8_t  do_level;
    uint16_t dcount_sh;
    uint32_t dostart_sh, doend_sh;
    /* PUSH.S / POP.S shadow registers */
    uint16_t shadow_w[4];
    uint16_t shadow_sr;
    uint16_t intcon1;       /* INTCON1: trap enables and status (core-owned) */
    /* family: dsPIC30F (0) or dsPIC33F (1): INTCON1 bits, math-error causes, DMA trap,
     * alternate vector table base (0x84 / 0x104). Set by the glue from the CPU type. */
    uint8_t  family33f;
    /* dsPIC33E/PIC24E (family33e, implies family33f): DSRPAG/DSWPAG extended data space instead of
     * PSVPAG/CORCON.PSV, TBLPAG at 0x54, INTCON1 at `intcon1_addr` (0x8C0), 4-level DO stack, 15-bit
     * DO/REPEAT literals, CPBxx, CALL.L/GOTO.L, MUL to an accumulator, MULW, MOVPAG. */
    uint8_t  family33e;
    uint16_t dsrpag, dswpag, mstrpr;
    uint16_t intcon1_addr;
    uint16_t stack_base;    /* lowest valid stack address (RAM start): 0x0800, 0x1000 on the 33E */
    uint16_t dcount_stk[3];
    uint32_t dostart_stk[3], doend_stk[3];
    uint16_t intcon1_mask;
    uint16_t aivt_base;
    /* Y data space (MAC-class prefetches: X must lie outside it, Y inside; else address error).
     * dsPIC30F5011: 0x1000-0x17FF (set by dspic30_reset). */
    uint16_t ydata_start, ydata_end;
    uint8_t  altivt;        /* INTCON2.ALTIVT, mirrored by the interrupt controller */
    uint32_t pending_traps; /* bit n = trap vector n requested, taken by dspic30_service_traps */
    uint8_t  div_done;      /* DIV under REPEAT already computed (cleared when the repeat ends) */
    uint32_t cycles;        /* cycles used by the last step */
    uint32_t last_insn;
} dspic30_state;

void dspic30_reset(dspic30_state *s);

/* Execute one instruction (one iteration of a REPEAT). Returns D30_EV_* flags. */
uint32_t dspic30_step(dspic30_state *s, const dspic30_bus *bus);

/* Current CPU priority 0..15 (SR.IPL plus CORCON.IPL3). */
int dspic30_cpu_priority(const dspic30_state *s);

/* Vector to interrupt `irq` (IVT entry 8 + irq) at `priority` 1..7; pushes PC and SR. */
void dspic30_take_interrupt(dspic30_state *s, const dspic30_bus *bus, int irq, int priority);

/* Take the highest pending trap, if any (priority 8 + n). Returns 1 if one was taken. */
int dspic30_service_traps(dspic30_state *s, const dspic30_bus *bus);

/* Interrupts of priority 1..6 are held off while DISICNT != 0. */
static inline int dspic30_disi_active(const dspic30_state *s) { return s->disicnt != 0; }

/* Core register access in data space (exposed for debuggers and peripherals). */
int dspic30_core_read16(dspic30_state *s, uint32_t addr, uint16_t *value);
int dspic30_core_write16(dspic30_state *s, uint32_t addr, uint16_t value);
