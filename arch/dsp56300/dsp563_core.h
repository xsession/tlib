/*
 * Motorola/Freescale DSP56300 family core: a self-contained interpreter.
 *
 * Written from the DSP56300 Family Manual (DSP56300FM). The core knows nothing about Renode: memory and
 * peripherals are reached through dsp563_bus, so the same file runs in tlib and in stand-alone tests.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#ifndef DSP563_CORE_H
#define DSP563_CORE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { DSP563_P = 0, DSP563_X = 1, DSP563_Y = 2 };

typedef struct dsp563_bus {
    void *ctx;
    uint32_t (*read)(void *ctx, int space, uint32_t address);               /* 24-bit word */
    void (*write)(void *ctx, int space, uint32_t address, uint32_t value);
} dsp563_bus;

/* Status register bits */
enum {
    SR_C = 1u << 0, SR_V = 1u << 1, SR_Z = 1u << 2, SR_N = 1u << 3, SR_U = 1u << 4, SR_E = 1u << 5,
    SR_L = 1u << 6, SR_S = 1u << 7, SR_I0 = 1u << 8, SR_I1 = 1u << 9, SR_S0 = 1u << 10, SR_S1 = 1u << 11,
    SR_SC = 1u << 13, SR_DM = 1u << 14, SR_LF = 1u << 15, SR_FV = 1u << 16, SR_SA = 1u << 17,
    SR_CE = 1u << 19, SR_SM = 1u << 20, SR_RM = 1u << 21, SR_CP0 = 1u << 22, SR_CP1 = 1u << 23,
};

/* Exceptions the core raises (the embedder turns them into interrupt requests) */
enum {
    DSP563_EXC_NONE = 0,
    DSP563_EXC_ILLEGAL = 1,       /* illegal instruction, vector VBA + $04 */
    DSP563_EXC_TRAP = 2,          /* TRAP / TRAPcc, vector VBA + $08 */
    DSP563_EXC_STACK = 3,         /* stack error, vector VBA + $02 */
    DSP563_EXC_DEBUG = 4,         /* DEBUG / DEBUGcc: enter debug mode (the embedder stops) */
};

typedef struct dsp563_state {
    /* Data ALU */
    uint32_t x0, x1, y0, y1;     /* 24 bits each */
    int64_t a, b;                /* 56 bits, kept sign-extended */
    /* Address generation unit */
    uint32_t r[8], n[8], m[8];
    /* Program control unit */
    uint32_t pc, sr, omr, sp, sc, sz, la, lc, vba, ep;
    uint32_t ssh[16], ssl[16];   /* system stack, entries 1..15 used (entry 0 is below the bottom) */
    /* REP in progress: the next instruction runs rep_count times */
    uint32_t rep_pending;        /* 1: the instruction at PC is repeated */
    uint32_t rep_saved_lc;
    uint32_t halted;             /* WAIT (1) or STOP (2) until an interrupt */
    /* fast interrupt in progress: the two vector words run in place, then execution returns to irq_return */
    uint32_t irq_fast;           /* 1 while the vector words execute */
    uint32_t irq_vector;         /* P address of the first vector word */
    uint32_t irq_return;         /* the interrupted PC */
    uint32_t irq_ipl;            /* its priority level 0..3 */
    uint32_t exception;          /* DSP563_EXC_* raised by the last step */
    uint64_t cycles;
    uint64_t instructions;
} dsp563_state;

void dsp563_reset(dsp563_state *s);
/* Execute one instruction (a REP'd instruction runs all its iterations).
   Returns 1 when the PC moved to the next sequential instruction, 0 when control flow changed. */
int dsp563_step(dsp563_state *s, const dsp563_bus *bus);
/* Can an interrupt of priority level ipl (0..3) be taken now? (mask I1:I0; level 3 always) */
int dsp563_interrupt_allowed(const dsp563_state *s, int ipl);
/* Service an interrupt: run the two words at P:vector as a fast interrupt; a subroutine call among them makes it
   a long interrupt (PC and SR stacked, LF/S1:S0/SA cleared, the mask raised above ipl). Ends HALT. */
void dsp563_interrupt(dsp563_state *s, const dsp563_bus *bus, uint32_t vector, int ipl);
/* Vector offsets (from VBA) of the core's own exceptions */
uint32_t dsp563_exception_vector(int exception);
/* Number of words of the instruction at `pc` (1 or 2). */
int dsp563_length(const dsp563_bus *bus, uint32_t pc);
/* Disassembly-free name of the instruction (for traces); NULL if illegal. */
const char *dsp563_mnemonic(uint32_t op);

#ifdef __cplusplus
}
#endif
#endif
