/*
 * TMS320C28x CPU core (with the FPU32 and VCU-I extensions): an instruction-set
 * interpreter with memory callbacks.
 *
 * Self-contained (no tlib dependencies), so the same files run inside Renode's tlib
 * glue and natively in the decoder and CPU tests (tools/c2000).
 *
 * Addresses are 16-bit word addresses (program and data share one 22-bit space on the
 * F2806x); 32-bit accesses are aligned down to an even address, least significant word
 * first. The glue maps word address a to bus byte address 2a.
 *
 * References: TMS320C28x CPU and Instruction Set Reference Guide (SPRU430F),
 * TMS320C28x Extended Instruction Sets (SPRUHS1C: FPU chapter 1, VCU chapter 3).
 * Encodings are generated from the tools/c2000/isa scripts and checked against TI's
 * disassembler (dis2000).
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#pragma once

#include <stdint.h>

#include "c28x_ops.h"

/* ---------------------------------------------------------------- status registers */
/* ST0 */
#define C28_ST0_SXM   (1u << 0)
#define C28_ST0_OVM   (1u << 1)
#define C28_ST0_TC    (1u << 2)
#define C28_ST0_C     (1u << 3)
#define C28_ST0_Z     (1u << 4)
#define C28_ST0_N     (1u << 5)
#define C28_ST0_V     (1u << 6)
#define C28_ST0_PM_SHIFT 7
#define C28_ST0_PM    (7u << 7)
#define C28_ST0_OVC_SHIFT 10
#define C28_ST0_OVC   (0x3Fu << 10)
/* ST1 */
#define C28_ST1_INTM     (1u << 0)
#define C28_ST1_DBGM     (1u << 1)
#define C28_ST1_PAGE0    (1u << 2)
#define C28_ST1_VMAP     (1u << 3)
#define C28_ST1_SPA      (1u << 4)
#define C28_ST1_LOOP     (1u << 5)
#define C28_ST1_EALLOW   (1u << 6)
#define C28_ST1_IDLESTAT (1u << 7)
#define C28_ST1_AMODE    (1u << 8)
#define C28_ST1_OBJMODE  (1u << 9)
#define C28_ST1_M0M1MAP  (1u << 11)
#define C28_ST1_XF       (1u << 12)
#define C28_ST1_ARP_SHIFT 13
#define C28_ST1_ARP      (7u << 13)

/* FPU STF */
#define C28_STF_LVF   (1u << 0)
#define C28_STF_LUF   (1u << 1)
#define C28_STF_NF    (1u << 2)
#define C28_STF_ZF    (1u << 3)
#define C28_STF_NI    (1u << 4)
#define C28_STF_ZI    (1u << 5)
#define C28_STF_TF    (1u << 6)
#define C28_STF_RND32 (1u << 9)
#define C28_STF_SHDWS (1u << 31)

/* Step results (bit flags) */
#define C28_EV_IDLE    (1u << 0)   /* IDLE executed: wait for an interrupt */
#define C28_EV_RESET   (1u << 1)   /* RESET instruction (not on F2806x: undefined) */
#define C28_EV_BREAK   (1u << 2)   /* ESTOP0/ESTOP1 (software breakpoint) */
#define C28_EV_ILLEGAL (1u << 3)   /* illegal instruction: ITRAP taken */
#define C28_EV_BRANCH  (1u << 4)   /* control flow left the sequential path */
#define C28_EV_INTR    (1u << 5)   /* an interrupt or trap was taken */
#define C28_EV_IACK    (1u << 7)   /* IACK #16bit executed (the operand is in iack) */
#define C28_EV_REPEAT  (1u << 6)   /* RPT/RPTB in progress: the same instruction runs again */

/* Interrupt vector numbers (vector table entry, 2 words each) */
#define C28_VEC_RESET   0
#define C28_VEC_INT1    1          /* INT1..INT14: 1..14 */
#define C28_VEC_DLOGINT 15
#define C28_VEC_RTOSINT 16
#define C28_VEC_EMUINT  17
#define C28_VEC_NMI     18
#define C28_VEC_ILLEGAL 19
#define C28_VEC_USER1   20         /* USER1..USER12: 20..31 */

typedef struct c28_bus {
    void *ctx;
    uint16_t (*rd16)(void *ctx, uint32_t addr);
    void     (*wr16)(void *ctx, uint32_t addr, uint16_t value);
    uint32_t (*rd32)(void *ctx, uint32_t addr);               /* addr even */
    void     (*wr32)(void *ctx, uint32_t addr, uint32_t value);
    uint16_t (*fetch)(void *ctx, uint32_t addr);              /* program word */
    /* Interrupt acknowledge: the CPU takes vector `vec` (1..14 INT1..INT14, 18 NMI, ...);
     * returns the 22-bit vector address. NULL: read the vector table at 0x000D00 (VMAP=1
     * and ENPIE) or the boot ROM table at 0x3FFFC0. */
    uint32_t (*vector)(void *ctx, int vec);
    /* I/O space (IN, OUT, UOUT) */
    uint16_t (*io_rd)(void *ctx, uint32_t addr);
    void     (*io_wr)(void *ctx, uint32_t addr, uint16_t value);
} c28_bus;

typedef struct c28_state {
    /* C28x */
    uint32_t acc, p, xt;
    uint32_t xar[8];
    uint16_t sp, dp, st0, st1, ier, ifr, dbgier;
    uint32_t pc, rpc;
    /* repeat: RPT count still to run for the instruction at rpt_pc (-1: none) */
    int32_t  rptc;
    uint32_t rpt_pc;
    uint32_t rpt_ptr;          /* shadow pointer for repeated PREAD/XPREAD/MAC/etc. */
    uint8_t  rpt_first;        /* first iteration of the repeated instruction */
    /* FPU32 */
    uint32_t rh[8];
    uint32_t stf;
    uint32_t rb;               /* repeat block register: RAS/RA/RSIZE/RE/RC */
    uint32_t rb_start;         /* repeat block start (word address) */
    uint32_t shadow_rh[8], shadow_stf, shadow_rb;
    /* VCU-I */
    uint32_t vr[9];            /* VR0..VR8 */
    uint32_t vt[2];            /* VT0, VT1 */
    uint32_t vstatus;
    uint32_t vcrc;
    uint32_t vsm;              /* VSM1:VSM0 (VCU-I: not used, reads 0) */
    /* features */
    uint8_t  has_fpu, has_vcu, has_tmu;
    uint16_t iack;                  /* operand of the last IACK */
    /* interrupt lines (bit n-1 = INTn) are latched into IFR by c28_raise() */
    uint32_t cycles;           /* cycles used by the last step */
    uint16_t last_w1, last_w2;
} c28_state;

/* ---------------------------------------------------------------- decoder */
typedef struct c28_run { uint8_t word, lsb, width; } c28_run;
typedef struct c28_field { char name; uint8_t nruns; c28_run run[2]; } c28_field;
typedef struct c28_entry {
    uint16_t m1, v1, m2, v2;
    uint8_t  words;
    uint16_t op;
    const char *fmt;
    uint8_t  nfields;
    c28_field field[6];
} c28_entry;

typedef struct c28_insn {
    uint16_t op;
    uint8_t  words;
    uint16_t w1, w2;
    const c28_entry *entry;
    uint32_t f[26];            /* field values by letter ('A'..'Z'), only those of the entry */
} c28_insn;

#define C28_F(d, ch) ((d)->f[(ch) - 'A'])

void c28_decoder_init(void);
/* Decode the instruction words; returns the length in words, 0 if illegal. */
int  c28_decode(uint16_t w1, uint16_t w2, c28_insn *d);
/* Disassemble a decoded instruction (dis2000 style); amode selects the loc16 syntax. */
void c28_disassemble(const c28_insn *d, int amode, char *buf, int size);
/* Words of the instruction at `pc` without executing it (for the translator). */
int  c28_insn_words(uint16_t w1);

/* ---------------------------------------------------------------- execution */
void c28_reset(c28_state *s);
/* Execute one instruction (one iteration of RPT). Returns C28_EV_* flags. */
uint32_t c28_step(c28_state *s, const c28_bus *bus);
/* Latch interrupt flags (IFR |= mask) and NMI. */
void c28_raise(c28_state *s, uint16_t ifr_mask);
/* Take the highest-priority enabled interrupt if possible. Returns 1 if taken. */
int  c28_interrupt(c28_state *s, const c28_bus *bus);
int  c28_take_nmi(c28_state *s, const c28_bus *bus);
/* Interrupts can be taken (INTM clear, not inside RPT). */
int  c28_interruptible(const c28_state *s);
