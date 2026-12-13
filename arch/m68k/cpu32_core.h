/*
 * Motorola CPU32 (MC68331/68332/68340...) instruction interpreter, written from the CPU32 Reference Manual
 * (CPU32RM/AD). Independent of tlib: the host supplies the bus callbacks and takes the interrupts.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#pragma once

#include <stdint.h>

#define CPU32_SR_C  0x0001
#define CPU32_SR_V  0x0002
#define CPU32_SR_Z  0x0004
#define CPU32_SR_N  0x0008
#define CPU32_SR_X  0x0010
#define CPU32_SR_I  0x0700
#define CPU32_SR_S  0x2000
#define CPU32_SR_T0 0x4000
#define CPU32_SR_T1 0x8000
#define CPU32_SR_MASK 0xE71F    /* the bits that exist (no M bit on the CPU32) */

#define COLDFIRE_SR_M    0x1000     /* a program's bit, cleared by an interrupt */
#define COLDFIRE_SR_MASK 0xB71F

/* function codes */
#define CPU32_FC_USER_DATA 1
#define CPU32_FC_USER_PROG 2
#define CPU32_FC_SUP_DATA  5
#define CPU32_FC_SUP_PROG  6
#define CPU32_FC_CPU       7

/* vector numbers */
#define CPU32_VEC_BUS_ERROR     2
#define CPU32_VEC_ADDRESS_ERROR 3
#define CPU32_VEC_ILLEGAL       4
#define CPU32_VEC_ZERO_DIVIDE   5
#define CPU32_VEC_CHK           6
#define CPU32_VEC_TRAPCC        7
#define CPU32_VEC_PRIVILEGE     8
#define CPU32_VEC_TRACE         9
#define CPU32_VEC_LINE_A        10
#define CPU32_VEC_LINE_F        11
#define CPU32_VEC_FORMAT        14
#define CPU32_VEC_UNINITIALIZED 15
#define CPU32_VEC_SPURIOUS      24
#define CPU32_VEC_AUTOVECTOR    24      /* + level */
#define CPU32_VEC_TRAP          32      /* + n */

enum {
    CPU32_RUNNING = 0,
    CPU32_STOPPED,              /* STOP: waits for an interrupt or trace */
    CPU32_LPSTOPPED,            /* LPSTOP: the same, the host may stop the clocks */
    CPU32_HALTED,               /* double bus fault: only reset restarts */
};

typedef struct cpu32_bus {
    void *ctx;
    /* size 1, 2 or 4 bytes; values are big-endian numbers (bus order) */
    uint32_t (*read)(void *ctx, uint32_t address, int size, int fc);
    void (*write)(void *ctx, uint32_t address, uint32_t value, int size, int fc);
    /* RESET instruction: the RESET line is driven for 512 clocks (may be NULL) */
    void (*reset_out)(void *ctx);
    /* ColdFire: MOVEC wrote control register `reg` (may be NULL) */
    void (*control)(void *ctx, uint32_t reg, uint32_t value);
} cpu32_bus;

typedef struct cpu32_state {
    uint32_t d[8];
    uint32_t a[8];              /* a[7] is the active stack pointer */
    uint32_t osp;               /* the other one: USP in supervisor mode, SSP in user mode */
    uint32_t pc;                /* next instruction */
    uint32_t ppc;               /* the instruction being executed */
    uint32_t vbr;
    uint32_t sfc, dfc;
    uint16_t sr;
    uint16_t ir;                /* first word of the last instruction */
    int32_t state;              /* CPU32_RUNNING ... */
    int32_t last_vector;        /* the last exception the step took (vector number), -1 none */
    uint32_t instructions;
    /* ColdFire (instruction set ISA_A with MAC and hardware divide, as the MCF5206e): set after a reset */
    int32_t coldfire;
    uint32_t acc, macsr, mask;
    uint32_t cacr, acr0, acr1, rambar, mbar;
    void *jump;                 /* not state: the step's fault handler */
} cpu32_state;

/* Reset: SSP and PC from vectors 0 and 1, supervisor mode, mask 7, VBR 0. */
void cpu32_reset(cpu32_state *s, const cpu32_bus *bus);

/* Execute one instruction (with its trace exception). Returns 1 when the next instruction follows sequentially,
 * 0 after a jump, an exception, a change of SR or a stop. */
int cpu32_step(cpu32_state *s, const cpu32_bus *bus);

/* An interrupt request of `level` (1..7) is taken when level > mask or level == 7 (the host makes level 7 an edge). */
static inline int cpu32_interrupt_allowed(const cpu32_state *s, int level)
{
    return level == 7 || level > ((s->sr >> 8) & 7);
}

/* Take an interrupt of `level` with vector number `vector` (the host's IACK cycle: a device's vector,
 * CPU32_VEC_AUTOVECTOR + level, or CPU32_VEC_SPURIOUS). Ends STOP/LPSTOP. */
void cpu32_interrupt(cpu32_state *s, const cpu32_bus *bus, int level, int vector);

/* Write SR (switching stacks when S changes). */
void cpu32_set_sr(cpu32_state *s, uint16_t sr);

/* Length in bytes of the instruction at pc (for the translator); read16 reads program words. An unusual encoding
 * may get a wrong length: the caller then checks the PC after the step. */
int cpu32_length(uint16_t (*read16)(void *ctx, uint32_t address), void *ctx, uint32_t pc);
