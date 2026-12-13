/*
 * Interpreter for the 8051 family. Independent of tlib, so that it can be compared with other simulators natively.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#pragma once

#include <stdint.h>

/* bus addresses; program memory is at 0 */
#define MCS51_IRAM_BASE  0x100000u  /* only for the debugger's view: the RAM is in the core */
#define MCS51_XDATA_BASE 0x200000u
#define MCS51_SFR_BASE   0x300000u  /* + the address 0x80-0xFF */
#define MCS51_LATCH_BASE 0x300100u  /* the same registers, read by instructions that read, change and write back */

/* events, beside those of interp8/cpu_state.h */
#define MCS51_EV_RETI 0x100u

typedef struct mcs51_state {
    uint32_t dual;              /* two data pointers: 1 AT89S5x (DP1 at 0x84, AUXR1 at 0xA2) */
    uint32_t a, b, psw, sp, auxr1;
    uint32_t dptr[2];
    uint32_t pc, opcode, cycles, events;
    uint8_t ram[256];
} mcs51_state;

#define CORE_STATE mcs51_state
#define CORE_RESET_PC(s) 0

uint32_t mcs51_dptr(mcs51_state *s);
void mcs51_set_dptr(mcs51_state *s, uint32_t value);

/* the surroundings */
uint32_t core_bus_read(uint32_t address);
void core_bus_write(uint32_t address, uint32_t value);
uint32_t core_fetch8(uint32_t address);

/* the interface of interp8 */
void core_init(mcs51_state *s, const char *model);
void core_reset(mcs51_state *s);
uint32_t core_execute(mcs51_state *s, uint32_t pc, uint32_t *next, uint32_t *cycles);
int core_length(uint32_t pc, int *ends);
int core_interrupt(mcs51_state *s, int vector, uint32_t level, uint32_t pc, uint32_t *next, uint32_t *cycles);
uint32_t core_peek(mcs51_state *s, uint32_t address);
void core_poke(mcs51_state *s, uint32_t address, uint32_t value);
void core_set_option(mcs51_state *s, uint32_t key, uint32_t value);
