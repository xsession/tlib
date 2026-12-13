/*
 * Interpreter for Microchip's 8-bit PICs with 12-bit (baseline: PIC10F2xx, PIC12F5xx, PIC16F5x) and 14-bit
 * instructions (mid-range, and the enhanced mid-range of the PIC1xF1xxx). Independent of tlib, so that it can be
 * compared with other simulators natively.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#pragma once

#include <stdint.h>

#define PIC16_DATA_BASE 0x200000u   /* bus address of data address 0 */

#define PIC16_C  0x01
#define PIC16_DC 0x02
#define PIC16_Z  0x04
#define PIC16_PD 0x08
#define PIC16_TO 0x10

enum { PIC16_BASELINE, PIC16_MIDRANGE, PIC16_ENHANCED };

/* events, beside those of interp8/cpu_state.h */
#define PIC16_EV_CLRWDT 0x100u
#define PIC16_EV_RETFIE 0x200u
#define PIC16_EV_RESET  0x400u      /* the RESET instruction */
#define PIC16_EV_STKOVF 0x800u
#define PIC16_EV_STKUNF 0x1000u
#define PIC16_EV_SLEEP  0x2000u

/* where a data address leads: RAM inside the core by default */
#define PIC16_MAP_BUS     0x8000u   /* a peripheral register, on the bus */
#define PIC16_MAP_NONE    0x4000u   /* unimplemented: reads 0 */
#define PIC16_MAP_ADDRESS 0x3FFFu   /* the address it is the same as */

/* the baseline OPTION and TRIS registers have no address: the core writes them here */
#define PIC16_BASELINE_OPTION 0x1F00u
#define PIC16_BASELINE_TRIS   0x1F00u   /* + 5, 6, 7 */

typedef struct pic16_state {
    uint32_t variant;
    uint32_t bank_mask;         /* implemented bits of BSR; baseline: the bank bits of FSR */
    uint32_t flash_mask;        /* program words - 1 */
    uint32_t return_levels;     /* 2, 8 or 16 */
    uint32_t retfie_cycles;

    uint32_t w, status, pclath;
    uint32_t fsr[2];            /* mid-range: fsr[0], 8 bits */
    uint32_t bsr;
    uint32_t stkptr;            /* enhanced: 0x1F is empty; others: next free level */
    uint32_t stack[16];         /* word addresses */
    uint32_t s_w, s_status, s_pclath, s_fsr[2], s_bsr;      /* enhanced: shadow registers */

    uint32_t pc;                /* word address */
    uint32_t opcode;
    uint32_t cycles, events, sets_flags;
    uint16_t map[0x2000];
    uint8_t ram[0x2000];
} pic16_state;

#define CORE_STATE pic16_state
#define CORE_RESET_PC(s) 0

/* the surroundings */
uint32_t core_bus_read(uint32_t address);
void core_bus_write(uint32_t address, uint32_t value);
uint32_t core_fetch(uint32_t address);
