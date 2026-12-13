/*
 * Interpreter for the Microchip PIC18 (16-bit instructions, 4 KB of data memory), with the extended instruction set.
 * Independent of tlib, so that it can be compared with other simulators natively.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#pragma once

#include <stdint.h>

#define PIC18_DATA_BASE   0xA00000u /* bus address of data address 0 */
#define PIC18_TABLE_WRITE 0xA01000u /* TBLWT writes TABLAT here */

#define PIC18_C  0x01
#define PIC18_DC 0x02
#define PIC18_Z  0x04
#define PIC18_OV 0x08
#define PIC18_N  0x10

#define PIC18_EV_CLRWDT 0x100u
#define PIC18_EV_RETFIE 0x200u
#define PIC18_EV_RESET  0x400u
#define PIC18_EV_STKOVF 0x800u
#define PIC18_EV_STKUNF 0x1000u
#define PIC18_EV_SLEEP  0x2000u

#define PIC18_MAP_BUS  0x8000u
#define PIC18_MAP_NONE 0x4000u

typedef struct pic18_state {
    uint32_t access_split;      /* 0x80 or 0x60: the access bank's addresses below it are RAM */
    uint32_t extended;          /* XINST */
    uint32_t w, status, bsr, pclath, pclatu, prod, tblptr, tablat;
    uint32_t fsr[3];
    uint32_t stkptr;            /* STKFUL, STKUNF, depth */
    uint32_t stack[32];         /* byte addresses */
    uint32_t ws, statuss, bsrs; /* fast register stack */

    uint32_t pc;                /* byte address */
    uint32_t opcode;
    uint32_t cycles, events, sets_flags;
    uint16_t map[0x1000];
    uint8_t ram[0x1000];
} pic18_state;

#define CORE_STATE pic18_state
#define CORE_RESET_PC(s) 0

uint32_t core_bus_read(uint32_t address);
void core_bus_write(uint32_t address, uint32_t value);
uint32_t core_fetch(uint32_t address);
uint32_t core_fetch8(uint32_t address);
