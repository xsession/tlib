#pragma once

/*
 * dsPIC callbacks into C#.
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */

#include <stdint.h>

/* PWRSAV #1 (Idle): the CPU stops, peripherals keep running. */
void tlib_on_cpu_halted(void);
/* PWRSAV #0 (Sleep): the CPU and the system clock stop. */
void tlib_on_cpu_power_down(void);

/* Reset requested by the CPU: 0 RESET instruction (RCON.SWR), 1 illegal opcode (RCON.IOPUWR),
 * 2 trap conflict (RCON.TRAPR). The CPU waits (WFI) until the machine resets it. */
#define DSPIC_RESET_SOFTWARE 0
#define DSPIC_RESET_ILLEGAL  1
#define DSPIC_RESET_TRAP     2
void tlib_dspic_reset_request(int32_t reason);

/* The CPU left Sleep/Idle (first instruction or interrupt after PWRSAV). */
void tlib_dspic_wake(void);

/* CLRWDT executed. */
void tlib_dspic_clrwdt(void);

/* Table write (TBLWTL/TBLWTH) to program space at ISA address `address`: the NVM write
 * latches, or the data EEPROM. flags bit 0: high word (TBLWTH), bit 1: byte write. */
void tlib_dspic_table_write(uint32_t address, uint32_t value, int32_t flags);
