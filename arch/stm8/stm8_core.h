/*
 * Interpreter for the STM8 (programming manual PM0044). Independent of tlib, so that it can be compared with other
 * simulators natively.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#pragma once

#include <stdint.h>

#define STM8_NVM_WRITE 0x800000u    /* + address: where writes to EEPROM, option bytes and flash go */

#define STM8_C  0x01u
#define STM8_Z  0x02u
#define STM8_N  0x04u
#define STM8_I0 0x08u
#define STM8_H  0x10u
#define STM8_I1 0x20u
#define STM8_V  0x80u

/* events, beside those of interp8/cpu_state.h */
#define STM8_EV_WFI  0x100u
#define STM8_EV_HALT 0x200u
#define STM8_EV_WFE  0x400u
#define STM8_EV_IRET 0x800u

typedef struct stm8_state {
    uint32_t a, x, y, sp, cc;
    uint32_t pc, opcode, cycles, events;
    uint32_t ram_size, stack_top, interrupt_line;
} stm8_state;

#define CORE_STATE stm8_state
#define CORE_RESET_PC(s) 0x8000u    /* the INT instruction there leads to the program */

/* the surroundings */
uint32_t core_bus_read(uint32_t address);
void core_bus_write(uint32_t address, uint32_t value);
uint32_t core_fetch8(uint32_t address);
uint32_t core_ram_read(uint32_t address);      /* below ram_size (option 0): memory without side effects */
void core_ram_write(uint32_t address, uint32_t value);

/* the interface of interp8 */
void core_init(stm8_state *s, const char *model);
void core_reset(stm8_state *s);
uint32_t core_execute(stm8_state *s, uint32_t pc, uint32_t *next, uint32_t *cycles);
int core_length(uint32_t pc, int *ends);
int core_interrupt(stm8_state *s, int vector, uint32_t level, uint32_t pc, uint32_t *next, uint32_t *cycles);
uint32_t core_peek(stm8_state *s, uint32_t address);
void core_poke(stm8_state *s, uint32_t address, uint32_t value);
void core_set_option(stm8_state *s, uint32_t key, uint32_t value);
