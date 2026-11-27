#pragma once

/*
 * AVR callbacks into C#.
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */

#include <stdint.h>

void tlib_on_cpu_halted(void);
void tlib_on_cpu_power_down(void);

/* The CPU entered interrupt vector `vector` (the peripheral may clear its flag). */
void tlib_acknowledge_interrupt(int32_t vector);
/* RETI executed (AVRxt: the interrupt controller leaves the level-0 "executing" state). */
void tlib_avr_reti(void);
/* SLEEP executed: returns 1 if sleep is enabled (SMCR.SE / SLPCTRL.SEN) and the CPU stops. */
int32_t tlib_avr_sleep(void);
/* The CPU woke up from sleep. */
void tlib_avr_wake(void);
/* WDR executed. */
void tlib_avr_wdr(void);
/* SPM: byte address (Z with RAMPZ) and R1:R0. */
void tlib_avr_spm(uint32_t address, uint32_t data);
/* Undefined opcode at `pc`. */
void tlib_avr_undefined(uint32_t pc, uint32_t opcode);
