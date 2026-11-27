/*
 * AVR callbacks into C# — default (weak) implementations.
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include "callbacks.h"
#include "arch_callbacks.h"

DEFAULT_VOID_HANDLER1(void tlib_acknowledge_interrupt, int32_t vector)
DEFAULT_VOID_HANDLER0(void tlib_on_cpu_halted)
DEFAULT_VOID_HANDLER0(void tlib_on_cpu_power_down)
DEFAULT_VOID_HANDLER0(void tlib_avr_reti)
DEFAULT_INT_HANDLER1(int32_t tlib_avr_sleep, void)
DEFAULT_VOID_HANDLER0(void tlib_avr_wake)
DEFAULT_VOID_HANDLER0(void tlib_avr_wdr)
DEFAULT_VOID_HANDLER2(void tlib_avr_spm, uint32_t address, uint32_t data)
DEFAULT_VOID_HANDLER2(void tlib_avr_undefined, uint32_t pc, uint32_t opcode)
