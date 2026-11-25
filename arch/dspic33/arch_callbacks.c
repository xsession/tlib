/*
 * dsPIC callbacks into C# — default (weak) implementations.
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include "callbacks.h"
#include "arch_callbacks.h"

DEFAULT_VOID_HANDLER0(void tlib_on_cpu_halted)
DEFAULT_VOID_HANDLER0(void tlib_on_cpu_power_down)
DEFAULT_VOID_HANDLER1(void tlib_dspic_reset_request, int32_t reason)
DEFAULT_VOID_HANDLER0(void tlib_dspic_clrwdt)
DEFAULT_VOID_HANDLER0(void tlib_dspic_wake)
DEFAULT_VOID_HANDLER3(void tlib_dspic_table_write, uint32_t address, uint32_t value, int32_t flags)
