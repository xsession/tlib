/*
 * C2000 callbacks into C# — default (weak) implementations.
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include "callbacks.h"
#include "arch_callbacks.h"

DEFAULT_VOID_HANDLER0(void tlib_on_cpu_halted)
DEFAULT_VOID_HANDLER0(void tlib_on_cpu_power_down)
DEFAULT_VOID_HANDLER0(void tlib_c2000_wake)
DEFAULT_INT_HANDLER1(int32_t tlib_c2000_vector, int32_t vec)
DEFAULT_VOID_HANDLER1(void tlib_c2000_estop, int32_t which)
DEFAULT_VOID_HANDLER1(void tlib_c2000_iack, int32_t value)
DEFAULT_VOID_HANDLER0(void tlib_c2000_reset_request)
