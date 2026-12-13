/*
 * CPU32 callbacks into C# - default (weak) implementations.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include "callbacks.h"
#include "arch_callbacks.h"

DEFAULT_VOID_HANDLER0(void tlib_on_cpu_halted)
DEFAULT_VOID_HANDLER1(void tlib_cpu32_stopped, int32_t lowPower)
DEFAULT_INT_HANDLER1(int32_t tlib_cpu32_acknowledge, int32_t level)
DEFAULT_VOID_HANDLER0(void tlib_cpu32_reset_instruction)
DEFAULT_VOID_HANDLER2(void tlib_cpu32_control_register, uint32_t reg, uint32_t value)
