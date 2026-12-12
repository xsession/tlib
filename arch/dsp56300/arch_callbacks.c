/*
 * DSP56300 callbacks into C# - default (weak) implementations.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include "callbacks.h"
#include "arch_callbacks.h"

DEFAULT_VOID_HANDLER0(void tlib_on_cpu_halted)
DEFAULT_VOID_HANDLER1(void tlib_dsp563_standby, int32_t stop)
DEFAULT_VOID_HANDLER1(void tlib_dsp563_acknowledge, int32_t vector)
