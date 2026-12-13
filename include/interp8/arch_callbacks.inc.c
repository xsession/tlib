/*
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include "callbacks.h"
#include "arch_callbacks.h"

DEFAULT_VOID_HANDLER0(void tlib_on_cpu_power_down)
DEFAULT_VOID_HANDLER1(void tlib_acknowledge_interrupt, int32_t vector)
DEFAULT_VOID_HANDLER1(void tlib_core_event, uint32_t events)
DEFAULT_VOID_HANDLER2(void tlib_core_undefined, uint32_t pc, uint32_t opcode)
