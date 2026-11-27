/*
 * AVR exports to C#.
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#pragma once

#include <stdint.h>

void tlib_set_entry_point(uint32_t entry);
void tlib_clear_wfi(void);
void tlib_set_wfi(void);
void tlib_set_pending_vector(int32_t vector);
void tlib_set_vector_base(uint32_t base);
void tlib_set_application_start(uint32_t base);
