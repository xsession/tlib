/* Copyright (c) 2026 embeddyn contributors; MIT License. */
#pragma once
#include <stdint.h>

void tlib_set_entry_point(uint32_t entry);
void tlib_clear_wfi(void);
void tlib_set_wfi(void);
void tlib_set_pending_vector(int32_t vector, uint32_t level);
void tlib_set_ticks_per_cycle(uint32_t ticks);
void tlib_request_sleep(void);
uint32_t tlib_peek(uint32_t address);
void tlib_poke(uint32_t address, uint32_t value);
void tlib_set_option(uint32_t key, uint32_t value);
