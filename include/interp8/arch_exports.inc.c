/*
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <stdint.h>
#include "cpu.h"
#include "unwind.h"

void tlib_set_entry_point(uint32_t entry)
{
    cpu->pc = entry;
}
EXC_VOID_1(tlib_set_entry_point, uint32_t, entry)

void tlib_clear_wfi(void)
{
    cpu->wfi = 0;
}
EXC_VOID_0(tlib_clear_wfi)

void tlib_set_wfi(void)
{
    cpu->wfi = 1;
}
EXC_VOID_0(tlib_set_wfi)

/* the interrupt to take as soon as the core allows it, or -1 */
void tlib_set_pending_vector(int32_t vector, uint32_t level)
{
    cpu->pending_vector = vector;
    cpu->pending_level = level;
}
EXC_VOID_2(tlib_set_pending_vector, int32_t, vector, uint32_t, level)

void tlib_set_ticks_per_cycle(uint32_t ticks)
{
    cpu->ticks_per_cycle = ticks;
}
EXC_VOID_1(tlib_set_ticks_per_cycle, uint32_t, ticks)

/* stop after the current instruction until an interrupt */
void tlib_request_sleep(void)
{
    cpu->sleep_request = 1;
}
EXC_VOID_0(tlib_request_sleep)

/* memory and registers inside the core */
uint32_t tlib_peek(uint32_t address)
{
    return core_peek(&cpu->core, address);
}
EXC_INT_1(uint32_t, tlib_peek, uint32_t, address)

void tlib_poke(uint32_t address, uint32_t value)
{
    core_poke(&cpu->core, address, value);
}
EXC_VOID_2(tlib_poke, uint32_t, address, uint32_t, value)

void tlib_set_option(uint32_t key, uint32_t value)
{
    core_set_option(&cpu->core, key, value);
}
EXC_VOID_2(tlib_set_option, uint32_t, key, uint32_t, value)
