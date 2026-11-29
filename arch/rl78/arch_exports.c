/*
 * RL78 exports - called from C# via [Import].
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <stdint.h>
#include "cpu.h"
#include "unwind.h"
#include "arch_exports.h"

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

void tlib_rl78_set_irq(int32_t vector, int32_t level)
{
    cpu->irq_vector = vector;
    cpu->irq_level = level;
    rl78_update_irq(cpu);
}
EXC_VOID_2(tlib_rl78_set_irq, int32_t, vector, int32_t, level)

void tlib_rl78_set_mirror(uint32_t lo, uint32_t hi)
{
    cpu->mirror_lo = lo;
    cpu->mirror_hi = hi;
    tlb_flush(cpu, 1, false);
}
EXC_VOID_2(tlib_rl78_set_mirror, uint32_t, lo, uint32_t, hi)

void tlib_rl78_reset(uint32_t pc)
{
    rl78_reset(&cpu->core, NULL);
    cpu->core.pc = pc & 0xFFFFF;
    cpu->pc = cpu->core.pc;
}
EXC_VOID_1(tlib_rl78_reset, uint32_t, pc)
