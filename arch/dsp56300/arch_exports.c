/*
 * DSP56300 exports - called from C# via [Import].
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
    cpu->core.halted = 0;
}
EXC_VOID_0(tlib_clear_wfi)

void tlib_set_wfi(void)
{
    cpu->wfi = 1;
}
EXC_VOID_0(tlib_set_wfi)

void tlib_dsp563_set_irq(int32_t vector, int32_t level)
{
    cpu->irq_vector = vector;
    cpu->irq_level = level;
    dsp563_update_irq(cpu);
}
EXC_VOID_2(tlib_dsp563_set_irq, int32_t, vector, int32_t, level)

void tlib_dsp563_reset(uint32_t pc)
{
    dsp563_reset(&cpu->core);
    cpu->core.pc = pc & 0xFFFFFF;
    cpu->pc = cpu->core.pc << 2;
}
EXC_VOID_1(tlib_dsp563_reset, uint32_t, pc)
