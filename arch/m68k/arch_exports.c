/*
 * CPU32 exports - called from C# via [Import].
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

void tlib_cpu32_set_irq_level(int32_t level)
{
    level &= 7;
    if(level == 7 && cpu->irq_level != 7) {
        cpu->nmi_pending = 1;
    }
    cpu->irq_level = level;
    cpu32_update_irq(cpu);
}
EXC_VOID_1(tlib_cpu32_set_irq_level, int32_t, level)
