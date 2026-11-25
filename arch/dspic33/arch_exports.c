/*
 * dsPIC exports — called from C# via [Import].
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <stdint.h>
#include "cpu.h"
#include "unwind.h"
#include "arch_exports.h"

void tlib_set_entry_point(uint32_t entry)
{
    cpu->pc = entry & ~1u;
    cpu->d30.pc = dspic_isa_pc(cpu->pc);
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

void tlib_set_pending_interrupt(int32_t irq, int32_t priority)
{
    cpu->pending_irq = irq;
    cpu->pending_priority = priority;
}
EXC_VOID_2(tlib_set_pending_interrupt, int32_t, irq, int32_t, priority)

void tlib_set_altivt(int32_t enabled)
{
    cpu->d30.altivt = enabled ? 1 : 0;
}
EXC_VOID_1(tlib_set_altivt, int32_t, enabled)

void tlib_raise_trap(int32_t n)
{
    static const uint16_t status[5] = { 0, D30_INTCON1_OSCFAIL, D30_INTCON1_ADDRERR, D30_INTCON1_STKERR, D30_INTCON1_MATHERR };
    if(n < 1 || n > 4) {
        return;
    }
    cpu->d30.intcon1 |= status[n];
    cpu->d30.pending_traps |= 1u << n;
    cpu->wfi = 0;
}
EXC_VOID_1(tlib_raise_trap, int32_t, n)

int32_t tlib_get_cpu_priority(void)
{
    return dspic30_cpu_priority(&cpu->d30);
}
EXC_INT_0(int32_t, tlib_get_cpu_priority)
