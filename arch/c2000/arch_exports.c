/*
 * C2000 exports — called from C# via [Import].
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
    cpu->c28.pc = c2000_word_pc(cpu->pc);
}
EXC_VOID_1(tlib_set_entry_point, uint32_t, entry)

void tlib_clear_wfi(void)
{
    cpu->wfi = 0;
    cpu->idle = 0;
}
EXC_VOID_0(tlib_clear_wfi)

void tlib_set_wfi(void)
{
    cpu->wfi = 1;
}
EXC_VOID_0(tlib_set_wfi)

void tlib_c2000_raise(uint32_t mask)
{
    cpu->c28.ifr |= (uint16_t)mask;
    if(cpu->c28.ifr & cpu->c28.ier) {
        cpu_interrupt(cpu, CPU_INTERRUPT_HARD);
    }
}
EXC_VOID_1(tlib_c2000_raise, uint32_t, mask)

void tlib_c2000_nmi(void)
{
    cpu->nmi_pending = 1;
    cpu_interrupt(cpu, CPU_INTERRUPT_HARD);
}
EXC_VOID_0(tlib_c2000_nmi)

uint32_t tlib_c2000_get_st1(void)
{
    return cpu->c28.st1;
}
EXC_INT_0(uint32_t, tlib_c2000_get_st1)
