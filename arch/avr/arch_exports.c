/*
 * AVR exports — called from C# via [Import].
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
    cpu->pc = cpu->a.pc = entry & ~1u;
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

/* the lowest-numbered pending enabled interrupt vector (1..), or -1 */
void tlib_set_pending_vector(int32_t vector)
{
    cpu->pending_vector = vector;
}
EXC_VOID_1(tlib_set_pending_vector, int32_t, vector)

/* MCUCR.IVSEL: vectors at the start of the boot section */
void tlib_set_vector_base(uint32_t base)
{
    cpu->a.vector_base = base;
}
EXC_VOID_1(tlib_set_vector_base, uint32_t, base)

/* BOOTEND: the application (and its vector table) starts at `base`; the CPU starts there after a reset */
extern uint32_t avr_application_start;
void tlib_set_application_start(uint32_t base)
{
    avr_application_start = base;
    cpu->a.vector_base = base;
    cpu->pc = cpu->a.pc = base;
}
EXC_VOID_1(tlib_set_application_start, uint32_t, base)

/* core variant of the configured device: 0 classic (AVRe/AVRe+), 1 AVRxt, 2 AVRrc; 0xFF: unknown device name */
extern int avr_unknown_device;
uint32_t tlib_get_core_variant(void)
{
    if(avr_unknown_device) {
        return 0xFF;
    }
    return cpu->a.rc ? 2 : cpu->a.xt ? 1 : 0;
}
EXC_INT_0(uint32_t, tlib_get_core_variant)
