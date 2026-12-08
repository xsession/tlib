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

/* Debugger view of the core registers mapped into data space (W0-W15 up to DISICNT,
 * INTCON1 and the dsPIC33E page registers): the 16-bit word at the even address ADDR,
 * or -1 when the bus holds that address. */
int32_t tlib_debug_read_core16(uint32_t addr)
{
    uint16_t v;
    if(!dspic30_core_read16(&cpu->d30, addr, &v)) {
        return -1;
    }
    return v;
}
EXC_INT_1(int32_t, tlib_debug_read_core16, uint32_t, addr)

/* Writes a core register mapped into data space; returns 0 when the bus holds ADDR. */
int32_t tlib_debug_write_core16(uint32_t addr, uint32_t value)
{
    return dspic30_core_write16(&cpu->d30, addr, (uint16_t)value);
}
EXC_INT_2(int32_t, tlib_debug_write_core16, uint32_t, addr, uint32_t, value)

/* Debugger view of the program space visibility window: the ISA program address that data
 * address ADDR reads through PSV (dsPIC30F/33F: CORCON.PSV and PSVPAG; dsPIC33E: DSRPAG
 * 0x200-0x3FF), or -1 when ADDR is plain data space. */
int32_t tlib_debug_psv_address(uint32_t addr)
{
    dspic30_state *s = &cpu->d30;
    if(!(addr & 0x8000)) {
        return -1;
    }
    if(s->family33e) {
        if(s->dsrpag < 0x200) {
            return -1;
        }
        return (int32_t)((((uint32_t)s->dsrpag & 0x1FF) << 15) | (addr & 0x7FFE));
    }
    if(!(s->corcon & D30_CORCON_PSV)) {
        return -1;
    }
    return (int32_t)((((uint32_t)s->psvpag & 0xFF) << 15) | (addr & 0x7FFE));
}
EXC_INT_1(int32_t, tlib_debug_psv_address, uint32_t, addr)
