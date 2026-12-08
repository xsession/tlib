#pragma once

/*
 * dsPIC exports — called from C# via [Import].
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */

#include <stdint.h>

/* Bus address of the next instruction (DSPIC_PROG_BASE + 2 * ISA address). */
void tlib_set_entry_point(uint32_t entry_point);
void tlib_clear_wfi(void);
void tlib_set_wfi(void);

/* The interrupt controller publishes its highest-priority pending, enabled interrupt:
 * irq = IVT entry - 8 (0 = INT0), priority 1..7; irq < 0 when none. */
void tlib_set_pending_interrupt(int32_t irq, int32_t priority);

/* INTCON2.ALTIVT, owned by the interrupt controller. */
void tlib_set_altivt(int32_t enabled);

/* Request hardware trap n (1 oscillator fail, 2 address error, 3 stack error, 4 math error);
 * it is taken after the current instruction, and the INTCON1 status bit is set. */
void tlib_raise_trap(int32_t n);

/* Current CPU priority 0..15 (SR.IPL and CORCON.IPL3). */
int32_t tlib_get_cpu_priority(void);

/* Debugger view of the core registers mapped into data space: the word at the even address,
 * or -1 when the bus holds it; the write returns 0 when the bus holds the address. */
int32_t tlib_debug_read_core16(uint32_t addr);
int32_t tlib_debug_write_core16(uint32_t addr, uint32_t value);

/* The ISA program address a data address reads through PSV, or -1 for plain data space. */
int32_t tlib_debug_psv_address(uint32_t addr);
