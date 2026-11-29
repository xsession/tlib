/*
 * RL78 register access for C#.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <stdint.h>

#include "cpu.h"
#include "cpu_registers.h"
#include "unwind.h"

uint32_t tlib_get_register_value_32(int reg)
{
    rl78_state *s = &cpu->core;
    switch(reg) {
    case PC: return cpu->pc;
    case SP: return s->sp;
    case PSW: return s->psw;
    case CS: return s->cs;
    case ES: return s->es;
    case PMC: return s->pmc;
    case MEM: return s->mem;
    case AX: case BC: case DE: case HL: return rl78_rp(s, reg - AX);
    }
    tlib_abortf("Read from undefined CPU register number %d detected", reg);
    return 0;
}
EXC_INT_1(uint32_t, tlib_get_register_value_32, int, reg)

void tlib_set_register_value_32(int reg, uint32_t value)
{
    rl78_state *s = &cpu->core;
    switch(reg) {
    case PC: cpu->pc = value & 0xFFFFF; s->pc = cpu->pc; return;
    case SP: s->sp = (uint16_t)(value & 0xFFFE); return;
    case PSW: s->psw = (uint8_t)value; rl78_update_irq(cpu); return;
    case CS: s->cs = value & 0x0F; return;
    case ES: s->es = value & 0x0F; return;
    case PMC: s->pmc = value & 1; return;
    case MEM: s->mem = (uint8_t)value; return;
    case AX: case BC: case DE: case HL: rl78_set_rp(s, reg - AX, (uint16_t)value); return;
    }
    tlib_abortf("Write to undefined CPU register number %d detected", reg);
}
EXC_VOID_2(tlib_set_register_value_32, int, reg, uint32_t, value)
