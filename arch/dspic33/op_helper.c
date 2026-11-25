/*
 * dsPIC helpers: one instruction of the dspic30_core interpreter per call.
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include "cpu.h"
#include "arch_callbacks.h"
#include "softmmu_exec.h"
#define HELPER_H
#include "helper.h"

/* ---- the core's memory callbacks: data space and program space on the system bus ---- */

static uint8_t bus_rd8(void *ctx, uint32_t a)
{
    return (uint8_t)ldub_data(a & 0xFFFF);
}

static uint16_t bus_rd16(void *ctx, uint32_t a)
{
    return (uint16_t)lduw_data(a & 0xFFFE);
}

static void bus_wr8(void *ctx, uint32_t a, uint8_t v)
{
    stb_data(a & 0xFFFF, v);
}

static void bus_wr16(void *ctx, uint32_t a, uint16_t v)
{
    stw_data(a & 0xFFFE, v);
}

static uint32_t bus_prog_rd(void *ctx, uint32_t isa)
{
    return ldl_code(dspic_bus_pc(isa)) & 0xFFFFFFu;
}

static void bus_prog_wr(void *ctx, uint32_t isa, uint16_t value, int high, int byte)
{
    tlib_dspic_table_write(isa, value, (high ? 1 : 0) | (byte ? 2 : 0));
}

const dspic30_bus dspic_bus = { NULL, bus_rd8, bus_rd16, bus_wr8, bus_wr16, bus_prog_rd, bus_prog_wr };

static void raise_exception(CPUState *env, uint32_t index)
{
    env->exception_index = index;
    cpu_loop_exit(env);
}

void HELPER(raise_exception)(CPUState *env, uint32_t index)
{
    raise_exception(env, index);
}

static inline void declare_executed(CPUState *env, uint32_t executed)
{
    env->instructions_count_declaration = executed;
}

/* Execute one instruction. `index` is its position in the translation block (0-based).
 * Returns 1 when execution continues at the next sequential instruction, 0 otherwise
 * (branch, skip, REPEAT iteration, DO loop end, trap); the block then ends. */
uint32_t HELPER(step)(CPUState *env, uint32_t index)
{
    dspic30_state *s = &env->d30;
    if(s->pending_traps && dspic30_service_traps(s, &dspic_bus)) {
        env->pc = dspic_bus_pc(s->pc);
        declare_executed(env, index);
        cpu_loop_exit(env);
    }
    uint32_t start = env->pc;
    if(env->power_save) {
        env->power_save = 0;
        tlib_dspic_wake();
    }
    s->pc = dspic_isa_pc(start);
    uint8_t op = (uint8_t)(s->last_insn = 0, ldl_code(start) >> 16);
    uint32_t next = start + ((op == 0x02 || op == 0x04 || op == 0x08) ? 8 : 4);
    uint32_t ev = dspic30_step(s, &dspic_bus);
    if(ev) {
        declare_executed(env, index + 1);
    }
    if(ev & D30_EV_UNDEF) {
        declare_executed(env, index);
        tlib_printf(LOG_LEVEL_WARNING, "dsPIC: illegal opcode 0x%06X at 0x%06X, resetting", s->last_insn, s->pc);
        raise_exception(env, EXCP_UNDEF);
    }
    env->pc = dspic_bus_pc(s->pc);
    if(ev & D30_EV_TRAP) {
        dspic30_service_traps(s, &dspic_bus);
        env->pc = dspic_bus_pc(s->pc);
    }
    if(ev & D30_EV_CLRWDT) {
        tlib_dspic_clrwdt();
    }
    if(ev & D30_EV_RESET) {
        tlib_dspic_reset_request(DSPIC_RESET_SOFTWARE);
        env->wfi = 1;
        cpu_loop_exit(env);
    }
    if(ev & (D30_EV_SLEEP | D30_EV_IDLE)) {
        env->wfi = 1;
        env->power_save = 1;
        if(ev & D30_EV_SLEEP) {
            tlib_on_cpu_power_down();
        } else {
            tlib_on_cpu_halted();
        }
        cpu_loop_exit(env);
    }
    if(ev & D30_EV_BREAK) {
        raise_exception(env, EXCP_DEBUG);
    }
    return env->pc == next;
}

void do_unaligned_access(CPUState *env, target_ulong vaddr, int access_type, int mmu_idx, uintptr_t retaddr)
{
    /* the core checks alignment itself (address error trap) */
}

void arch_raise_mmu_fault_exception(CPUState *env, int errcode, int access_type, target_ulong address, void *retaddr)
{
    cpu_loop_exit_restore(env, (uintptr_t)retaddr, access_type != 2);
}

int arch_tlb_fill(CPUState *env, target_ulong addr, int access_type, int mmu_idx, void *retaddr, int no_page_fault,
                  int access_width, target_phys_addr_t *paddr)
{
    return cpu_handle_mmu_fault(env, addr, access_type, mmu_idx, access_width, no_page_fault, paddr);
}

/* Exceptions raised from the step helper. */
void do_interrupt(CPUState *env)
{
    switch(env->exception_index) {
    case EXCP_UNDEF:
        tlib_dspic_reset_request(DSPIC_RESET_ILLEGAL);
        env->wfi = 1;
        break;
    default:
        break;
    }
    env->exception_index = -1;
}

/* Vector to the published pending interrupt when its priority is above the CPU's and DISI
 * does not hold it off (DISI masks priorities 1-6). */
int process_interrupt(int interrupt_request, CPUState *env)
{
    if(tlib_is_in_debug_mode()) {
        return 0;
    }
    if(interrupt_request & CPU_INTERRUPT_RESET) {
        cpu_reset(env);
        return 1;
    }
    if(interrupt_request & CPU_INTERRUPT_HARD) {
        dspic30_state *s = &env->d30;
        int irq = env->pending_irq, prio = env->pending_priority;
        if(irq >= 0 && prio > dspic30_cpu_priority(s) && !(s->disicnt && prio < 7)) {
            if(env->power_save) {
                env->power_save = 0;
                tlib_dspic_wake();
            }
            s->pc = dspic_isa_pc(env->pc);
            dspic30_take_interrupt(s, &dspic_bus, irq, prio);
            if(s->intcon1 & D30_INTCON1_NSTDIS) {
                s->sr = (uint16_t)((s->sr & ~D30_SR_IPL) | (7u << D30_SR_IPL_SHIFT));
            }
            env->pc = dspic_bus_pc(s->pc);
            env->wfi = 0;
            return 1;
        }
    }
    return 0;
}
