/*
 * DSP56300 helpers: one instruction of the dsp563_core interpreter per call, interrupts.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include "cpu.h"
#include "arch_callbacks.h"
#include "softmmu_exec.h"
#define HELPER_H
#include "helper.h"

/* ---- the core's memory callbacks: one 24-bit word per 32-bit bus access ---- */

static uint32_t bus_read(void *ctx, int space, uint32_t a)
{
    return (uint32_t)ldl_data(DSP563_BUS(space, a)) & 0xFFFFFF;
}

static void bus_write(void *ctx, int space, uint32_t a, uint32_t v)
{
    stl_data(DSP563_BUS(space, a), v & 0xFFFFFF);
}

const dsp563_bus dsp563_tlib_bus = { NULL, bus_read, bus_write };

void dsp563_update_irq(CPUState *env)
{
    if(env->irq_vector >= 0) {
        env->interrupt_request |= CPU_INTERRUPT_HARD;
    } else {
        env->interrupt_request &= ~CPU_INTERRUPT_HARD;
    }
}

static void raise_exception(CPUState *env, uint32_t index)
{
    env->exception_index = index;
    cpu_loop_exit(env);
}

void HELPER(raise_exception)(CPUState *env, uint32_t index)
{
    raise_exception(env, index);
}

/* Execute one instruction; `index` is its position in the translation block (0-based). Returns 1 when execution
 * continues with the next sequential instruction, 0 otherwise; the block then ends. */
uint32_t HELPER(step)(CPUState *env, uint32_t index)
{
    dsp563_state *s = &env->core;
    uint32_t start = env->pc;
    s->pc = (start >> 2) & 0xFFFFFF;
    uint32_t sr_before = s->sr;
    int sequential = dsp563_step(s, &dsp563_tlib_bus);
    env->instructions_count_declaration = index + 1;
    env->pc = s->pc << 2;
    switch(s->exception) {
    case DSP563_EXC_NONE:
        break;
    case DSP563_EXC_DEBUG:
        env->pc = start;
        raise_exception(env, EXCP_DEBUG);
        break;
    case DSP563_EXC_ILLEGAL:
        tlib_printf(LOG_LEVEL_WARNING, "DSP56300: illegal instruction at P:$%06X", start >> 2);
        /* fall through */
    default:
        /* core exceptions are level 3 (non-maskable) interrupts */
        dsp563_interrupt(s, &dsp563_tlib_bus, s->vba + dsp563_exception_vector((int)s->exception), 3);
        env->pc = s->pc << 2;
        return 0;
    }
    if(s->halted) {
        tlib_dsp563_standby(s->halted == 2 ? 1 : 0);
        if(env->irq_vector < 0) {
            env->wfi = 1;
            env->exception_index = EXCP_WFI;     /* leave the execution loop until an interrupt */
            tlib_on_cpu_halted();
            cpu_loop_exit(env);
        }
        return 0;
    }
    if((s->sr ^ sr_before) & (SR_I0 | SR_I1)) {
        dsp563_update_irq(env);                  /* the mask changed: a pending request may be taken */
        return 0;
    }
    return sequential;
}

void do_unaligned_access(CPUState *env, target_ulong vaddr, int access_type, int mmu_idx, uintptr_t retaddr)
{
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

void do_interrupt(CPUState *env)
{
    env->exception_index = -1;
}

int process_interrupt(int interrupt_request, CPUState *env)
{
    if(tlib_is_in_debug_mode()) {
        return 0;
    }
    if(interrupt_request & CPU_INTERRUPT_RESET) {
        cpu_reset(env);
        return 1;
    }
    if((interrupt_request & CPU_INTERRUPT_HARD) && env->irq_vector >= 0) {
        env->wfi = 0;                            /* a request ends WAIT even when it is masked */
        env->core.halted = 0;
        if(!dsp563_interrupt_allowed(&env->core, env->irq_level)) {
            return 0;
        }
        int32_t vector = env->irq_vector;
        int32_t level = env->irq_level;
        env->core.pc = (env->pc >> 2) & 0xFFFFFF;
        tlib_dsp563_acknowledge(vector);         /* the controller clears the request and offers the next one */
        dsp563_interrupt(&env->core, &dsp563_tlib_bus, env->core.vba + (uint32_t)vector, level);
        env->pc = env->core.pc << 2;
        dsp563_update_irq(env);
        return 1;
    }
    return 0;
}
