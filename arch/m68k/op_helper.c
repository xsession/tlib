/*
 * CPU32 helpers: one instruction of the cpu32_core interpreter per call, interrupts.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include "cpu.h"
#include "arch_callbacks.h"
#include "softmmu_exec.h"
#define HELPER_H
#include "helper.h"

/* ---- the core's bus: big-endian accesses through tlib (function codes are not decoded) ---- */

static uint32_t bus_read(void *ctx, uint32_t a, int size, int fc)
{
    switch(size) {
    case 1: return ldub_data(a);
    case 2: return lduw_data(a);
    default: return (uint32_t)ldl_data(a);
    }
}

static void bus_write(void *ctx, uint32_t a, uint32_t v, int size, int fc)
{
    switch(size) {
    case 1: stb_data(a, v); break;
    case 2: stw_data(a, v); break;
    default: stl_data(a, v); break;
    }
}

static void bus_reset(void *ctx)
{
    tlib_cpu32_reset_instruction();
}

static void bus_control(void *ctx, uint32_t reg, uint32_t value)
{
    tlib_cpu32_control_register(reg, value);
}

const cpu32_bus cpu32_tlib_bus = { NULL, bus_read, bus_write, bus_reset, bus_control };

void cpu32_update_irq(CPUState *env)
{
    if(cpu32_irq_wanted(env)) {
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

static void start_from_reset(CPUState *env)
{
    cpu32_state *s = &env->core;
    env->reset_pending = 0;
    s->a[7] = (uint32_t)ldl_data(0);
    if(!env->pc_written) {
        env->pc = (uint32_t)ldl_data(4);
    }
    s->pc = env->pc;
}

/* Execute one instruction. arg: bits 0-15 the position in the translation block, bits 16-23 the length the
 * translator assumed. Returns 1 when execution continues with the next instruction of the block, 0 otherwise. */
uint32_t HELPER(step)(CPUState *env, uint32_t arg)
{
    cpu32_state *s = &env->core;
    if(env->reset_pending) {
        start_from_reset(env);
        env->instructions_count_declaration = (arg & 0xFFFF) + 1;
        return 0;
    }
    uint32_t start = env->pc;
    s->pc = start;
    uint16_t sr_before = s->sr;
    int sequential = cpu32_step(s, &cpu32_tlib_bus);
    env->instructions_count_declaration = (arg & 0xFFFF) + 1;
    env->pc = s->pc;
    if(s->last_vector >= 0) {
        if(s->last_vector == CPU32_VEC_ILLEGAL || s->last_vector == CPU32_VEC_ADDRESS_ERROR) {
            tlib_printf(LOG_LEVEL_DEBUG, "CPU32: exception %d at 0x%08X", s->last_vector, start);
        }
        sequential = 0;
    }
    if(s->state == CPU32_HALTED) {
        if(s->last_vector < 0) {
            tlib_printf(LOG_LEVEL_INFO, "HALT instruction at 0x%08X", start);
        } else {
            tlib_printf(LOG_LEVEL_ERROR, "CPU32: double bus fault at 0x%08X, halted", start);
        }
        env->wfi = 1;
        env->exception_index = EXCP_WFI;
        tlib_on_cpu_halted();
        cpu_loop_exit(env);
    }
    if(s->state == CPU32_STOPPED || s->state == CPU32_LPSTOPPED) {
        tlib_cpu32_stopped(s->state == CPU32_LPSTOPPED);
        cpu32_update_irq(env);
        if(!cpu32_irq_wanted(env)) {
            env->wfi = 1;
            env->exception_index = EXCP_WFI;     /* leave the execution loop until an interrupt */
            tlib_on_cpu_halted();
            cpu_loop_exit(env);
        }
        return 0;
    }
    if(s->sr != sr_before) {
        cpu32_update_irq(env);                  /* the mask changed: a pending request may be taken */
        return 0;
    }
    return sequential && s->pc == start + ((arg >> 16) & 0xFF);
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
    if((interrupt_request & CPU_INTERRUPT_HARD) && cpu32_irq_wanted(env)) {
        if(env->reset_pending) {
            start_from_reset(env);
        }
        int level = env->nmi_pending ? 7 : env->irq_level;
        env->nmi_pending = 0;
        env->wfi = 0;
        int vector = tlib_cpu32_acknowledge(level);   /* the IACK cycle: a vector, or -1 for the autovector */
        if(vector < 0) {
            vector = CPU32_VEC_AUTOVECTOR + level;
        }
        env->core.pc = env->pc;
        cpu32_interrupt(&env->core, &cpu32_tlib_bus, level, vector);
        env->pc = env->core.pc;
        cpu32_update_irq(env);
        return 1;
    }
    return 0;
}
