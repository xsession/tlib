/*
 * One instruction per call, interrupt entry and time keeping. See interp8/cpu_state.h.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include "cpu.h"
#include "arch_callbacks.h"
#include "softmmu_exec.h"
#define HELPER_H
#include "helper.h"

static uint32_t room(CPUState *env)
{
    return env->instructions_count_limit > env->instructions_count_value
           ? env->instructions_count_limit - env->instructions_count_value : 0;
}

void core_flush_cycles(void)
{
    CPUState *env = cpu;
    uint32_t done = env->tb_index + env->tb_extra;
    if(done <= env->tb_flushed) {
        return;
    }
    uint32_t delta = done - env->tb_flushed;
    uint32_t r = room(env);
    if(delta > r) {
        delta = r;
    }
    env->instructions_count_value += delta;
    env->instructions_count_total_value += delta;
    env->tb_flushed += delta;
}

void HELPER(raise_exception)(CPUState *env, uint32_t index)
{
    env->exception_index = index;
    cpu_loop_exit(env);
}

/* Declare the ticks of this block within the time slice; what does not fit is paid in the next block. */
static void declare(CPUState *env, uint32_t total)
{
    uint32_t count = total > env->tb_flushed ? total - env->tb_flushed : 0;
    uint32_t r = room(env);
    if(count > r) {
        env->debt = count - r;
        count = r;
    } else {
        env->debt = 0;
    }
    env->instructions_count_declaration = count;
}

static void spend(CPUState *env, uint32_t cycles)
{
    uint64_t ticks = (uint64_t)cycles * env->ticks_per_cycle + env->tick_fraction;
    env->tick_fraction = ticks & 0xFFFF;
    ticks >>= 16;
    if(ticks > 1) {
        env->tb_extra += (uint32_t)ticks - 1;
    }
}

/* Returns 1 when execution continues at the next sequential instruction. */
uint32_t HELPER(step)(CPUState *env, uint32_t position)
{
    uint32_t index = position & 0xFFFF;
    uint32_t start = env->pc;
    uint32_t next = start;
    uint32_t cycles = 1;
    if(index == 0) {
        env->tb_extra = env->debt;
        env->debt = 0;
        env->tb_flushed = 0;
        env->tb_icount = env->instructions_count_declaration;
    }
    env->tb_index = index;
    if(env->sleeping) {
        env->sleeping = 0;
        tlib_core_event(CORE_EV_WAKE);
    }
    if(env->pending_vector >= 0 && !env->inhibit && !tlib_is_in_debug_mode()) {
        int vector = env->pending_vector;
        if(core_interrupt(&env->core, vector, env->pending_level, start, &next, &cycles)) {
            env->pc = next;
            spend(env, cycles);
            tlib_acknowledge_interrupt(vector);
            declare(env, index + 1 + env->tb_extra);
            return 0;
        }
    }
    uint32_t was_inhibited = env->inhibit;
    env->inhibit = 0;
    uint32_t events = core_execute(&env->core, start, &next, &cycles);
    if(events & CORE_EV_UNDEF) {
        tlib_core_undefined(start, env->core.opcode);
    }
    env->pc = next;
    spend(env, cycles);
    int sequential = next == start + (position >> 16);
    if(events & CORE_EV_INHIBIT) {
        env->inhibit = 1;
    }
    if(was_inhibited || env->exit_request) {
        sequential = 0;
    }
    if(events & ~0xFFu) {
        tlib_core_event(events);
        sequential = 0;
    }
    if((events & CORE_EV_SLEEP) || env->sleep_request) {
        env->sleep_request = 0;
        env->sleeping = 1;
        if(!is_interrupt_pending(env, CPU_INTERRUPT_HARD)) {
            declare(env, index + 1 + env->tb_extra);
            env->wfi = 1;
            tlib_on_cpu_power_down();
            env->exception_index = EXCP_WFI;    /* leave the execution loop until an interrupt */
            cpu_loop_exit(env);
        }
    }
    uint32_t so_far = index + 1 + env->tb_extra;
    if(sequential && so_far - env->tb_flushed < room(env)) {
        declare(env, env->tb_icount + env->tb_extra);
        return 1;
    }
    declare(env, so_far);
    return 0;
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

/* interrupts are taken by the step helper; here only a reset request */
int process_interrupt(int interrupt_request, CPUState *env)
{
    if(interrupt_request & CPU_INTERRUPT_RESET) {
        cpu_reset(env);
        return 1;
    }
    return 0;
}
