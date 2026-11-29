/*
 * RL78 helpers: one instruction of the rl78_core interpreter per call, interrupts.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include "cpu.h"
#include "arch_callbacks.h"
#include "softmmu_exec.h"
#define HELPER_H
#include "helper.h"

/* ---- the core's memory callbacks, with the flash mirror ---- */

static uint32_t mirrored(uint32_t a)
{
    if(cpu->mirror_hi && a >= cpu->mirror_lo && a <= cpu->mirror_hi) {
        return (a - 0xF0000) | ((cpu->core.pmc & 1) ? 0x10000 : 0);
    }
    return a;
}

static uint8_t bus_rd8(void *ctx, uint32_t a)
{
    return (uint8_t)ldub_data(mirrored(a));
}

static void bus_wr8(void *ctx, uint32_t a, uint8_t v)
{
    if(mirrored(a) != a) {
        return;                                  /* the mirror is read-only */
    }
    stb_data(a, v);
}

static uint16_t bus_rd16(void *ctx, uint32_t a)
{
    return (uint16_t)lduw_data(mirrored(a));
}

static void bus_wr16(void *ctx, uint32_t a, uint16_t v)
{
    if(mirrored(a) != a) {
        return;
    }
    stw_data(a, v);
}

static uint8_t bus_fetch(void *ctx, uint32_t a)
{
    return (uint8_t)ldub_code(a);
}

const rl78_bus rl78_tlib_bus = { NULL, bus_rd8, bus_wr8, bus_rd16, bus_wr16, bus_fetch };

/* Can the pending request be taken now? IE set and a priority the current ISP lets through: ISP 3 accepts every
 * level, ISP n < 3 the levels below n (a higher priority). */
static int acceptable(CPUState *env)
{
    if(env->irq_vector < 0 || !(env->core.psw & RL78_PSW_IE)) {
        return 0;
    }
    int isp = (env->core.psw >> 1) & 3;
    return isp == 3 || env->irq_level < isp;
}

void rl78_update_irq(CPUState *env)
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
 * continues with the next sequential instruction, 0 otherwise (branch, skip, PSW changed); the block then ends. */
uint32_t HELPER(step)(CPUState *env, uint32_t index)
{
    rl78_state *s = &env->core;
    uint32_t start = env->pc;
    s->pc = start;
    uint32_t ev = rl78_step(s, &rl78_tlib_bus);
    env->instructions_count_declaration = index + 1;
    env->pc = s->pc;
    if(ev & RL78_EV_ILLEGAL) {
        tlib_printf(LOG_LEVEL_WARNING, "RL78: invalid instruction at 0x%05X", start);
        env->pc = start;
        raise_exception(env, EXCP_ILLEGAL);
    }
    if(ev & RL78_EV_BRK) {
        env->pc = start;
        raise_exception(env, EXCP_DEBUG);
    }
    if(ev & (RL78_EV_HALT | RL78_EV_STOP)) {
        tlib_rl78_standby((ev & RL78_EV_STOP) ? 1 : 0);
        if(env->irq_vector < 0) {
            env->wfi = 1;
            tlib_on_cpu_halted();
            cpu_loop_exit(env);
        }
        return 0;
    }
    if(ev & RL78_EV_PSW) {
        rl78_update_irq(env);
        return 0;
    }
    return (ev & RL78_EV_BRANCH) ? 0 : 1;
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
        env->wfi = 0;                            /* a request ends HALT even when it is not taken */
        if(!acceptable(env)) {
            return 0;
        }
        int32_t vector = env->irq_vector;
        int32_t level = env->irq_level;
        env->core.pc = env->pc;
        tlib_rl78_acknowledge(vector);           /* the controller clears the flag and offers the next request */
        rl78_interrupt(&env->core, &rl78_tlib_bus, (uint32_t)vector, level);
        env->pc = env->core.pc;
        rl78_update_irq(env);
        return 1;
    }
    return 0;
}
