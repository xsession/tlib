/*
 * C2000 helpers: one instruction of the c28x_core interpreter per call, interrupts.
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include "cpu.h"
#include "arch_callbacks.h"
#include "softmmu_exec.h"
#define HELPER_H
#include "helper.h"

/* ---- the core's memory callbacks: word address a is bus byte address 2a ----
 * With a memory access hook every access has to take the slow path, which tells the hook. */

#define HOOKED unlikely(cpu->tlib_is_on_memory_access_enabled != 0)

static uint16_t bus_rd16(void *ctx, uint32_t a)
{
    return HOOKED ? (uint16_t)__ldw_mmu(a << 1, cpu_mmu_index(cpu)) : (uint16_t)lduw_data(a << 1);
}

static void bus_wr16(void *ctx, uint32_t a, uint16_t v)
{
    if(HOOKED) {
        __stw_mmu(a << 1, v, cpu_mmu_index(cpu));
        return;
    }
    stw_data(a << 1, v);
}

static uint32_t bus_rd32(void *ctx, uint32_t a)
{
    return HOOKED ? (uint32_t)__ldl_mmu(a << 1, cpu_mmu_index(cpu)) : (uint32_t)ldl_data(a << 1);
}

static void bus_wr32(void *ctx, uint32_t a, uint32_t v)
{
    if(HOOKED) {
        __stl_mmu(a << 1, v, cpu_mmu_index(cpu));
        return;
    }
    stl_data(a << 1, v);
}

static uint16_t bus_fetch(void *ctx, uint32_t a)
{
    return (uint16_t)lduw_code(a << 1);
}

static uint32_t bus_vector(void *ctx, int vec)
{
    int32_t v = tlib_c2000_vector(vec);
    if(v >= 0) {
        return (uint32_t)v;
    }
    /* no PIE answer: the CPU vector table (VMAP selects 0x3FFFC0 or 0x000000) */
    uint32_t base = (cpu->c28.st1 & C28_ST1_VMAP) ? 0x3FFFC0 : 0x000000;
    return bus_rd32(ctx, base + 2 * vec) & 0x3FFFFF;
}

const c28_bus c2000_bus = { NULL, bus_rd16, bus_wr16, bus_rd32, bus_wr32, bus_fetch, bus_vector, NULL, NULL };

void c2000_update_irq(CPUState *env)
{
    if((env->c28.ifr & env->c28.ier) || env->nmi_pending) {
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

/* Execute one instruction. `index` is its position in the translation block (0-based).
 * Returns 1 when execution continues at the next sequential instruction, 0 otherwise
 * (branch, RPTB loop, interrupt now pending); the block then ends. */
uint32_t HELPER(step)(CPUState *env, uint32_t index)
{
    c28_state *s = &env->c28;
    uint32_t start = env->pc;
    uint32_t ier_before = s->ier, st1_before = s->st1;
    s->pc = c2000_word_pc(start);
    uint32_t ev = c28_step(s, &c2000_bus);
    env->instructions_count_declaration = index + 1;
    int repeated = s->cycles > 1;
    if(repeated) {
        /* RPT: the repeated instruction counts each iteration, within what is left of the CPU's instruction
         * budget (the main loop computes limit - value unsigned and stops only on equality, so overshooting
         * would let the core run on for ~2^32 instructions). The block ends here, so no later instruction of
         * it overwrites the declaration. */
        uint32_t room = env->instructions_count_limit > env->instructions_count_value
                        ? env->instructions_count_limit - env->instructions_count_value : 0;
        uint64_t total = (uint64_t)index + s->cycles;
        env->instructions_count_declaration = (uint32_t)(total < room ? total : (room > index + 1 ? room : index + 1));
    }
    env->pc = c2000_bus_pc(s->pc);
    if(ev & C28_EV_IDLE) {
        env->wfi = 1;
        env->idle = 1;
        tlib_on_cpu_halted();
        cpu_loop_exit(env);
    }
    if(ev & C28_EV_IACK) {
        tlib_c2000_iack(s->iack);
    }
    if(ev & C28_EV_BREAK) {
        tlib_c2000_estop(s->last_w1 == 0x7625 ? 0 : 1);
    }
    if(ev & C28_EV_RESET) {
        tlib_c2000_reset_request();
        env->wfi = 1;
        cpu_loop_exit(env);
    }
    if(ev & C28_EV_ILLEGAL) {
        tlib_printf(LOG_LEVEL_WARNING, "C28x: illegal instruction 0x%04X at 0x%06X", s->last_w1, c2000_word_pc(start));
    }
    if(s->ier != ier_before || ((st1_before ^ s->st1) & C28_ST1_INTM) || (ev & C28_EV_INTR)) {
        c2000_update_irq(env);
        if((s->ifr & s->ier) && !(s->st1 & C28_ST1_INTM)) {
            return 0;   /* let the main loop take the interrupt */
        }
    }
    return (ev & C28_EV_BRANCH) || repeated ? 0 : 1;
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
    if(interrupt_request & CPU_INTERRUPT_HARD) {
        c28_state *s = &env->c28;
        s->pc = c2000_word_pc(env->pc);
        int taken = 0;
        if(env->nmi_pending) {
            env->nmi_pending = 0;
            taken = c28_take_nmi(s, &c2000_bus);
        } else if(c28_interruptible(s)) {
            taken = c28_interrupt(s, &c2000_bus);
        }
        if(env->idle && (taken || (s->ifr & s->ier))) {
            /* IDLE ends on an enabled interrupt even with INTM set */
            env->idle = 0;
            env->wfi = 0;
            s->st1 &= ~C28_ST1_IDLESTAT;
            tlib_c2000_wake();
        }
        if(taken) {
            env->pc = c2000_bus_pc(s->pc);
            env->wfi = 0;
        }
        c2000_update_irq(env);
        return taken;
    }
    return 0;
}
