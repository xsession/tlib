/*
 * CPU32: reset, init, MMU stubs.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <string.h>
#include "cpu.h"
#include "infrastructure.h"
#include "arch_callbacks.h"

void cpu_reset(CPUState *env)
{
    cpu32_state *s = &env->core;
    memset(s, 0, sizeof(*s));
    s->sr = 0x2700;
    s->last_vector = -1;
    s->coldfire = env->coldfire;
    s->mask = 0xFFFFFFFFu;
    s->pc = env->pc;
    env->irq_level = 0;
    env->nmi_pending = 0;
    env->reset_pending = 1;     /* the vectors are read when the CPU starts, after the memory is loaded */
    env->pc_written = 0;
    env->wfi = 0;
}

int cpu_init(const char *cpu_model)
{
    cpu->pc = 0;
    cpu->coldfire = cpu_model && strncmp(cpu_model, "mcf", 3) == 0;
    cpu_reset(cpu);
    return 0;
}

void tlib_arch_dispose(void)
{
}

int cpu_handle_mmu_fault(CPUState *env, target_ulong address, int access_type, int mmu_idx, int access_width,
                         int no_page_fault, target_phys_addr_t *paddr)
{
    *paddr = address;
    tlb_set_page(env, address & TARGET_PAGE_MASK, address & TARGET_PAGE_MASK, PAGE_READ | PAGE_WRITE | PAGE_EXEC, mmu_idx,
                 TARGET_PAGE_SIZE);
    return 0;
}

target_phys_addr_t cpu_get_phys_page_debug(CPUState *env, target_ulong addr)
{
    return addr;
}

uint64_t cpu_get_state_for_memory_transaction(CPUState *env, target_ulong addr, int access_type)
{
    return 0;
}
