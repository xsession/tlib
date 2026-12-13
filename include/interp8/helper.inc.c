/*
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <string.h>
#include "cpu.h"
#include "infrastructure.h"
#include "arch_callbacks.h"

void cpu_reset(CPUState *env)
{
    uint32_t ticks = env->ticks_per_cycle;
    core_reset(&env->core);
    env->pc = CORE_RESET_PC(&env->core);
    env->pending_vector = -1;
    env->pending_level = 0;
    env->inhibit = 0;
    env->sleep_request = 0;
    env->sleeping = 0;
    env->ticks_per_cycle = ticks ? ticks : 0x10000;
    env->tick_fraction = 0;
    env->debt = 0;
    env->tb_extra = env->tb_index = env->tb_icount = env->tb_flushed = 0;
    env->wfi = 0;
}

int cpu_init(const char *cpu_model)
{
    core_init(&cpu->core, cpu_model);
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
