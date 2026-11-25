/*
 * dsPIC CPU: reset, init, MMU stubs.
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <string.h>
#include "cpu.h"
#include "infrastructure.h"
#include "arch_callbacks.h"

/* Y data space per device (MAC-class prefetches). */
static uint16_t ydata_start = 0x1000, ydata_end = 0x17FF;

void dspic_reset_core(CPUState *env)
{
    dspic30_reset(&env->d30);
    env->d30.ydata_start = ydata_start;
    env->d30.ydata_end = ydata_end;
    env->pc = dspic_bus_pc(0);
    env->pending_irq = -1;
    env->pending_priority = 0;
    env->power_save = 0;
}

void cpu_reset(CPUState *env)
{
    dspic_reset_core(env);
    env->wfi = 0;
}

int cpu_init(const char *cpu_model)
{
    /* dsPIC30F5011/5013 (and 6010-class parts share the layout): Y RAM 0x1000-0x17FF.
     * Other models can be added here. */
    if(cpu_model && strstr(cpu_model, "30f6")) {
        ydata_start = 0x1800;
        ydata_end = 0x27FF;
    }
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
