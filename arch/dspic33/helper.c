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
static uint8_t family33f, family33e;

void dspic_reset_core(CPUState *env)
{
    dspic30_reset(&env->d30);
    env->d30.ydata_start = ydata_start;
    env->d30.ydata_end = ydata_end;
    if(family33f) {
        env->d30.family33f = 1;
        env->d30.intcon1_mask = 0xFFFE;       /* all trap enables and cause bits */
        env->d30.aivt_base = 0x104;
    }
    if(family33e) {
        /* dsPIC33E: SFRs to 0x0FFF, RAM from 0x1000, INTCON1 at 0x08C0, DSRPAG/DSWPAG reset to page 1 */
        env->d30.family33e = 1;
        env->d30.intcon1_addr = 0x08C0;
        env->d30.stack_base = 0x1000;
        env->d30.w[15] = 0x1000;
        env->d30.dsrpag = 0x001;
        env->d30.dswpag = 0x001;
    }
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
    /* dsPIC33FJ128MC802/GP802/GM802 (16 KB RAM): Y RAM 0x2800-0x47FF, the 2 KB DMA RAM at its top */
    /* dsPIC33E: 33ep512gp806 (52 KB RAM: X 0x1000-0x8FFF, Y 0x9000-0xDFFF incl. the DPSRAM),
     * 33ep128gm604 (16 KB: X 0x1000-0x2FFF, Y 0x3000-0x4FFF) */
    if(cpu_model && (strstr(cpu_model, "33ep") || strstr(cpu_model, "33ev"))) {
        family33f = 1;
        family33e = 1;
        if(strstr(cpu_model, "512")) {
            ydata_start = 0x9000;
            ydata_end = 0xDFFF;
        } else {
            ydata_start = 0x3000;
            ydata_end = 0x4FFF;
        }
    } else if(cpu_model && strstr(cpu_model, "33fj128")) {
        family33f = 1;
        ydata_start = 0x2800;
        ydata_end = 0x47FF;
    } else if(cpu_model && strstr(cpu_model, "33f")) {
        family33f = 1;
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
