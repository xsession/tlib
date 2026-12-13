/*
 * C2000 CPU: reset, init, MMU stubs.
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <string.h>
#include "cpu.h"
#include "infrastructure.h"
#include "arch_callbacks.h"

static uint8_t has_fpu = 1, has_vcu = 1, has_tmu = 0;

void c2000_reset_core(CPUState *env)
{
    env->c28.has_fpu = has_fpu;
    env->c28.has_vcu = has_vcu;
    env->c28.has_tmu = has_tmu;
    c28_reset(&env->c28);
    env->pc = c2000_bus_pc(env->c28.pc);
    env->nmi_pending = 0;
    env->idle = 0;
}

void cpu_reset(CPUState *env)
{
    c2000_reset_core(env);
    env->wfi = 0;
}

int cpu_init(const char *cpu_model)
{
    /* TMS320F2806x: C28x + FPU32 + VCU-I. Other models can switch the extensions off:
     * "c28x" (fixed point only), "c28x-fpu" (no VCU). The TMU came with the F2837x and is in
     * every later family: F28004x, F28002x, F28003x, F2838x, F280013x/15x, F28P6x. */
    static const char *const tmu_models[] = { "c28x-tmu", "tms320f28004", "tms320f28002", "tms320f28003", "tms320f28001",
                                              "tms320f2837", "tms320f2838", "tms320f28p" };
    for(unsigned i = 0; cpu_model && i < sizeof(tmu_models) / sizeof(tmu_models[0]); i++) {
        if(!strncmp(cpu_model, tmu_models[i], strlen(tmu_models[i]))) {
            has_tmu = 1;
        }
    }
    if(cpu_model && !strcmp(cpu_model, "c28x")) {
        has_fpu = 0;
        has_vcu = 0;
    } else if(cpu_model && !strcmp(cpu_model, "c28x-fpu")) {
        has_vcu = 0;
    }
    c28_decoder_init();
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
