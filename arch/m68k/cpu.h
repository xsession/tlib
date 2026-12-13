#pragma once

/*
 * Motorola CPU32 (68300 family) for tlib. Instructions run in the interpreter in cpu32_core.c, one helper call per
 * instruction; this file adapts it to tlib. The bus is big-endian (tlib built as m68k.be).
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */

#if (TARGET_LONG_BITS == 32)
#ifdef TARGET_PHYS_ADDR_BITS
#undef TARGET_PHYS_ADDR_BITS
#endif
#define TARGET_PHYS_ADDR_BITS 32
#else
#error "Only 32-bit target word size is supported for CPU32."
#endif

#define TARGET_PAGE_BITS            10
#define TARGET_PHYS_ADDR_SPACE_BITS 32

#include "cpu_registers.h"
#include "cpu-defs.h"
#include "cpu32_core.h"

#define CPU_INTERRUPT_RESET CPU_INTERRUPT_TGT_EXT_0

#define NB_MMU_MODES 1

/* +---------------------------------------+
 * | ALL FIELDS WHICH STATE MUST BE STORED |
 * | DURING SERIALIZATION SHOULD BE PLACED |
 * | BEFORE >CPU_COMMON< SECTION.          |
 * +---------------------------------------+ */
typedef struct CPUState {
    uint32_t pc;                /* the next instruction (mirrors core.pc between instructions) */
    cpu32_state core;
    int32_t irq_level;          /* the interrupt request level 0..7 from the system integration module */
    int32_t nmi_pending;        /* level 7 is edge sensitive: a rising edge to 7 */
    int32_t reset_pending;      /* fetch SSP (and the PC, unless it was set) from the vectors at the first step */
    int32_t pc_written;
    int32_t coldfire;           /* the model is a ColdFire ("mcf..."), not a CPU32 */

    /* ******* CPU_COMMON starts here ******* */

    CPU_COMMON

    /* ******* Fields after CPU_COMMON are not serialised ******* */

} CPUState;

#define MMU_USER_IDX     0
#define MMU_MODE0_SUFFIX _user

static inline int cpu_mmu_index(CPUState *env)
{
    return 0;
}

int cpu_handle_mmu_fault(CPUState *env, target_ulong address, int access_type, int mmu_idx, int access_width,
                         int no_page_fault, target_phys_addr_t *paddr);

#include "cpu-all.h"

typedef struct DisasContext {
    struct DisasContextBase base;
} DisasContext;

#include "exec-all.h"

static inline int cpu32_irq_wanted(CPUState *env)
{
    return env->nmi_pending || (env->irq_level > 0 && env->irq_level < 7 && cpu32_interrupt_allowed(&env->core, env->irq_level));
}

/* STOP and LPSTOP end on an interrupt the mask lets through */
static inline bool cpu_has_work(CPUState *env)
{
    env->wfi = env->wfi && !cpu32_irq_wanted(env);
    return !env->wfi;
}

static inline void cpu_get_tb_cpu_state(CPUState *env, target_ulong *pc, target_ulong *cs_base, int *flags)
{
    *pc = env->pc;
    *cs_base = 0;
    *flags = env->core.sr & CPU32_SR_S ? 1 : 0;
}

static inline void cpu_pc_from_tb(CPUState *env, TranslationBlock *tb)
{
    env->pc = tb->pc;
}

void do_interrupt(CPUState *env);
extern const cpu32_bus cpu32_tlib_bus;
void cpu32_update_irq(CPUState *env);
