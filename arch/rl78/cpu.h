#pragma once

/*
 * Renesas RL78 CPU for tlib. Instructions are executed by the interpreter in rl78_core.c, one helper call per
 * instruction; this file adapts it to tlib. Addresses are 20-bit bus addresses (bytes).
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
#error "Only 32-bit target word size is supported for RL78."
#endif

#define TARGET_PAGE_BITS            10
#define TARGET_PHYS_ADDR_SPACE_BITS 32

#include "cpu_registers.h"
#include "cpu-defs.h"
#include "rl78_core.h"

#define EXCP_ILLEGAL 1

#define CPU_INTERRUPT_RESET CPU_INTERRUPT_TGT_EXT_0

#define NB_MMU_MODES 1

/* +---------------------------------------+
 * | ALL FIELDS WHICH STATE MUST BE STORED |
 * | DURING SERIALIZATION SHOULD BE PLACED |
 * | BEFORE >CPU_COMMON< SECTION.          |
 * +---------------------------------------+ */
typedef struct CPUState {
    uint32_t pc;                /* the next instruction (20 bits) */
    rl78_state core;
    int32_t irq_vector;         /* the interrupt controller's choice: vector table address, or -1 */
    int32_t irq_level;          /* its priority level, 0 (highest) .. 3 */
    uint32_t mirror_lo, mirror_hi;   /* the flash mirror: [lo, hi] reads flash at address - 0xF0000 (0: none) */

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

/* HALT and STOP end on an interrupt request that is not masked (MK = 0), whatever IE says */
static inline bool cpu_has_work(CPUState *env)
{
    env->wfi = env->wfi && env->irq_vector < 0;
    return !env->wfi;
}

static inline void cpu_get_tb_cpu_state(CPUState *env, target_ulong *pc, target_ulong *cs_base, int *flags)
{
    *pc = env->pc;
    *cs_base = 0;
    *flags = 0;
}

static inline void cpu_pc_from_tb(CPUState *env, TranslationBlock *tb)
{
    env->pc = tb->pc;
}

void do_interrupt(CPUState *env);
extern const rl78_bus rl78_tlib_bus;
void rl78_update_irq(CPUState *env);
