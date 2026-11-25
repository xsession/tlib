#pragma once

/*
 * TMS320C28x (C2000) CPU for tlib: FPU32 and VCU-I included.
 *
 * Instructions are executed by the interpreter in c28x_core.c (one helper call per
 * instruction); this file adapts it to tlib.
 *
 * The C28x is word addressed (16-bit words, 22-bit addresses on the F2806x). On the system
 * bus, word address a is byte address 2a: a 16-bit access at 2a, 32-bit accesses at 4k
 * (the core aligns them to an even word). tlib's PC is the bus address of the instruction.
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */

#if (TARGET_LONG_BITS == 32)
#ifdef TARGET_PHYS_ADDR_BITS
#undef TARGET_PHYS_ADDR_BITS
#endif
#define TARGET_PHYS_ADDR_BITS 32
#else
#error "Only 32-bit target word size is supported for C2000."
#endif

#define TARGET_PAGE_BITS            10
#define TARGET_PHYS_ADDR_SPACE_BITS 32

#include "cpu_registers.h"
#include "cpu-defs.h"
#include "c28x_core.h"

static inline uint32_t c2000_bus_pc(uint32_t word_pc) { return (word_pc & 0x3FFFFF) << 1; }
static inline uint32_t c2000_word_pc(uint32_t bus_pc) { return (bus_pc >> 1) & 0x3FFFFF; }

/* Exception indices */
#define EXCP_ILLEGAL 1
#define EXCP_ESTOP   2

#define CPU_INTERRUPT_RESET CPU_INTERRUPT_TGT_EXT_0

#define NB_MMU_MODES 1

/* +---------------------------------------+
 * | ALL FIELDS WHICH STATE MUST BE STORED |
 * | DURING SERIALIZATION SHOULD BE PLACED |
 * | BEFORE >CPU_COMMON< SECTION.          |
 * +---------------------------------------+ */
typedef struct CPUState {
    uint32_t pc;                /* bus address of the next instruction */
    c28_state c28;              /* architectural state, owned by c28x_core.c */
    uint32_t nmi_pending;
    uint32_t idle;              /* 1 between IDLE and wake-up */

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

/* IDLE ends on any enabled interrupt (IFR & IER), serviced or not (INTM), or an NMI. */
static inline bool cpu_has_work(CPUState *env)
{
    env->wfi = env->wfi && !is_interrupt_pending(env, CPU_INTERRUPT_HARD) && !env->nmi_pending;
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
void c2000_reset_core(CPUState *env);
void c2000_update_irq(CPUState *env);
