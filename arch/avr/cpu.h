#pragma once

/*
 * AVR 8-bit CPU for tlib. Instructions run in the avr_core.c interpreter (one helper call per instruction).
 *
 * Address map on the system bus:
 *   0x000000-0x3FFFFF  program memory, byte addresses (the PC is a byte address)
 *   0x800000 + a       data-space address a (registers R0-R31, SREG, SP, RAMPZ and EIND live in the CPU)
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
#error "Only 32-bit target word size is supported for AVR."
#endif

#define TARGET_PAGE_BITS            8
#define TARGET_PHYS_ADDR_SPACE_BITS 32

#include "cpu_registers.h"
#include "cpu-defs.h"
#include "avr_core.h"

#define AVR_DATA_BASE 0x800000u

#define EXCP_UNDEF 1

#define CPU_INTERRUPT_RESET CPU_INTERRUPT_TGT_EXT_0

#define NB_MMU_MODES 1

typedef struct CPUState {
    uint32_t pc;            /* byte address of the next instruction (mirrors a.pc between instructions) */
    avr_state a;
    int32_t pending_vector; /* published by the C# side: lowest pending interrupt vector, or -1 */
    uint32_t inhibit;       /* one instruction runs after SEI/RETI before an interrupt is taken */
    uint32_t sleeping;
    uint32_t ramend;
    uint32_t tb_extra;      /* cycles beyond one per instruction in the current translation block */
    uint32_t tb_index;      /* position of the executing instruction in its block */
    uint32_t tb_icount;     /* the count the block header declared */
    uint32_t tb_flushed;    /* cycles of this block already added to the executed count (I/O accesses) */
    uint32_t debt;          /* cycles that did not fit into the last time slice: they count in the next block */
    uint32_t io_end;        /* data addresses below this are I/O registers */

    CPU_COMMON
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

/* Any pending enabled interrupt wakes the CPU from sleep. */
static inline bool cpu_has_work(CPUState *env)
{
    env->wfi = env->wfi && !is_interrupt_pending(env, CPU_INTERRUPT_HARD);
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
extern const avr_bus avr_tlib_bus;
