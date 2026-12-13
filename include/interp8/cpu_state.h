/*
 * Shared tlib layer of the small 8-bit cores (PIC, 8051, STM8): an instruction runs as one call into a stand-alone
 * interpreter. The core's cpu.h defines CORE_STATE (the interpreter's state type) and includes this file.
 *
 * Time: a core counts its own cycles; ticks_per_cycle (16.16 fixed point) says how many "instructions" of
 * PerformanceInMips one cycle lasts, so that any clock, also one that changes while running, keeps virtual time.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#pragma once

#define TARGET_PAGE_BITS            8
#define TARGET_PHYS_ADDR_SPACE_BITS 24
#define NB_MMU_MODES                1
#define EXCP_UNDEF                  1

#include "cpu_registers.h"
#include "cpu-defs.h"

#define CPU_INTERRUPT_RESET CPU_INTERRUPT_TGT_EXT_0

typedef struct CPUState {
    uint32_t pc;                /* bus address of the next instruction */
    int32_t pending_vector;     /* published by the C# side: the interrupt to take, or -1 */
    uint32_t pending_level;
    uint32_t inhibit;           /* one more instruction runs before an interrupt is taken */
    uint32_t sleep_request;     /* the C# side stopped the clock (a write to a power register) */
    uint32_t sleeping;
    uint32_t ticks_per_cycle;   /* 16.16 */
    uint32_t tick_fraction;
    uint32_t debt;              /* ticks that did not fit in the last time slice */
    uint32_t tb_extra;          /* ticks beyond one per instruction in the current translation block */
    uint32_t tb_index, tb_icount, tb_flushed;

    CPU_COMMON

    CORE_STATE core;            /* after CPU_COMMON: not cleared or moved with it */
} CPUState;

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

/* what each core provides */
#define CORE_EV_SLEEP   0x01u   /* stop until an interrupt */
#define CORE_EV_INHIBIT 0x02u   /* the next instruction runs before any interrupt */
#define CORE_EV_UNDEF   0x04u   /* undefined opcode, executed as NOP */
#define CORE_EV_WAKE    0x08u   /* to the C# side: the clock runs again after a sleep */
/* bits from 0x100 on are the core's own: they are passed to the C# side */

void core_init(CORE_STATE *s, const char *model);
void core_reset(CORE_STATE *s);
/* executes one instruction at bus address pc; sets *next and *cycles, returns CORE_EV_* */
uint32_t core_execute(CORE_STATE *s, uint32_t pc, uint32_t *next, uint32_t *cycles);
/* bytes of the instruction at pc, and whether it always leaves the straight line */
int core_length(uint32_t pc, int *ends);
/* enters an interrupt if the core's own state allows it */
int core_interrupt(CORE_STATE *s, int vector, uint32_t level, uint32_t pc, uint32_t *next, uint32_t *cycles);
uint32_t core_peek(CORE_STATE *s, uint32_t address);
void core_poke(CORE_STATE *s, uint32_t address, uint32_t value);
void core_set_option(CORE_STATE *s, uint32_t key, uint32_t value);
/* called before an access to a peripheral: brings the executed time up to date */
void core_flush_cycles(void);
