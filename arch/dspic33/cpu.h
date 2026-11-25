#pragma once

/*
 * dsPIC30F / dsPIC33F CPU for tlib.
 *
 * Instructions are executed by the interpreter in dspic30_core.c (one helper call
 * per instruction); this file only adapts it to tlib.
 *
 * Address map on the system bus:
 *   0x0000_0000-0x0000_FFFF  data space (SFRs, RAM); the core registers at
 *                            0x0000-0x0053 and INTCON1 (0x0080) live in the CPU
 *   DSPIC_PROG_BASE + 2*a    program word at ISA address a: 4 bytes, the 24-bit
 *                            instruction little-endian plus a phantom byte, i.e. the
 *                            byte layout of XC16 HEX files (whose byte address is 2*a)
 *
 * tlib's PC is the bus address of the instruction (DSPIC_PROG_BASE + 2*ISA PC).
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
#error "Only 32-bit target word size is supported for dsPIC."
#endif

#define TARGET_PAGE_BITS            10  /* 1 KB: RAM starts at 0x0800, SFRs below */
#define TARGET_PHYS_ADDR_SPACE_BITS 32

#include "cpu_registers.h"
#include "cpu-defs.h"
#include "dspic30_core.h"

#define DSPIC_PROG_BASE 0x01000000u

static inline uint32_t dspic_bus_pc(uint32_t isa_pc) { return DSPIC_PROG_BASE + 2u * (isa_pc & 0xFFFFFEu); }
static inline uint32_t dspic_isa_pc(uint32_t bus_pc) { return ((bus_pc - DSPIC_PROG_BASE) >> 1) & 0xFFFFFEu; }

/* Exception indices */
#define EXCP_UNDEF         1   /* undefined opcode: the device resets (RCON.IOPUWR) */
#define EXCP_BREAK         2   /* BREAK instruction / debugger breakpoint */

/* CPU_INTERRUPT_RESET piggy-backs on tlib's target ext 0 */
#define CPU_INTERRUPT_RESET CPU_INTERRUPT_TGT_EXT_0

#define NB_MMU_MODES 1

/* +---------------------------------------+
 * | ALL FIELDS WHICH STATE MUST BE STORED |
 * | DURING SERIALIZATION SHOULD BE PLACED |
 * | BEFORE >CPU_COMMON< SECTION.          |
 * +---------------------------------------+ */
typedef struct CPUState {
    uint32_t pc;                /* bus address of the next instruction */
    dspic30_state d30;          /* architectural state, owned by dspic30_core.c */

    /* Highest pending interrupt as published by the interrupt controller:
     * vector number (IVT entry 8 + irq) and priority 1..7, or irq -1 when none. */
    int32_t pending_irq;
    int32_t pending_priority;
    uint32_t power_save;         /* 1 between PWRSAV and wake-up */

    /* For the register interface: 32-bit views of 16-bit state, refreshed on access. */
    uint32_t reg_view;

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

/* An enabled interrupt (IEC set, priority > 0) wakes the CPU from Sleep/Idle whatever its
 * priority; whether it vectors is decided in process_interrupt. */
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
void dspic_reset_core(CPUState *env);
