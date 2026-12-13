/*
 * AVR helpers: one instruction of the avr_core interpreter per call, interrupt entry.
 *
 * Cycle accounting: tlib counts one "instruction" per translated instruction; the step helper adds the
 * extra cycles of each instruction to the block's declared count, so with PerformanceInMips equal to the
 * clock in MHz the virtual time follows the AVR's cycle count (delay loops, bit-banged protocols).
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include "cpu.h"
#include "arch_callbacks.h"
#include "softmmu_exec.h"
#define HELPER_H
#include "helper.h"

static uint32_t room(CPUState *env);

/* Before an I/O access, add the cycles this block has executed so far to the executed count, so that a
 * peripheral that synchronises virtual time sees the exact cycle (e.g. TCNTn reads in delay loops). */
static void flush_cycles(void)
{
    CPUState *env = cpu;
    uint32_t done = env->tb_index + env->tb_extra;
    if(done <= env->tb_flushed) {
        return;
    }
    uint32_t delta = done - env->tb_flushed;
    uint32_t r = room(env);
    if(delta > r) {
        delta = r;
    }
    env->instructions_count_value += delta;
    env->instructions_count_total_value += delta;
    env->tb_flushed += delta;
}

static uint8_t bus_rd8(void *ctx, uint32_t a)
{
    a &= 0xFFFF;
    if(a < cpu->io_end) {
        flush_cycles();
    }
    return (uint8_t)ldub_data(AVR_DATA_BASE + a);
}

static void bus_wr8(void *ctx, uint32_t a, uint8_t v)
{
    a &= 0xFFFF;
    if(a < cpu->io_end) {
        flush_cycles();
    }
    stb_data(AVR_DATA_BASE + a, v);
}

static uint16_t bus_flash_rd16(void *ctx, uint32_t a)
{
    return (uint16_t)lduw_code(a & 0x3FFFFE);
}

static void bus_spm(void *ctx, uint32_t a, uint16_t v)
{
    tlib_avr_spm(a, v);
}

const avr_bus avr_tlib_bus = { NULL, bus_rd8, bus_wr8, bus_flash_rd16, bus_spm };

static void raise_exception(CPUState *env, uint32_t index)
{
    env->exception_index = index;
    cpu_loop_exit(env);
}

void HELPER(raise_exception)(CPUState *env, uint32_t index)
{
    raise_exception(env, index);
}

static uint32_t room(CPUState *env)
{
    return env->instructions_count_limit > env->instructions_count_value
           ? env->instructions_count_limit - env->instructions_count_value : 0;
}

/* Declare `count` instructions (cycles) executed in this block, within the CPU's remaining budget (the main
 * loop stops only when value == limit, so overshooting must not happen). */
static void declare(CPUState *env, uint32_t count, uint32_t minimum)
{
    uint32_t r = room(env);
    if(count > r) {
        uint32_t fits = r > minimum ? r : minimum;
        if(count > fits) {
            env->debt = count - fits;
        }
        count = fits;
    } else {
        env->debt = 0;
    }
    env->instructions_count_declaration = count;
}

/* Execute one instruction. `index` is its position in the translation block (0-based).
 * Returns 1 when execution continues at the next sequential instruction, 0 otherwise. */
uint32_t HELPER(step)(CPUState *env, uint32_t index)
{
    avr_state *s = &env->a;
    if(index == 0) {
        env->tb_extra = env->debt;
        env->debt = 0;
        env->tb_flushed = 0;
        env->tb_icount = env->instructions_count_declaration;
        /* the previous instruction is still running when this time slice ends: nothing else starts in it */
        uint32_t r = room(env);
        if(env->tb_extra >= r && r > 0) {
            env->debt = env->tb_extra - r;
            env->tb_extra = 0;
            env->instructions_count_declaration = r;
            return 0;
        }
    }
    env->tb_index = index;
    if(env->sleeping) {
        env->sleeping = 0;
        tlib_avr_wake();
    }
    uint32_t start = env->pc;
    uint32_t was_inhibited = env->inhibit;
    env->inhibit = 0;
    s->pc = start;
    uint32_t words = avr_insn_words((uint16_t)lduw_code(start & 0x3FFFFE));
    uint32_t i_before = s->sreg & AVR_SREG_I;
    uint32_t ev = avr_step(s, &avr_tlib_bus);
    if(ev & AVR_EV_UNDEF) {
        tlib_avr_undefined(start, s->last_insn);
        s->pc = start + 2;  /* executed as NOP */
    }
    env->pc = s->pc;
    if(s->cycles > 1) {
        env->tb_extra += s->cycles - 1;
    }
    int sequential = env->pc == start + 2 * words;
    /* an interrupt may become takeable: end the block so that the main loop can check */
    if((ev & AVR_EV_INHIBIT) || (!i_before && (s->sreg & AVR_SREG_I))) {
        env->inhibit = 1;
        sequential = 0;
    }
    if(was_inhibited) {
        sequential = 0;
    }
    /* a watchpoint hook or the debugger asked the CPU to stop: end the block after this instruction, so that the
     * halt is reported at the instruction after the access (not at the end of the block) */
    if(env->exit_request) {
        sequential = 0;
    }
    if(ev & AVR_EV_RETI) {
        tlib_avr_reti();
    }
    if(ev & AVR_EV_WDR) {
        tlib_avr_wdr();
    }
    if(ev & AVR_EV_SLEEP) {
        if(tlib_avr_sleep()) {
            declare(env, index + 1 + env->tb_extra - env->tb_flushed, 0);
            env->sleeping = 1;
            env->wfi = 1;
            tlib_on_cpu_power_down();
            env->exception_index = EXCP_WFI;     /* leave the execution loop until an interrupt */
            cpu_loop_exit(env);
        }
    }
    if(sequential) {
        /* the block header declared tb->icount; the block's total is that plus the extra cycles, less what
         * I/O accesses already added to the executed count */
        uint32_t total = env->tb_icount + env->tb_extra;
        declare(env, total > env->tb_flushed ? total - env->tb_flushed : 0, 0);
        return 1;
    }
    uint32_t total = index + 1 + env->tb_extra;
    declare(env, total > env->tb_flushed ? total - env->tb_flushed : 0, 0);
    return 0;
}

void do_unaligned_access(CPUState *env, target_ulong vaddr, int access_type, int mmu_idx, uintptr_t retaddr)
{
}

void arch_raise_mmu_fault_exception(CPUState *env, int errcode, int access_type, target_ulong address, void *retaddr)
{
    cpu_loop_exit_restore(env, (uintptr_t)retaddr, access_type != 2);
}

int arch_tlb_fill(CPUState *env, target_ulong addr, int access_type, int mmu_idx, void *retaddr, int no_page_fault,
                  int access_width, target_phys_addr_t *paddr)
{
    return cpu_handle_mmu_fault(env, addr, access_type, mmu_idx, access_width, no_page_fault, paddr);
}

void do_interrupt(CPUState *env)
{
    env->exception_index = -1;
}

/* Take the published pending vector when SREG.I is set (and not right after SEI/RETI). */
int process_interrupt(int interrupt_request, CPUState *env)
{
    if(tlib_is_in_debug_mode()) {
        return 0;
    }
    if(interrupt_request & CPU_INTERRUPT_RESET) {
        cpu_reset(env);
        return 1;
    }
    if(interrupt_request & CPU_INTERRUPT_HARD) {
        avr_state *s = &env->a;
        /* out of sleep the response takes longer (measured on an ATmega328P in idle mode) */
        uint32_t wakes = env->sleeping && !env->a.xt ? 6 : 0;
        if(env->sleeping) {
            env->sleeping = 0;
            tlib_avr_wake();
        }
        if(env->pending_vector > 0 && (s->sreg & AVR_SREG_I) && !env->inhibit) {
            int vector = env->pending_vector;
            s->pc = env->pc;
            avr_take_interrupt(s, &avr_tlib_bus, vector);
            env->pc = s->pc;
            env->wfi = 0;
            /* the interrupt response cycles */
            uint32_t r = room(env);
            uint32_t c = s->cycles + wakes < r ? s->cycles + wakes : r;
            env->debt += s->cycles + wakes - c;
            env->instructions_count_value += c;
            env->instructions_count_total_value += c;
            tlib_acknowledge_interrupt(vector);
            return 1;
        }
    }
    return 0;
}
