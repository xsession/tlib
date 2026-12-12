/*
 * CPU32 translation front-end: every instruction is one call into the cpu32_core interpreter (helper_step); a block
 * ends when control leaves the sequential path (jumps, exceptions, SR changes, interrupts).
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include "cpu.h"
#include "arch_callbacks.h"
#include "tb-helper.h"
#include "debug.h"

static TCGv cpu_pc;

void gen_sync_pc(DisasContext *dc)
{
    tcg_gen_movi_tl(cpu_pc, dc->base.pc);
}

void setup_disas_context(DisasContextBase *dc, CPUState *env)
{
    dc->mem_idx = cpu_mmu_index(env);
}

void translate_init(void)
{
    cpu_pc = tcg_global_mem_new(TCG_AREG0, offsetof(CPUState, pc), "PC");
}

int gen_breakpoint(DisasContextBase *base, CPUBreakpoint *bp)
{
    gen_sync_pc((DisasContext *)base);
    gen_helper_raise_exception(cpu_env, tcg_const_i32(EXCP_DEBUG));
    base->is_jmp = DISAS_JUMP;
    return 1;
}

static uint16_t code_read16(void *ctx, uint32_t a)
{
    return (uint16_t)lduw_code(a);
}

int gen_intermediate_code(CPUState *env, DisasContextBase *base)
{
    int len = (base->pc & 1) ? 2 : cpu32_length(code_read16, NULL, base->pc);
    uint32_t index = base->tb->icount - 1;                         /* already counted */

    tcg_gen_insn_start(base->pc);
    TCGv_i32 sequential = tcg_temp_new_i32();
    /* the helper checks the PC against the length: bits 0-15 position in the block, bits 16-23 length */
    TCGv_i32 arg = tcg_const_i32(index | (uint32_t)len << 16);
    gen_helper_step(sequential, cpu_env, arg);
    tcg_temp_free_i32(arg);

    /* not sequential: the helper has set the PC; end the block after this instruction */
    int next = gen_new_label();
    tcg_gen_brcondi_i32(TCG_COND_NE, sequential, 0, next);
    gen_exit_tb_no_chaining(base->tb);
    gen_set_label(next);
    tcg_temp_free_i32(sequential);

    base->tb->size += len;
    base->pc += len;
    if((base->pc & (TARGET_PAGE_SIZE - 1)) > TARGET_PAGE_SIZE - 12) {
        return 0;   /* the next instruction might cross into the next page */
    }
    return base->tb->icount < 64;  /* each instruction takes a TCG label: keep blocks well below TCG_MAX_LABELS */
}

void gen_intermediate_code_epilogue(CPUState *env, DisasContextBase *base)
{
    tcg_gen_movi_tl(cpu_pc, base->pc);
    gen_exit_tb_no_chaining(base->tb);
}

void restore_state_to_opc(CPUState *env, TranslationBlock *tb, target_ulong *data)
{
    env->pc = data[0];
}

void cpu_exec_prologue(CPUState *env)
{
}

void cpu_exec_epilogue(CPUState *env)
{
}
