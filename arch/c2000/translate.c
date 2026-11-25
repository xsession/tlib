/*
 * C2000 translation front-end: every instruction is one call into the c28x_core
 * interpreter (helper_step); a block ends when control leaves the sequential path.
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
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

static int ends_block(uint16_t w1)
{
    c28_insn d;
    uint16_t w2 = 0;
    c28_decode(w1, w2, &d);
    switch(d.op) {
    case OP_B: case OP_BF: case OP_SB: case OP_SBF_EQ: case OP_SBF_NEQ: case OP_SBF_TC: case OP_SBF_NTC:
    case OP_BANZ: case OP_BAR_EQ: case OP_BAR_NEQ: case OP_LB_22: case OP_LB_XAR7: case OP_LC_22: case OP_LC_XAR7:
    case OP_LCR_22: case OP_LCR_XARN: case OP_FFC: case OP_LRET: case OP_LRETE: case OP_LRETR: case OP_IRET:
    case OP_INTR: case OP_INTR_NMI: case OP_INTR_EMU: case OP_TRAP: case OP_IDLE: case OP_LOOPZ: case OP_LOOPNZ:
    case OP_XB_AL: case OP_XCALL_AL: case OP_XB_COND: case OP_XCALL_COND: case OP_XRETC: case OP_XB_ARPN:
    case OP_XCALL_ARPN: case OP_RPT_I8: case OP_RPT_L16: case OP_RPTB_L16: case OP_RPTB_I16: case OP_ITRAP0:
    case OP_ITRAP1: case OP_INVALID:
        return 1;
    default:
        return 0;
    }
}

int gen_intermediate_code(CPUState *env, DisasContextBase *base)
{
    uint16_t w1 = (uint16_t)lduw_code(base->pc);
    int words = c28_insn_words(w1);
    uint32_t index = base->tb->icount - 1;                         /* already counted */

    tcg_gen_insn_start(base->pc);
    TCGv_i32 sequential = tcg_temp_new_i32();
    TCGv_i32 position = tcg_const_i32(index);
    gen_helper_step(sequential, cpu_env, position);
    tcg_temp_free_i32(position);

    /* not sequential: the helper has set the PC; end the block after this instruction */
    int next = gen_new_label();
    tcg_gen_brcondi_i32(TCG_COND_NE, sequential, 0, next);
    gen_exit_tb_no_chaining(base->tb);
    gen_set_label(next);
    tcg_temp_free_i32(sequential);

    base->tb->size += 2 * words;
    base->pc += 2 * words;
    if((base->pc & (TARGET_PAGE_SIZE - 1)) < 4) {
        return 0;   /* do not cross into the next page with a two-word instruction */
    }
    return !ends_block(w1);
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
