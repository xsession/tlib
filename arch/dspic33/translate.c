/*
 * dsPIC translation front-end: every instruction is one call into the dspic30_core
 * interpreter (helper_step), and every translation block holds one instruction, so
 * interrupts, traps, REPEAT/DO and skips are all resolved by the interpreter.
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

int gen_intermediate_code(CPUState *env, DisasContextBase *base)
{
    uint32_t insn = ldl_code(base->pc) & 0xFFFFFFu;
    uint8_t op = (uint8_t)(insn >> 16);
    int words = (op == 0x02 || op == 0x04 || op == 0x08) ? 2 : 1;   /* CALL, GOTO, DO */
    uint32_t index = base->tb->icount - 1;                         /* already counted */

    tcg_gen_insn_start(base->pc);
    TCGv_i32 sequential = tcg_temp_new_i32();
    TCGv_i32 position = tcg_const_i32(index);
    gen_helper_step(sequential, cpu_env, position);
    tcg_temp_free_i32(position);

    /* not sequential: the helper has set the PC; end the block after this instruction */
    int next = gen_new_label();
    tcg_gen_brcondi_i32(TCG_COND_NE, sequential, 0, next);
    TCGv_i32 executed = tcg_const_i32(index + 1);
    tcg_gen_st_i32(executed, cpu_env, offsetof(CPUState, instructions_count_declaration));
    tcg_temp_free_i32(executed);
    gen_exit_tb_no_chaining(base->tb);
    gen_set_label(next);
    tcg_temp_free_i32(sequential);

    base->tb->size += 4 * words;
    base->pc += 4 * words;
    /* stop at page boundaries and on instructions that change control flow anyway */
    if((base->pc & (TARGET_PAGE_SIZE - 1)) < 8 && (base->pc & (TARGET_PAGE_SIZE - 1)) < 4 * words) {
        return 0;
    }
    switch(op) {
    case 0x01: case 0x02: case 0x04: case 0x05: case 0x06: case 0x07: case 0x09: case 0xFE:
        return 0;   /* computed branches, CALL, GOTO, RETLW/RETURN/RETFIE, RCALL, REPEAT, RESET/PWRSAV */
    default:
        return 1;
    }
}

void gen_intermediate_code_epilogue(CPUState *env, DisasContextBase *base)
{
    /* fell through the last instruction: continue at the next one */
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
