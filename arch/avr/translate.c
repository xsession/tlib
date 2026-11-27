/*
 * AVR translation front-end: every instruction is one call into the avr_core interpreter (helper_step).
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

static int ends_block(uint16_t w)
{
    if((w & 0xE000) == 0xC000) {
        return 1;   /* RJMP, RCALL */
    }
    if((w & 0xF800) == 0xF000) {
        return 1;   /* BRBS, BRBC */
    }
    if((w & 0xFE0C) == 0x940C) {
        return 1;   /* JMP, CALL */
    }
    switch(w) {
    case 0x9409: case 0x9419: case 0x9509: case 0x9519:     /* IJMP, EIJMP, ICALL, EICALL */
    case 0x9508: case 0x9518: case 0x9588:                  /* RET, RETI, SLEEP */
        return 1;
    default:
        break;
    }
    /* skips (CPSE, SBRC/SBRS, SBIC/SBIS) end the block at run time when they skip */
    return 0;
}

int gen_intermediate_code(CPUState *env, DisasContextBase *base)
{
    uint16_t insn = (uint16_t)lduw_code(base->pc & 0x3FFFFE);
    int words = avr_insn_words(insn);
    uint32_t index = base->tb->icount - 1;

    tcg_gen_insn_start(base->pc);
    TCGv_i32 sequential = tcg_temp_new_i32();
    TCGv_i32 position = tcg_const_i32(index);
    gen_helper_step(sequential, cpu_env, position);
    tcg_temp_free_i32(position);

    /* not sequential: the helper has set the PC and the declared count; end the block */
    int next = gen_new_label();
    tcg_gen_brcondi_i32(TCG_COND_NE, sequential, 0, next);
    gen_exit_tb_no_chaining(base->tb);
    gen_set_label(next);
    tcg_temp_free_i32(sequential);

    base->tb->size += 2 * words;
    base->pc += 2 * words;
    if((base->pc & (TARGET_PAGE_SIZE - 1)) < 4) {
        return 0;
    }
    return !ends_block(insn);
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
