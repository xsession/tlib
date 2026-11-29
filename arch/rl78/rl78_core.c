/*
 * Renesas RL78 core (RL78-S2): decoder, interpreter and disassembler. See rl78_core.h.
 *
 * Instruction set from the RL78 Family User's Manual: Software (R01US0015); opcode maps 1 (no prefix), 2 (0x61),
 * 3 (0x71, bit manipulation) and 4 (0x31, bit test branches and shifts), with the ES: prefix (0x11).
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <stdio.h>
#include <string.h>

#include "rl78_core.h"

enum {
    OP_INVALID, OP_MOV, OP_ADD, OP_ADDC, OP_SUB, OP_SUBC, OP_AND, OP_OR, OP_XOR, OP_CMP, OP_XCH, OP_INC, OP_DEC,
    OP_MOVS, OP_MOV1, OP_AND1, OP_OR1, OP_XOR1, OP_NOT1, OP_BR, OP_BCOND, OP_BT, OP_BF, OP_BTCLR, OP_CALL,
    OP_CALLT, OP_RET, OP_RETI, OP_RETB, OP_BRK, OP_SKIP, OP_HALT, OP_STOP, OP_NOP, OP_SEL, OP_MULU, OP_PUSH,
    OP_POP, OP_ROL, OP_ROLC, OP_ROR, OP_RORC, OP_SHL, OP_SHR, OP_SAR,
};

enum { C_C, C_NC, C_Z, C_NZ, C_H, C_NH };

#define F_Z  RL78_PSW_Z
#define F_AC RL78_PSW_AC
#define F_CY RL78_PSW_CY
#define F_ZAC (F_Z | F_AC)
#define F_ZACCY (F_Z | F_AC | F_CY)

/* ---- decoding ---------------------------------------------------------------------------------------------- */

typedef struct {
    const rl78_bus *bus;
    uint32_t pc;
    int n;
} fetcher;

static uint32_t fb(fetcher *f)
{
    return f->bus->fetch(f->bus->ctx, (f->pc + f->n++) & 0xFFFFF);
}

static uint32_t fw(fetcher *f)
{
    uint32_t lo = fb(f);
    return lo | (fb(f) << 8);
}

static rl78_operand o_none(void) { rl78_operand o = { RL78_OT_NONE, 0, 0, -1, 0, 0, 0 }; return o; }
static rl78_operand o_r8(int r) { rl78_operand o = o_none(); o.type = RL78_OT_R8; o.reg = r; return o; }
static rl78_operand o_r16(int r) { rl78_operand o = o_none(); o.type = RL78_OT_R16; o.reg = r; return o; }
static rl78_operand o_imm(uint32_t v) { rl78_operand o = o_none(); o.type = RL78_OT_IMM; o.val = v; return o; }
static rl78_operand o_cy(void) { rl78_operand o = o_none(); o.type = RL78_OT_CY; return o; }
static rl78_operand o_sp(void) { rl78_operand o = o_none(); o.type = RL78_OT_SP; return o; }

static rl78_operand o_mem(int mode, uint32_t val)
{
    rl78_operand o = o_none();
    o.type = RL78_OT_MEM;
    o.mode = mode;
    o.val = val;
    return o;
}

static uint32_t saddr_address(uint32_t b) { return b < 0x20 ? 0xFFF00 + b : 0xFFE00 + b; }

static rl78_operand o_saddr(fetcher *f) { return o_mem(RL78_MM_FIXED, saddr_address(fb(f))); }

static rl78_operand o_sfr(fetcher *f)
{
    rl78_operand o = o_mem(RL78_MM_FIXED, 0xFFF00 + fb(f));
    o.sfr = 1;
    return o;
}

static rl78_operand o_abs(fetcher *f) { return o_mem(RL78_MM_ABS16, fw(f)); }

static rl78_operand o_bit(rl78_operand o, int bit) { o.bit = bit; return o; }

#define SET(opc, nm) (in->op = (opc), in->name = (nm))
#define ALU(opc, nm, fl) (SET(opc, nm), in->flags = (fl))

/* the eight ALU operations of the 0x0A-0x0F / 0x1A-0x1F ... rows: column 0xA-0xF */
static int alu_row(int hi, int *op, const char **nm)
{
    static const int ops[8] = { OP_ADD, OP_ADDC, OP_SUB, OP_SUBC, OP_CMP, OP_AND, OP_OR, OP_XOR };
    static const char *names[8] = { "add", "addc", "sub", "subc", "cmp", "and", "or", "xor" };
    static const int rows[8] = { 0x0, 0x1, 0x2, 0x3, 0x4, 0x5, 0x6, 0x7 };
    for(int i = 0; i < 8; i++) {
        if(rows[i] == hi) {
            *op = ops[i];
            *nm = names[i];
            return 1;
        }
    }
    return 0;
}

static int alu_flags(int op)
{
    switch(op) {
    case OP_AND: case OP_OR: case OP_XOR: return F_Z;
    default: return F_ZACCY;
    }
}

static void branch_rel8(fetcher *f, rl78_insn *in, uint32_t start)
{
    int8_t d = (int8_t)fb(f);
    in->target = (start + f->n + d) & 0xFFFFF;          /* f->n: the whole length so far */
}

static int decode_map2(fetcher *f, rl78_insn *in, uint32_t start)
{
    uint32_t b = fb(f);
    int lo = b & 0x0F, hi = b >> 4;
    int op;
    const char *nm;

    if(hi <= 0x7) {
        if(!alu_row(hi, &op, &nm)) {
            return 0;
        }
        if(lo < 8) {                                    /* op r, a */
            ALU(op, nm, alu_flags(op));
            in->d = o_r8(lo);
            in->s = o_r8(RL78_A);
            return 1;
        }
        if(lo != 9) {                                   /* op a, r */
            ALU(op, nm, alu_flags(op));
            in->d = o_r8(RL78_A);
            in->s = o_r8(lo & 7);
            return 1;
        }
        switch(hi) {                                    /* the x9 column */
        case 0x0: ALU(OP_ADD, "addw", F_ZACCY); in->word = 1; in->d = o_r16(RL78_AX); in->s = o_mem(RL78_MM_HL_D, fb(f)); return 1;
        case 0x2: ALU(OP_SUB, "subw", F_ZACCY); in->word = 1; in->d = o_r16(RL78_AX); in->s = o_mem(RL78_MM_HL_D, fb(f)); return 1;
        case 0x4: ALU(OP_CMP, "cmpw", F_ZACCY); in->word = 1; in->d = o_r16(RL78_AX); in->s = o_mem(RL78_MM_HL_D, fb(f)); return 1;
        case 0x5: ALU(OP_INC, "inc", F_ZAC); in->d = o_mem(RL78_MM_HL_D, fb(f)); return 1;
        case 0x6: ALU(OP_DEC, "dec", F_ZAC); in->d = o_mem(RL78_MM_HL_D, fb(f)); return 1;
        case 0x7: SET(OP_INC, "incw"); in->word = 1; in->d = o_mem(RL78_MM_HL_D, fb(f)); return 1;
        default: return 0;
        }
    }
    /* 1nnn 01mm: CALLT */
    if((b & 0x8C) == 0x84) {
        SET(OP_CALLT, "callt");
        in->d = o_mem(RL78_MM_CALLT, 0x80 + (b & 3) * 16 + ((b >> 4) & 7) * 2);
        return 1;
    }
    /* the ALU on [HL+B] (x0) and [HL+C] (x2) */
    if(lo == 0x0 || lo == 0x2) {
        static const int ops[8] = { OP_ADD, OP_ADDC, OP_SUB, OP_SUBC, OP_CMP, OP_AND, OP_OR, OP_XOR };
        static const char *names[8] = { "add", "addc", "sub", "subc", "cmp", "and", "or", "xor" };
        ALU(ops[hi - 8], names[hi - 8], alu_flags(ops[hi - 8]));
        in->d = o_r8(RL78_A);
        in->s = o_mem(lo == 0 ? RL78_MM_HL_B : RL78_MM_HL_C, 0);
        return 1;
    }
    switch(b) {
    case 0x88: case 0x8A: case 0x8B: case 0x8C: case 0x8D: case 0x8E: case 0x8F:
        SET(OP_XCH, "xch"); in->d = o_r8(RL78_A); in->s = o_r8(b & 7); return 1;
    case 0x89: SET(OP_DEC, "decw"); in->word = 1; in->d = o_mem(RL78_MM_HL_D, fb(f)); return 1;
    case 0xA8: SET(OP_XCH, "xch"); in->d = o_r8(RL78_A); in->s = o_saddr(f); return 1;
    case 0xA9: SET(OP_XCH, "xch"); in->d = o_r8(RL78_A); in->s = o_mem(RL78_MM_HL_C, 0); return 1;
    case 0xAA: SET(OP_XCH, "xch"); in->d = o_r8(RL78_A); in->s = o_abs(f); return 1;
    case 0xAB: SET(OP_XCH, "xch"); in->d = o_r8(RL78_A); in->s = o_sfr(f); return 1;
    case 0xAC: SET(OP_XCH, "xch"); in->d = o_r8(RL78_A); in->s = o_mem(RL78_MM_HL, 0); return 1;
    case 0xAD: SET(OP_XCH, "xch"); in->d = o_r8(RL78_A); in->s = o_mem(RL78_MM_HL_D, fb(f)); return 1;
    case 0xAE: SET(OP_XCH, "xch"); in->d = o_r8(RL78_A); in->s = o_mem(RL78_MM_DE, 0); return 1;
    case 0xAF: SET(OP_XCH, "xch"); in->d = o_r8(RL78_A); in->s = o_mem(RL78_MM_DE_D, fb(f)); return 1;
    case 0xB8: SET(OP_MOV, "mov"); in->d = o_mem(RL78_MM_FIXED, 0xFFFFD); in->d.sfr = 1; in->s = o_saddr(f); return 1;
    case 0xB9: SET(OP_XCH, "xch"); in->d = o_r8(RL78_A); in->s = o_mem(RL78_MM_HL_B, 0); return 1;
    case 0xC3: SET(OP_BCOND, "bh"); in->cond = C_H; branch_rel8(f, in, start); return 1;
    case 0xD3: SET(OP_BCOND, "bnh"); in->cond = C_NH; branch_rel8(f, in, start); return 1;
    case 0xC8: SET(OP_SKIP, "skc"); in->cond = C_C; return 1;
    case 0xD8: SET(OP_SKIP, "sknc"); in->cond = C_NC; return 1;
    case 0xE3: SET(OP_SKIP, "skh"); in->cond = C_H; return 1;
    case 0xE8: SET(OP_SKIP, "skz"); in->cond = C_Z; return 1;
    case 0xF3: SET(OP_SKIP, "sknh"); in->cond = C_NH; return 1;
    case 0xF8: SET(OP_SKIP, "sknz"); in->cond = C_NZ; return 1;
    case 0xC9: SET(OP_MOV, "mov"); in->d = o_r8(RL78_A); in->s = o_mem(RL78_MM_HL_B, 0); return 1;
    case 0xE9: SET(OP_MOV, "mov"); in->d = o_r8(RL78_A); in->s = o_mem(RL78_MM_HL_C, 0); return 1;
    case 0xD9: SET(OP_MOV, "mov"); in->d = o_mem(RL78_MM_HL_B, 0); in->s = o_r8(RL78_A); return 1;
    case 0xF9: SET(OP_MOV, "mov"); in->d = o_mem(RL78_MM_HL_C, 0); in->s = o_r8(RL78_A); return 1;
    case 0xCA: case 0xDA: case 0xEA: case 0xFA:
        SET(OP_CALL, "call"); in->d = o_r16((b >> 4) & 3); return 1;
    case 0xCB: SET(OP_BR, "br"); in->d = o_r16(RL78_AX); return 1;
    case 0xCC: SET(OP_BRK, "brk"); return 1;
    case 0xCD: SET(OP_POP, "pop"); in->word = 1; in->d = o_mem(RL78_MM_FIXED, 0xFFFFA); in->d.sfr = 1; return 1;
    case 0xDD: SET(OP_PUSH, "push"); in->word = 1; in->s = o_mem(RL78_MM_FIXED, 0xFFFFA); in->s.sfr = 1; return 1;
    case 0xCE: ALU(OP_MOVS, "movs", F_Z | F_CY); in->d = o_mem(RL78_MM_HL_D, fb(f)); in->s = o_r8(RL78_X); return 1;
    case 0xDE: ALU(OP_CMP, "cmps", F_ZACCY); in->d = o_r8(RL78_X); in->s = o_mem(RL78_MM_HL_D, fb(f)); return 1;
    case 0xCF: case 0xDF: case 0xEF: case 0xFF:
        SET(OP_SEL, "sel"); in->d = o_imm((b >> 4) & 3); return 1;
    case 0xDB: SET(OP_ROR, "ror"); in->d = o_r8(RL78_A); in->cnt = 1; return 1;
    case 0xEB: SET(OP_ROL, "rol"); in->d = o_r8(RL78_A); in->cnt = 1; return 1;
    case 0xFB: SET(OP_RORC, "rorc"); in->d = o_r8(RL78_A); in->cnt = 1; return 1;
    case 0xDC: SET(OP_ROLC, "rolc"); in->d = o_r8(RL78_A); in->cnt = 1; return 1;
    case 0xEE: SET(OP_ROLC, "rolwc"); in->word = 1; in->d = o_r16(RL78_AX); in->cnt = 1; return 1;
    case 0xFE: SET(OP_ROLC, "rolwc"); in->word = 1; in->d = o_r16(RL78_BC); in->cnt = 1; return 1;
    case 0xEC: SET(OP_RETB, "retb"); return 1;
    case 0xFC: SET(OP_RETI, "reti"); return 1;
    case 0xED: SET(OP_HALT, "halt"); return 1;
    case 0xFD: SET(OP_STOP, "stop"); return 1;
    }
    return 0;
}

static int decode_map3(fetcher *f, rl78_insn *in)
{
    uint32_t b = fb(f);
    int bit = (b >> 4) & 7, lo = b & 0x0F;
    if(!(b & 0x80)) {
        rl78_operand m;
        switch(lo) {
        case 0x0: SET(OP_MOV1, "set1"); in->d = o_bit(o_abs(f), bit); in->s = o_imm(1); return 1;
        case 0x8: SET(OP_MOV1, "clr1"); in->d = o_bit(o_abs(f), bit); in->s = o_imm(0); return 1;
        }
        m = (lo & 8) ? o_sfr(f) : o_saddr(f);
        m = o_bit(m, bit);
        switch(lo & 7) {
        case 1: SET(OP_MOV1, "mov1"); in->d = m; in->s = o_cy(); return 1;
        case 2: SET(OP_MOV1, "set1"); in->d = m; in->s = o_imm(1); return 1;
        case 3: SET(OP_MOV1, "clr1"); in->d = m; in->s = o_imm(0); return 1;
        case 4: SET(OP_MOV1, "mov1"); in->d = o_cy(); in->s = m; return 1;
        case 5: SET(OP_AND1, "and1"); in->d = o_cy(); in->s = m; return 1;
        case 6: SET(OP_OR1, "or1"); in->d = o_cy(); in->s = m; return 1;
        case 7: SET(OP_XOR1, "xor1"); in->d = o_cy(); in->s = m; return 1;
        }
        return 0;
    }
    if(b == 0x80) { SET(OP_MOV1, "set1"); in->d = o_cy(); in->s = o_imm(1); return 1; }
    if(b == 0x88) { SET(OP_MOV1, "clr1"); in->d = o_cy(); in->s = o_imm(0); return 1; }
    if(b == 0xC0) { SET(OP_NOT1, "not1"); in->d = o_cy(); return 1; }
    if(lo == 0x0 || lo == 0x8) {
        return 0;
    }
    rl78_operand m = o_bit((lo & 8) ? o_r8(RL78_A) : o_mem(RL78_MM_HL, 0), bit);
    switch(lo & 7) {
    case 1: SET(OP_MOV1, "mov1"); in->d = m; in->s = o_cy(); return 1;
    case 2: SET(OP_MOV1, "set1"); in->d = m; in->s = o_imm(1); return 1;
    case 3: SET(OP_MOV1, "clr1"); in->d = m; in->s = o_imm(0); return 1;
    case 4: SET(OP_MOV1, "mov1"); in->d = o_cy(); in->s = m; return 1;
    case 5: SET(OP_AND1, "and1"); in->d = o_cy(); in->s = m; return 1;
    case 6: SET(OP_OR1, "or1"); in->d = o_cy(); in->s = m; return 1;
    case 7: SET(OP_XOR1, "xor1"); in->d = o_cy(); in->s = m; return 1;
    }
    return 0;
}

static int decode_map4(fetcher *f, rl78_insn *in, uint32_t start)
{
    uint32_t b = fb(f);
    int bit = (b >> 4) & 7, lo = b & 0x0F, cnt = (b >> 4) & 0xF;
    if(lo <= 5) {
        static const int ops[3] = { OP_BTCLR, OP_BT, OP_BF };
        static const char *names[3] = { "btclr", "bt", "bf" };
        SET(ops[lo >> 1], names[lo >> 1]);
        if(lo & 1) {
            in->s = o_bit((b & 0x80) ? o_mem(RL78_MM_HL, 0) : o_r8(RL78_A), bit);
        } else {
            in->s = o_bit((b & 0x80) ? o_sfr(f) : o_saddr(f), bit);
        }
        branch_rel8(f, in, start);
        return 1;
    }
    switch(lo) {
    case 0x7: case 0x8: case 0x9: case 0xA: case 0xB:
        if(b & 0x80) {
            return 0;
        }
        in->cnt = cnt & 7;
        if(lo <= 0x9) {
            SET(OP_SHL, "shl");
            in->d = o_r8(lo == 0x7 ? RL78_C : lo == 0x8 ? RL78_B : RL78_A);
        } else {
            SET(lo == 0xA ? OP_SHR : OP_SAR, lo == 0xA ? "shr" : "sar");
            in->d = o_r8(RL78_A);
        }
        return 1;
    case 0xC: case 0xD:
        SET(OP_SHL, "shlw"); in->word = 1; in->cnt = cnt; in->d = o_r16(lo == 0xC ? RL78_BC : RL78_AX); return 1;
    case 0xE:
        SET(OP_SHR, "shrw"); in->word = 1; in->cnt = cnt; in->d = o_r16(RL78_AX); return 1;
    case 0xF:
        SET(OP_SAR, "sarw"); in->word = 1; in->cnt = cnt; in->d = o_r16(RL78_AX); return 1;
    }
    return 0;
}

static int decode_map1(fetcher *f, rl78_insn *in, uint32_t start)
{
    uint32_t b = fb(f);
    int lo = b & 0x0F, hi = b >> 4;
    int op;
    const char *nm;

    /* the ALU block: rows 0-7, columns A-F (0x0A saddr,#; 0x0B a,saddr; 0x0C a,#; 0x0D a,[hl]; 0x0E a,[hl+b];
     * 0x0F a,!addr16) */
    if(hi <= 7 && lo >= 0xA && alu_row(hi, &op, &nm)) {
        ALU(op, nm, alu_flags(op));
        switch(lo) {
        case 0xA: in->d = o_saddr(f); in->s = o_imm(fb(f)); return 1;
        case 0xB: in->d = o_r8(RL78_A); in->s = o_saddr(f); return 1;
        case 0xC: in->d = o_r8(RL78_A); in->s = o_imm(fb(f)); return 1;
        case 0xD: in->d = o_r8(RL78_A); in->s = o_mem(RL78_MM_HL, 0); return 1;
        case 0xE: in->d = o_r8(RL78_A); in->s = o_mem(RL78_MM_HL_D, fb(f)); return 1;
        case 0xF: in->d = o_r8(RL78_A); in->s = o_abs(f); return 1;
        }
    }
    switch(b) {
    case 0x00: SET(OP_NOP, "nop"); return 1;
    case 0x01: case 0x03: case 0x05: case 0x07:
        ALU(OP_ADD, "addw", F_ZACCY); in->word = 1; in->d = o_r16(RL78_AX); in->s = o_r16((b >> 1) & 3); return 1;
    case 0x21: case 0x23: case 0x25: case 0x27:
        ALU(OP_SUB, "subw", F_ZACCY); in->word = 1; in->d = o_r16(RL78_AX); in->s = o_r16((b >> 1) & 3); return 1;
    case 0x43: case 0x45: case 0x47:
        ALU(OP_CMP, "cmpw", F_ZACCY); in->word = 1; in->d = o_r16(RL78_AX); in->s = o_r16((b >> 1) & 3); return 1;
    case 0x02: case 0x22: case 0x42:
        ALU(b == 0x02 ? OP_ADD : b == 0x22 ? OP_SUB : OP_CMP, b == 0x02 ? "addw" : b == 0x22 ? "subw" : "cmpw", F_ZACCY);
        in->word = 1; in->d = o_r16(RL78_AX); in->s = o_abs(f); return 1;
    case 0x04: case 0x24: case 0x44:
        ALU(b == 0x04 ? OP_ADD : b == 0x24 ? OP_SUB : OP_CMP, b == 0x04 ? "addw" : b == 0x24 ? "subw" : "cmpw", F_ZACCY);
        in->word = 1; in->d = o_r16(RL78_AX); in->s = o_imm(fw(f)); return 1;
    case 0x06: case 0x26: case 0x46:
        ALU(b == 0x06 ? OP_ADD : b == 0x26 ? OP_SUB : OP_CMP, b == 0x06 ? "addw" : b == 0x26 ? "subw" : "cmpw", F_ZACCY);
        in->word = 1; in->d = o_r16(RL78_AX); in->s = o_saddr(f); return 1;
    case 0x10: case 0x20:
        ALU(b == 0x10 ? OP_ADD : OP_SUB, b == 0x10 ? "addw" : "subw", F_ZACCY);
        in->word = 1; in->d = o_sp(); in->s = o_imm(fb(f)); return 1;
    case 0x08: SET(OP_XCH, "xch"); in->d = o_r8(RL78_A); in->s = o_r8(RL78_X); return 1;
    case 0x09: SET(OP_MOV, "mov"); in->d = o_r8(RL78_A); in->s = o_mem(RL78_MM_B_W, fw(f)); return 1;
    case 0x29: SET(OP_MOV, "mov"); in->d = o_r8(RL78_A); in->s = o_mem(RL78_MM_C_W, fw(f)); return 1;
    case 0x49: SET(OP_MOV, "mov"); in->d = o_r8(RL78_A); in->s = o_mem(RL78_MM_BC_W, fw(f)); return 1;
    case 0x18: SET(OP_MOV, "mov"); in->d = o_mem(RL78_MM_B_W, fw(f)); in->s = o_r8(RL78_A); return 1;
    case 0x28: SET(OP_MOV, "mov"); in->d = o_mem(RL78_MM_C_W, fw(f)); in->s = o_r8(RL78_A); return 1;
    case 0x48: SET(OP_MOV, "mov"); in->d = o_mem(RL78_MM_BC_W, fw(f)); in->s = o_r8(RL78_A); return 1;
    case 0x19: SET(OP_MOV, "mov"); in->d = o_mem(RL78_MM_B_W, fw(f)); in->s = o_imm(fb(f)); return 1;
    case 0x38: SET(OP_MOV, "mov"); in->d = o_mem(RL78_MM_C_W, fw(f)); in->s = o_imm(fb(f)); return 1;
    case 0x39: SET(OP_MOV, "mov"); in->d = o_mem(RL78_MM_BC_W, fw(f)); in->s = o_imm(fb(f)); return 1;
    case 0x12: case 0x14: case 0x16:
        SET(OP_MOV, "movw"); in->word = 1; in->d = o_r16((b >> 1) & 3); in->s = o_r16(RL78_AX); return 1;
    case 0x13: case 0x15: case 0x17:
        SET(OP_MOV, "movw"); in->word = 1; in->d = o_r16(RL78_AX); in->s = o_r16((b >> 1) & 3); return 1;
    case 0x30: case 0x32: case 0x34: case 0x36:
        SET(OP_MOV, "movw"); in->word = 1; in->d = o_r16((b >> 1) & 3); in->s = o_imm(fw(f)); return 1;
    case 0x33: case 0x35: case 0x37:
        SET(OP_XCH, "xchw"); in->word = 1; in->d = o_r16(RL78_AX); in->s = o_r16((b >> 1) & 3); return 1;
    case 0x40: ALU(OP_CMP, "cmp", F_ZACCY); in->d = o_abs(f); in->s = o_imm(fb(f)); return 1;
    case 0x41: SET(OP_MOV, "mov"); in->d = o_mem(RL78_MM_FIXED, 0xFFFFD); in->d.sfr = 1; in->s = o_imm(fb(f)); return 1;
    case 0x58: SET(OP_MOV, "movw"); in->word = 1; in->d = o_mem(RL78_MM_B_W, fw(f)); in->s = o_r16(RL78_AX); return 1;
    case 0x68: SET(OP_MOV, "movw"); in->word = 1; in->d = o_mem(RL78_MM_C_W, fw(f)); in->s = o_r16(RL78_AX); return 1;
    case 0x78: SET(OP_MOV, "movw"); in->word = 1; in->d = o_mem(RL78_MM_BC_W, fw(f)); in->s = o_r16(RL78_AX); return 1;
    case 0x59: SET(OP_MOV, "movw"); in->word = 1; in->d = o_r16(RL78_AX); in->s = o_mem(RL78_MM_B_W, fw(f)); return 1;
    case 0x69: SET(OP_MOV, "movw"); in->word = 1; in->d = o_r16(RL78_AX); in->s = o_mem(RL78_MM_C_W, fw(f)); return 1;
    case 0x79: SET(OP_MOV, "movw"); in->word = 1; in->d = o_r16(RL78_AX); in->s = o_mem(RL78_MM_BC_W, fw(f)); return 1;
    case 0x88: SET(OP_MOV, "mov"); in->d = o_r8(RL78_A); in->s = o_mem(RL78_MM_SP_D, fb(f)); return 1;
    case 0x89: SET(OP_MOV, "mov"); in->d = o_r8(RL78_A); in->s = o_mem(RL78_MM_DE, 0); return 1;
    case 0x8A: SET(OP_MOV, "mov"); in->d = o_r8(RL78_A); in->s = o_mem(RL78_MM_DE_D, fb(f)); return 1;
    case 0x8B: SET(OP_MOV, "mov"); in->d = o_r8(RL78_A); in->s = o_mem(RL78_MM_HL, 0); return 1;
    case 0x8C: SET(OP_MOV, "mov"); in->d = o_r8(RL78_A); in->s = o_mem(RL78_MM_HL_D, fb(f)); return 1;
    case 0x8D: SET(OP_MOV, "mov"); in->d = o_r8(RL78_A); in->s = o_saddr(f); return 1;
    case 0x8E: SET(OP_MOV, "mov"); in->d = o_r8(RL78_A); in->s = o_sfr(f); return 1;
    case 0x8F: SET(OP_MOV, "mov"); in->d = o_r8(RL78_A); in->s = o_abs(f); return 1;
    case 0x98: SET(OP_MOV, "mov"); in->d = o_mem(RL78_MM_SP_D, fb(f)); in->s = o_r8(RL78_A); return 1;
    case 0x99: SET(OP_MOV, "mov"); in->d = o_mem(RL78_MM_DE, 0); in->s = o_r8(RL78_A); return 1;
    case 0x9A: SET(OP_MOV, "mov"); in->d = o_mem(RL78_MM_DE_D, fb(f)); in->s = o_r8(RL78_A); return 1;
    case 0x9B: SET(OP_MOV, "mov"); in->d = o_mem(RL78_MM_HL, 0); in->s = o_r8(RL78_A); return 1;
    case 0x9C: SET(OP_MOV, "mov"); in->d = o_mem(RL78_MM_HL_D, fb(f)); in->s = o_r8(RL78_A); return 1;
    case 0x9D: SET(OP_MOV, "mov"); in->d = o_saddr(f); in->s = o_r8(RL78_A); return 1;
    case 0x9E: SET(OP_MOV, "mov"); in->d = o_sfr(f); in->s = o_r8(RL78_A); return 1;
    case 0x9F: SET(OP_MOV, "mov"); in->d = o_abs(f); in->s = o_r8(RL78_A); return 1;
    case 0xA8: SET(OP_MOV, "movw"); in->word = 1; in->d = o_r16(RL78_AX); in->s = o_mem(RL78_MM_SP_D, fb(f)); return 1;
    case 0xA9: SET(OP_MOV, "movw"); in->word = 1; in->d = o_r16(RL78_AX); in->s = o_mem(RL78_MM_DE, 0); return 1;
    case 0xAA: SET(OP_MOV, "movw"); in->word = 1; in->d = o_r16(RL78_AX); in->s = o_mem(RL78_MM_DE_D, fb(f)); return 1;
    case 0xAB: SET(OP_MOV, "movw"); in->word = 1; in->d = o_r16(RL78_AX); in->s = o_mem(RL78_MM_HL, 0); return 1;
    case 0xAC: SET(OP_MOV, "movw"); in->word = 1; in->d = o_r16(RL78_AX); in->s = o_mem(RL78_MM_HL_D, fb(f)); return 1;
    case 0xAD: SET(OP_MOV, "movw"); in->word = 1; in->d = o_r16(RL78_AX); in->s = o_saddr(f); return 1;
    case 0xAE: SET(OP_MOV, "movw"); in->word = 1; in->d = o_r16(RL78_AX); in->s = o_sfr(f); return 1;
    case 0xAF: SET(OP_MOV, "movw"); in->word = 1; in->d = o_r16(RL78_AX); in->s = o_abs(f); return 1;
    case 0xB8: SET(OP_MOV, "movw"); in->word = 1; in->d = o_mem(RL78_MM_SP_D, fb(f)); in->s = o_r16(RL78_AX); return 1;
    case 0xB9: SET(OP_MOV, "movw"); in->word = 1; in->d = o_mem(RL78_MM_DE, 0); in->s = o_r16(RL78_AX); return 1;
    case 0xBA: SET(OP_MOV, "movw"); in->word = 1; in->d = o_mem(RL78_MM_DE_D, fb(f)); in->s = o_r16(RL78_AX); return 1;
    case 0xBB: SET(OP_MOV, "movw"); in->word = 1; in->d = o_mem(RL78_MM_HL, 0); in->s = o_r16(RL78_AX); return 1;
    case 0xBC: SET(OP_MOV, "movw"); in->word = 1; in->d = o_mem(RL78_MM_HL_D, fb(f)); in->s = o_r16(RL78_AX); return 1;
    case 0xBD: SET(OP_MOV, "movw"); in->word = 1; in->d = o_saddr(f); in->s = o_r16(RL78_AX); return 1;
    case 0xBE: SET(OP_MOV, "movw"); in->word = 1; in->d = o_sfr(f); in->s = o_r16(RL78_AX); return 1;
    case 0xBF: SET(OP_MOV, "movw"); in->word = 1; in->d = o_abs(f); in->s = o_r16(RL78_AX); return 1;
    case 0xA0: ALU(OP_INC, "inc", F_ZAC); in->d = o_abs(f); return 1;
    case 0xB0: ALU(OP_DEC, "dec", F_ZAC); in->d = o_abs(f); return 1;
    case 0xA4: ALU(OP_INC, "inc", F_ZAC); in->d = o_saddr(f); return 1;
    case 0xB4: ALU(OP_DEC, "dec", F_ZAC); in->d = o_saddr(f); return 1;
    case 0xA1: case 0xA3: case 0xA5: case 0xA7: SET(OP_INC, "incw"); in->word = 1; in->d = o_r16((b >> 1) & 3); return 1;
    case 0xB1: case 0xB3: case 0xB5: case 0xB7: SET(OP_DEC, "decw"); in->word = 1; in->d = o_r16((b >> 1) & 3); return 1;
    case 0xA2: SET(OP_INC, "incw"); in->word = 1; in->d = o_abs(f); return 1;
    case 0xB2: SET(OP_DEC, "decw"); in->word = 1; in->d = o_abs(f); return 1;
    case 0xA6: SET(OP_INC, "incw"); in->word = 1; in->d = o_saddr(f); return 1;
    case 0xB6: SET(OP_DEC, "decw"); in->word = 1; in->d = o_saddr(f); return 1;
    case 0xC0: case 0xC2: case 0xC4: case 0xC6: SET(OP_POP, "pop"); in->word = 1; in->d = o_r16((b >> 1) & 3); return 1;
    case 0xC1: case 0xC3: case 0xC5: case 0xC7: SET(OP_PUSH, "push"); in->word = 1; in->s = o_r16((b >> 1) & 3); return 1;
    case 0xC8: SET(OP_MOV, "mov"); in->d = o_mem(RL78_MM_SP_D, fb(f)); in->s = o_imm(fb(f)); return 1;
    case 0xC9: SET(OP_MOV, "movw"); in->word = 1; in->d = o_saddr(f); in->s = o_imm(fw(f)); return 1;
    case 0xCA: SET(OP_MOV, "mov"); in->d = o_mem(RL78_MM_DE_D, fb(f)); in->s = o_imm(fb(f)); return 1;
    case 0xCB: SET(OP_MOV, "movw"); in->word = 1; in->d = o_sfr(f); in->s = o_imm(fw(f)); return 1;
    case 0xCC: SET(OP_MOV, "mov"); in->d = o_mem(RL78_MM_HL_D, fb(f)); in->s = o_imm(fb(f)); return 1;
    case 0xCD: SET(OP_MOV, "mov"); in->d = o_saddr(f); in->s = o_imm(fb(f)); return 1;
    case 0xCE: SET(OP_MOV, "mov"); in->d = o_sfr(f); in->s = o_imm(fb(f)); return 1;
    case 0xCF: SET(OP_MOV, "mov"); in->d = o_abs(f); in->s = o_imm(fb(f)); return 1;
    case 0xD0: case 0xD1: case 0xD2: case 0xD3:
        ALU(OP_CMP, "cmp0", F_ZACCY); in->d = o_r8(b & 3); in->s = o_imm(0); return 1;
    case 0xD4: ALU(OP_CMP, "cmp0", F_ZACCY); in->d = o_saddr(f); in->s = o_imm(0); return 1;
    case 0xD5: ALU(OP_CMP, "cmp0", F_ZACCY); in->d = o_abs(f); in->s = o_imm(0); return 1;
    case 0xD6: SET(OP_MULU, "mulu"); return 1;
    case 0xD7: SET(OP_RET, "ret"); return 1;
    case 0xD8: SET(OP_MOV, "mov"); in->d = o_r8(RL78_X); in->s = o_saddr(f); return 1;
    case 0xD9: SET(OP_MOV, "mov"); in->d = o_r8(RL78_X); in->s = o_abs(f); return 1;
    case 0xE8: SET(OP_MOV, "mov"); in->d = o_r8(RL78_B); in->s = o_saddr(f); return 1;
    case 0xE9: SET(OP_MOV, "mov"); in->d = o_r8(RL78_B); in->s = o_abs(f); return 1;
    case 0xF8: SET(OP_MOV, "mov"); in->d = o_r8(RL78_C); in->s = o_saddr(f); return 1;
    case 0xF9: SET(OP_MOV, "mov"); in->d = o_r8(RL78_C); in->s = o_abs(f); return 1;
    case 0xDA: case 0xEA: case 0xFA:
        SET(OP_MOV, "movw"); in->word = 1; in->d = o_r16((b >> 4) & 3); in->s = o_saddr(f); return 1;
    case 0xDB: case 0xEB: case 0xFB:
        SET(OP_MOV, "movw"); in->word = 1; in->d = o_r16((b >> 4) & 3); in->s = o_abs(f); return 1;
    case 0xDC: SET(OP_BCOND, "bc"); in->cond = C_C; branch_rel8(f, in, start); return 1;
    case 0xDD: SET(OP_BCOND, "bz"); in->cond = C_Z; branch_rel8(f, in, start); return 1;
    case 0xDE: SET(OP_BCOND, "bnc"); in->cond = C_NC; branch_rel8(f, in, start); return 1;
    case 0xDF: SET(OP_BCOND, "bnz"); in->cond = C_NZ; branch_rel8(f, in, start); return 1;
    case 0xE0: case 0xE1: case 0xE2: case 0xE3: SET(OP_MOV, "oneb"); in->d = o_r8(b & 3); in->s = o_imm(1); return 1;
    case 0xE4: SET(OP_MOV, "oneb"); in->d = o_saddr(f); in->s = o_imm(1); return 1;
    case 0xE5: SET(OP_MOV, "oneb"); in->d = o_abs(f); in->s = o_imm(1); return 1;
    case 0xE6: SET(OP_MOV, "onew"); in->word = 1; in->d = o_r16(RL78_AX); in->s = o_imm(1); return 1;
    case 0xE7: SET(OP_MOV, "onew"); in->word = 1; in->d = o_r16(RL78_BC); in->s = o_imm(1); return 1;
    case 0xF0: case 0xF1: case 0xF2: case 0xF3: SET(OP_MOV, "clrb"); in->d = o_r8(b & 3); in->s = o_imm(0); return 1;
    case 0xF4: SET(OP_MOV, "clrb"); in->d = o_saddr(f); in->s = o_imm(0); return 1;
    case 0xF5: SET(OP_MOV, "clrb"); in->d = o_abs(f); in->s = o_imm(0); return 1;
    case 0xF6: SET(OP_MOV, "clrw"); in->word = 1; in->d = o_r16(RL78_AX); in->s = o_imm(0); return 1;
    case 0xF7: SET(OP_MOV, "clrw"); in->word = 1; in->d = o_r16(RL78_BC); in->s = o_imm(0); return 1;
    case 0xEC: { SET(OP_BR, "br"); uint32_t lo16 = fw(f); in->target = (lo16 | (fb(f) << 16)) & 0xFFFFF; return 1; }
    case 0xED: SET(OP_BR, "br"); in->target = fw(f); return 1;
    case 0xEE: { SET(OP_BR, "br"); int16_t d = (int16_t)fw(f); in->target = (start + f->n + d) & 0xFFFFF; return 1; }
    case 0xEF: SET(OP_BR, "br"); branch_rel8(f, in, start); return 1;
    case 0xFC: { SET(OP_CALL, "call"); uint32_t lo16 = fw(f); in->target = (lo16 | (fb(f) << 16)) & 0xFFFFF; return 1; }
    case 0xFD: SET(OP_CALL, "call"); in->target = fw(f); return 1;
    case 0xFE: { SET(OP_CALL, "call"); int16_t d = (int16_t)fw(f); in->target = (start + f->n + d) & 0xFFFFF; return 1; }
    case 0xFF: SET(OP_BRK, "brk1"); return 1;
    }
    if(hi == 0x5 && lo < 8) {
        SET(OP_MOV, "mov"); in->d = o_r8(lo); in->s = o_imm(fb(f)); return 1;
    }
    if(hi == 0x6 && lo < 8 && lo != 1) {
        SET(OP_MOV, "mov"); in->d = o_r8(RL78_A); in->s = o_r8(lo); return 1;
    }
    if(hi == 0x7 && lo < 8 && lo != 1) {
        SET(OP_MOV, "mov"); in->d = o_r8(lo); in->s = o_r8(RL78_A); return 1;
    }
    if(hi == 0x8 && lo < 8) {
        ALU(OP_INC, "inc", F_ZAC); in->d = o_r8(lo); return 1;
    }
    if(hi == 0x9 && lo < 8) {
        ALU(OP_DEC, "dec", F_ZAC); in->d = o_r8(lo); return 1;
    }
    return 0;
}

static void mark_es(rl78_operand *o)
{
    if(o->type == RL78_OT_MEM && o->mode != RL78_MM_FIXED && o->mode != RL78_MM_SP_D && o->mode != RL78_MM_CALLT) {
        o->es = 1;
    }
}

int rl78_decode(const rl78_bus *bus, uint32_t pc, rl78_insn *in)
{
    fetcher f = { bus, pc, 0 };
    int es = 0, ok;
    memset(in, 0, sizeof(*in));
    in->d = o_none();
    in->s = o_none();
    in->name = "?";
    if(bus->fetch(bus->ctx, pc & 0xFFFFF) == 0x11) {
        es = 1;
        f.n = 1;
    }
    uint32_t b = bus->fetch(bus->ctx, (pc + f.n) & 0xFFFFF);
    if(b == 0x61) {
        f.n++;
        ok = decode_map2(&f, in, pc);
    } else if(b == 0x71) {
        f.n++;
        ok = decode_map3(&f, in);
    } else if(b == 0x31) {
        f.n++;
        ok = decode_map4(&f, in, pc);
    } else if(es && b == 0x11) {
        ok = 0;
    } else {
        ok = decode_map1(&f, in, pc);
    }
    if(!ok) {
        in->op = OP_INVALID;
        in->name = "?";
        in->len = (uint8_t)(f.n ? f.n : 1);
        return 0;
    }
    if(es) {
        mark_es(&in->d);
        mark_es(&in->s);
    }
    in->len = (uint8_t)f.n;
    return f.n;
}

/* ---- memory, with the registers the core owns ----------------------------------------------------------------- */

static uint8_t rd8(rl78_state *s, const rl78_bus *bus, uint32_t a)
{
    a &= 0xFFFFF;
    if(a >= 0xFFEE0 && a <= 0xFFEFF) {
        return s->gpr[a - 0xFFEE0];
    }
    if(a >= 0xFFFF8) {
        switch(a) {
        case 0xFFFF8: return (uint8_t)s->sp;
        case 0xFFFF9: return (uint8_t)(s->sp >> 8);
        case 0xFFFFA: return s->psw;
        case 0xFFFFC: return s->cs;
        case 0xFFFFD: return s->es;
        case 0xFFFFE: return s->pmc;
        case 0xFFFFF: return s->mem;
        default: return 0;
        }
    }
    return bus->rd8(bus->ctx, a);
}

static void wr8(rl78_state *s, const rl78_bus *bus, uint32_t a, uint8_t v)
{
    a &= 0xFFFFF;
    if(a >= 0xFFEE0 && a <= 0xFFEFF) {
        s->gpr[a - 0xFFEE0] = v;
        return;
    }
    if(a >= 0xFFFF8) {
        switch(a) {
        case 0xFFFF8: s->sp = (uint16_t)((s->sp & 0xFF00) | (v & 0xFE)); break;
        case 0xFFFF9: s->sp = (uint16_t)((s->sp & 0x00FF) | (v << 8)); break;
        case 0xFFFFA: s->psw = v; break;
        case 0xFFFFC: s->cs = v & 0x0F; break;
        case 0xFFFFD: s->es = v & 0x0F; break;
        case 0xFFFFE: s->pmc = v & 1; break;
        case 0xFFFFF: s->mem = v; break;
        }
        return;
    }
    bus->wr8(bus->ctx, a, v);
}

static int core_owned(uint32_t a)
{
    return (a >= 0xFFEE0 && a <= 0xFFEFF) || a >= 0xFFFF8;
}

static uint16_t rd16(rl78_state *s, const rl78_bus *bus, uint32_t a)
{
    a &= 0xFFFFE;                                       /* word accesses ignore bit 0 */
    if(core_owned(a)) {
        return (uint16_t)(rd8(s, bus, a) | (rd8(s, bus, a + 1) << 8));
    }
    return bus->rd16(bus->ctx, a);
}

static void wr16(rl78_state *s, const rl78_bus *bus, uint32_t a, uint16_t v)
{
    a &= 0xFFFFE;
    if(core_owned(a)) {
        wr8(s, bus, a, (uint8_t)v);
        wr8(s, bus, a + 1, (uint8_t)(v >> 8));
        return;
    }
    bus->wr16(bus->ctx, a, v);
}

/* ---- execution ------------------------------------------------------------------------------------------------ */

static uint32_t es_base(rl78_state *s, const rl78_operand *o)
{
    return o->es ? ((uint32_t)(s->es & 0x0F) << 16) : 0xF0000;
}

static uint32_t address(rl78_state *s, const rl78_operand *o)
{
    uint32_t v;
    switch(o->mode) {
    case RL78_MM_FIXED: return o->val;
    case RL78_MM_ABS16: v = o->val; break;
    case RL78_MM_DE: v = rl78_rp(s, RL78_DE); break;
    case RL78_MM_DE_D: v = rl78_rp(s, RL78_DE) + o->val; break;
    case RL78_MM_HL: v = rl78_rp(s, RL78_HL); break;
    case RL78_MM_HL_D: v = rl78_rp(s, RL78_HL) + o->val; break;
    case RL78_MM_HL_B: v = rl78_rp(s, RL78_HL) + rl78_regs(s)[RL78_B]; break;
    case RL78_MM_HL_C: v = rl78_rp(s, RL78_HL) + rl78_regs(s)[RL78_C]; break;
    case RL78_MM_B_W: v = o->val + rl78_regs(s)[RL78_B]; break;
    case RL78_MM_C_W: v = o->val + rl78_regs(s)[RL78_C]; break;
    case RL78_MM_BC_W: v = o->val + rl78_rp(s, RL78_BC); break;
    case RL78_MM_SP_D: return 0xF0000 | ((s->sp + o->val) & 0xFFFF);
    case RL78_MM_CALLT: return o->val;
    default: return 0;
    }
    return es_base(s, o) | (v & 0xFFFF);
}

static uint32_t get(rl78_state *s, const rl78_bus *bus, const rl78_operand *o, int word)
{
    uint32_t v;
    switch(o->type) {
    case RL78_OT_R8: v = rl78_regs(s)[o->reg]; break;
    case RL78_OT_R16: v = rl78_rp(s, o->reg); break;
    case RL78_OT_IMM: return o->val;
    case RL78_OT_SP: return s->sp;
    case RL78_OT_CY: return s->psw & RL78_PSW_CY;
    case RL78_OT_MEM: v = word ? rd16(s, bus, address(s, o)) : rd8(s, bus, address(s, o)); break;
    default: return 0;
    }
    if(o->bit >= 0) {
        return (v >> o->bit) & 1;
    }
    return v;
}

static void put(rl78_state *s, const rl78_bus *bus, const rl78_operand *o, int word, uint32_t v)
{
    if(o->bit >= 0 && o->type != RL78_OT_CY) {
        uint32_t a = 0, old;
        if(o->type == RL78_OT_MEM) {
            a = address(s, o);
            old = rd8(s, bus, a);
        } else {
            old = rl78_regs(s)[o->reg];
        }
        uint32_t n = v ? (old | (1u << o->bit)) : (old & ~(1u << o->bit));
        if(o->type == RL78_OT_MEM) {
            wr8(s, bus, a, (uint8_t)n);
        } else {
            rl78_regs(s)[o->reg] = (uint8_t)n;
        }
        return;
    }
    switch(o->type) {
    case RL78_OT_R8: rl78_regs(s)[o->reg] = (uint8_t)v; break;
    case RL78_OT_R16: rl78_set_rp(s, o->reg, (uint16_t)v); break;
    case RL78_OT_SP: s->sp = (uint16_t)(v & 0xFFFE); break;
    case RL78_OT_CY: s->psw = (uint8_t)((s->psw & ~RL78_PSW_CY) | (v ? RL78_PSW_CY : 0)); break;
    case RL78_OT_MEM:
        if(word) {
            wr16(s, bus, address(s, o), (uint16_t)v);
        } else {
            wr8(s, bus, address(s, o), (uint8_t)v);
        }
        break;
    }
}

static void set_flags(rl78_state *s, int mask, int z, int ac, int cy)
{
    uint8_t p = s->psw & ~mask;
    if((mask & F_Z) && z) p |= F_Z;
    if((mask & F_AC) && ac) p |= F_AC;
    if((mask & F_CY) && cy) p |= F_CY;
    s->psw = p;
}

static int condition(rl78_state *s, int cond)
{
    int cy = s->psw & RL78_PSW_CY, z = s->psw & RL78_PSW_Z;
    switch(cond) {
    case C_C: return cy != 0;
    case C_NC: return cy == 0;
    case C_Z: return z != 0;
    case C_NZ: return z == 0;
    case C_H: return !cy && !z;
    case C_NH: return cy || z;
    }
    return 0;
}

static void push_pc(rl78_state *s, const rl78_bus *bus, uint32_t pc)
{
    uint16_t sp = (uint16_t)(s->sp - 4);
    wr8(s, bus, 0xF0000 | (uint16_t)(sp + 2), (uint8_t)((pc >> 16) & 0x0F));
    wr8(s, bus, 0xF0000 | (uint16_t)(sp + 1), (uint8_t)(pc >> 8));
    wr8(s, bus, 0xF0000 | sp, (uint8_t)pc);
    s->sp = sp;
}

static uint32_t pop_pc(rl78_state *s, const rl78_bus *bus)
{
    uint16_t sp = s->sp;
    uint32_t pc = rd8(s, bus, 0xF0000 | sp) | (rd8(s, bus, 0xF0000 | (uint16_t)(sp + 1)) << 8)
                  | ((rd8(s, bus, 0xF0000 | (uint16_t)(sp + 2)) & 0x0F) << 16);
    return pc;
}

void rl78_interrupt(rl78_state *s, const rl78_bus *bus, uint32_t vector_address, int isp)
{
    uint16_t sp = (uint16_t)(s->sp - 4);
    wr8(s, bus, 0xF0000 | (uint16_t)(sp + 3), s->psw);
    wr8(s, bus, 0xF0000 | (uint16_t)(sp + 2), (uint8_t)((s->pc >> 16) & 0x0F));
    wr8(s, bus, 0xF0000 | (uint16_t)(sp + 1), (uint8_t)(s->pc >> 8));
    wr8(s, bus, 0xF0000 | sp, (uint8_t)s->pc);
    s->sp = sp;
    s->psw &= ~RL78_PSW_IE;
    if(isp >= 0) {
        s->psw = (uint8_t)((s->psw & ~(RL78_PSW_ISP0 | RL78_PSW_ISP1)) | ((isp & 3) << 1));
    }
    s->pc = rd16(s, bus, vector_address & 0xFFFFE);
}

void rl78_reset(rl78_state *s, const rl78_bus *bus)
{
    memset(s->gpr, 0, sizeof(s->gpr));
    s->sp = 0;
    s->psw = 0x06;                                      /* ISP = 3, IE = 0, bank 0 */
    s->cs = 0;
    s->es = 0x0F;
    s->pmc = 0;
    s->mem = 0;
    s->pc = bus ? bus->rd16(bus->ctx, 0) : 0;
}

uint32_t rl78_step(rl78_state *s, const rl78_bus *bus)
{
    rl78_insn in;
    uint32_t start = s->pc, ev = 0, a, b, v;
    rl78_decode(bus, start, &in);
    uint32_t next = (start + in.len) & 0xFFFFF;
    int w = in.word;
    uint32_t mask = w ? 0xFFFF : 0xFF;
    s->pc = next;
    s->cycles = 1;
    switch(in.op) {
    case OP_INVALID:
        s->pc = start;
        return RL78_EV_ILLEGAL;
    case OP_NOP:
        break;
    case OP_MOV:
        put(s, bus, &in.d, w, get(s, bus, &in.s, w));
        if(in.d.type == RL78_OT_MEM && in.d.mode == RL78_MM_FIXED && in.d.val == 0xFFFFA) {
            ev |= RL78_EV_PSW;
        }
        break;
    case OP_MOVS:
        v = get(s, bus, &in.s, 0);
        put(s, bus, &in.d, 0, v);
        set_flags(s, F_Z | F_CY, v == 0, 0, v == 0 || rl78_regs(s)[RL78_A] == 0);
        break;
    case OP_XCH:
        a = get(s, bus, &in.d, w);
        b = get(s, bus, &in.s, w);
        put(s, bus, &in.d, w, b);
        put(s, bus, &in.s, w, a);
        break;
    case OP_ADD: case OP_ADDC:
        a = get(s, bus, &in.d, w);
        b = get(s, bus, &in.s, w);
        {
            uint32_t c = (in.op == OP_ADDC) ? (s->psw & RL78_PSW_CY) : 0;
            v = a + b + c;
            int ac = w ? (((a & 0xFF) + (b & 0xFF) + c) > 0xFF) : (((a & 0xF) + (b & 0xF) + c) > 0xF);
            if(in.d.type == RL78_OT_SP) {
                put(s, bus, &in.d, 1, v & 0xFFFF);
                break;
            }
            put(s, bus, &in.d, w, v & mask);
            set_flags(s, in.flags, (v & mask) == 0, ac, v > mask);
        }
        break;
    case OP_SUB: case OP_SUBC: case OP_CMP:
        a = get(s, bus, &in.d, w);
        b = get(s, bus, &in.s, w);
        {
            uint32_t c = (in.op == OP_SUBC) ? (s->psw & RL78_PSW_CY) : 0;
            v = a - b - c;
            int ac = w ? ((a & 0xFF) < (b & 0xFF) + c) : ((a & 0xF) < (b & 0xF) + c);
            if(in.d.type == RL78_OT_SP) {
                put(s, bus, &in.d, 1, v & 0xFFFF);
                break;
            }
            if(in.op != OP_CMP) {
                put(s, bus, &in.d, w, v & mask);
            }
            set_flags(s, in.flags, (v & mask) == 0, ac, a < b + c);
        }
        break;
    case OP_AND: case OP_OR: case OP_XOR:
        a = get(s, bus, &in.d, 0);
        b = get(s, bus, &in.s, 0);
        v = in.op == OP_AND ? (a & b) : in.op == OP_OR ? (a | b) : (a ^ b);
        put(s, bus, &in.d, 0, v);
        set_flags(s, F_Z, v == 0, 0, 0);
        break;
    case OP_INC: case OP_DEC:
        a = get(s, bus, &in.d, w);
        v = (in.op == OP_INC ? a + 1 : a - 1) & mask;
        put(s, bus, &in.d, w, v);
        if(!w) {
            set_flags(s, F_ZAC, v == 0, in.op == OP_INC ? (a & 0xF) == 0xF : (a & 0xF) == 0, 0);
        }
        break;
    case OP_MOV1:
        put(s, bus, &in.d, 0, get(s, bus, &in.s, 0) & 1);
        if(in.d.type == RL78_OT_MEM && in.d.mode == RL78_MM_FIXED && in.d.val == 0xFFFFA) {
            ev |= RL78_EV_PSW;
        }
        break;
    case OP_AND1: case OP_OR1: case OP_XOR1:
        a = s->psw & RL78_PSW_CY;
        b = get(s, bus, &in.s, 0) & 1;
        v = in.op == OP_AND1 ? (a & b) : in.op == OP_OR1 ? (a | b) : (a ^ b);
        put(s, bus, &in.d, 0, v);
        break;
    case OP_NOT1:
        s->psw ^= RL78_PSW_CY;
        break;
    case OP_BR:
        s->pc = in.d.type == RL78_OT_R16 ? ((((uint32_t)s->cs & 0x0F) << 16) | rl78_rp(s, RL78_AX)) : in.target;
        ev |= RL78_EV_BRANCH;
        break;
    case OP_BCOND:
        if(condition(s, in.cond)) {
            s->pc = in.target;
            ev |= RL78_EV_BRANCH;
        }
        break;
    case OP_BT: case OP_BF: case OP_BTCLR:
        v = get(s, bus, &in.s, 0);
        if(in.op == OP_BF ? !v : v) {
            if(in.op == OP_BTCLR) {
                put(s, bus, &in.s, 0, 0);
            }
            s->pc = in.target;
            ev |= RL78_EV_BRANCH;
        }
        break;
    case OP_CALL:
        push_pc(s, bus, next);
        s->pc = in.d.type == RL78_OT_R16 ? ((((uint32_t)s->cs & 0x0F) << 16) | rl78_rp(s, in.d.reg)) : in.target;
        ev |= RL78_EV_BRANCH;
        break;
    case OP_CALLT:
        push_pc(s, bus, next);
        s->pc = rd16(s, bus, in.d.val);
        ev |= RL78_EV_BRANCH;
        break;
    case OP_RET:
        s->pc = pop_pc(s, bus);
        s->sp = (uint16_t)(s->sp + 4);
        ev |= RL78_EV_BRANCH;
        break;
    case OP_RETI: case OP_RETB:
        s->pc = pop_pc(s, bus);
        s->psw = rd8(s, bus, 0xF0000 | (uint16_t)(s->sp + 3));
        s->sp = (uint16_t)(s->sp + 4);
        ev |= RL78_EV_BRANCH | RL78_EV_PSW;
        break;
    case OP_BRK:
        if(in.name[3] == '1') {                         /* BRK1 (0xFF): the debugger's break */
            s->pc = start;
            return RL78_EV_BRK;
        }
        rl78_interrupt(s, bus, 0x0007E, -1);
        ev |= RL78_EV_BRANCH | RL78_EV_PSW;
        break;
    case OP_SKIP:
        if(condition(s, in.cond)) {
            rl78_insn skipped;
            rl78_decode(bus, next, &skipped);
            s->pc = (next + skipped.len) & 0xFFFFF;
            ev |= RL78_EV_BRANCH;
        }
        break;
    case OP_HALT:
        ev |= RL78_EV_HALT;
        break;
    case OP_STOP:
        ev |= RL78_EV_STOP;
        break;
    case OP_SEL:
        s->psw = (uint8_t)((s->psw & ~(RL78_PSW_RBS0 | RL78_PSW_RBS1)) | ((in.d.val & 1) ? RL78_PSW_RBS0 : 0)
                           | ((in.d.val & 2) ? RL78_PSW_RBS1 : 0));
        break;
    case OP_MULU:
        rl78_set_rp(s, RL78_AX, (uint16_t)(rl78_regs(s)[RL78_A] * rl78_regs(s)[RL78_X]));
        break;
    case OP_PUSH:
        if(in.s.type == RL78_OT_MEM) {                  /* PUSH PSW: PSW above a zero byte */
            wr8(s, bus, 0xF0000 | (uint16_t)(s->sp - 1), s->psw);
            wr8(s, bus, 0xF0000 | (uint16_t)(s->sp - 2), 0);
        } else {
            v = get(s, bus, &in.s, 1);
            wr8(s, bus, 0xF0000 | (uint16_t)(s->sp - 1), (uint8_t)(v >> 8));
            wr8(s, bus, 0xF0000 | (uint16_t)(s->sp - 2), (uint8_t)v);
        }
        s->sp = (uint16_t)(s->sp - 2);
        break;
    case OP_POP:
        if(in.d.type == RL78_OT_MEM) {
            s->psw = rd8(s, bus, 0xF0000 | (uint16_t)(s->sp + 1));
            ev |= RL78_EV_PSW;
        } else {
            v = rd8(s, bus, 0xF0000 | s->sp) | (rd8(s, bus, 0xF0000 | (uint16_t)(s->sp + 1)) << 8);
            put(s, bus, &in.d, 1, v);
        }
        s->sp = (uint16_t)(s->sp + 2);
        break;
    case OP_ROL: case OP_ROLC: case OP_ROR: case OP_RORC: case OP_SHL: case OP_SHR: case OP_SAR: {
        int bits = w ? 16 : 8;
        uint32_t top = 1u << (bits - 1);
        v = get(s, bus, &in.d, w);
        int cy = s->psw & RL78_PSW_CY;
        for(int i = 0; i < in.cnt; i++) {
            int out;
            switch(in.op) {
            case OP_ROL: out = (v & top) != 0; v = ((v << 1) | out) & mask; break;
            case OP_ROLC: out = (v & top) != 0; v = ((v << 1) | cy) & mask; break;
            case OP_ROR: out = v & 1; v = (v >> 1) | (out ? top : 0); break;
            case OP_RORC: out = v & 1; v = (v >> 1) | (cy ? top : 0); break;
            case OP_SHL: out = (v & top) != 0; v = (v << 1) & mask; break;
            case OP_SHR: out = v & 1; v >>= 1; break;
            default: out = v & 1; v = (v >> 1) | (v & top); break;     /* SAR */
            }
            cy = out;
        }
        put(s, bus, &in.d, w, v);
        if(in.cnt) {
            s->psw = (uint8_t)((s->psw & ~RL78_PSW_CY) | (cy ? RL78_PSW_CY : 0));
        }
        break;
    }
    default:
        s->pc = start;
        return RL78_EV_ILLEGAL;
    }
    return ev;
}

/* ---- disassembly ---------------------------------------------------------------------------------------------- */

static const char *r8_names[8] = { "x", "a", "c", "b", "e", "d", "l", "h" };
static const char *r16_names[4] = { "ax", "bc", "de", "hl" };

static int print_operand(char *p, int size, const rl78_operand *o)
{
    const char *es = o->es ? "es:" : "";
    char bit[8] = "";
    if(o->bit >= 0) {
        snprintf(bit, sizeof(bit), ".%d", o->bit);
    }
    switch(o->type) {
    case RL78_OT_R8: return snprintf(p, size, "%s%s", r8_names[o->reg], bit);
    case RL78_OT_R16: return snprintf(p, size, "%s", r16_names[o->reg]);
    case RL78_OT_IMM: return snprintf(p, size, "#%u", o->val);
    case RL78_OT_CY: return snprintf(p, size, "cy");
    case RL78_OT_SP: return snprintf(p, size, "sp");
    case RL78_OT_MEM:
        switch(o->mode) {
        case RL78_MM_FIXED: return snprintf(p, size, "0x%05x%s", o->val, bit);
        case RL78_MM_ABS16: return snprintf(p, size, "%s!0x%04x%s", es, o->val, bit);
        case RL78_MM_DE: return snprintf(p, size, "%s[de]", es);
        case RL78_MM_DE_D: return snprintf(p, size, "%s[de+%u]", es, o->val);
        case RL78_MM_HL: return snprintf(p, size, "%s[hl]%s", es, bit);
        case RL78_MM_HL_D: return snprintf(p, size, "%s[hl+%u]", es, o->val);
        case RL78_MM_HL_B: return snprintf(p, size, "%s[hl+b]", es);
        case RL78_MM_HL_C: return snprintf(p, size, "%s[hl+c]", es);
        case RL78_MM_B_W: return snprintf(p, size, "%s0x%04x[b]", es, o->val);
        case RL78_MM_C_W: return snprintf(p, size, "%s0x%04x[c]", es, o->val);
        case RL78_MM_BC_W: return snprintf(p, size, "%s0x%04x[bc]", es, o->val);
        case RL78_MM_SP_D: return snprintf(p, size, "[sp+%u]", o->val);
        case RL78_MM_CALLT: return snprintf(p, size, "[0x%02x]", o->val);
        }
    }
    return 0;
}

int rl78_disasm(const rl78_bus *bus, uint32_t pc, char *buf, int size)
{
    rl78_insn in;
    int len = rl78_decode(bus, pc, &in);
    if(!len) {
        snprintf(buf, size, ".byte 0x%02x", bus->fetch(bus->ctx, pc));
        return in.len;
    }
    int n = snprintf(buf, size, "%s", in.name);
    const rl78_operand *ops[2] = { &in.d, &in.s };
    int first = 1;
    for(int i = 0; i < 2 && n < size; i++) {
        if(ops[i]->type == RL78_OT_NONE) {
            continue;
        }
        if(in.op == OP_MOV && ops[i]->type == RL78_OT_IMM && in.name[0] != 'm') {
            continue;                                   /* clrb/oneb/clrw/onew, set1/clr1 */
        }
        if(in.op == OP_MOV1 && ops[i]->type == RL78_OT_IMM) {
            continue;
        }
        if(in.op == OP_CMP && in.name[3] == '0' && ops[i]->type == RL78_OT_IMM) {
            continue;                                   /* cmp0 */
        }
        n += snprintf(buf + n, size - n, first ? "\t" : ", ");
        n += print_operand(buf + n, size - n, ops[i]);
        first = 0;
    }
    if(in.cnt && n < size) {
        n += snprintf(buf + n, size - n, ", %d", in.cnt);
    }
    if((in.op == OP_BCOND || in.op == OP_BT || in.op == OP_BF || in.op == OP_BTCLR
        || ((in.op == OP_BR || in.op == OP_CALL) && in.d.type == RL78_OT_NONE)) && n < size) {
        snprintf(buf + n, size - n, "%s0x%05x", first ? "\t" : ", ", in.target);
    }
    return len;
}
