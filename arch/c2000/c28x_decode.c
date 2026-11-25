/*
 * TMS320C28x decoder and disassembler, driven by the generated table c28x_table.inc.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "c28x_core.h"
#include "c28x_table.inc"

#define NTABLE ((int)(sizeof(c28_table) / sizeof(c28_table[0])))

/* Candidates per first word: indices into c28_table, most specific first. */
static uint32_t *cand_index;     /* [65536 + 1] offsets into cand_list */
static uint16_t *cand_list;
static int initialized;

void c28_decoder_init(void)
{
    if(initialized) {
        return;
    }
    int total = 0;
    for(int w = 0; w < 65536; w++) {
        for(int i = 0; i < NTABLE; i++) {
            if((w & c28_table[i].m1) == c28_table[i].v1) {
                total++;
                if(c28_table[i].m2 == 0 && c28_table[i].words == 1) {
                    break;   /* fully decided by the first word */
                }
            }
        }
    }
    cand_index = malloc(sizeof(uint32_t) * 65537);
    cand_list = malloc(sizeof(uint16_t) * (total + 1));
    uint32_t *idx32 = cand_index;
    int n = 0;
    for(int w = 0; w < 65536; w++) {
        idx32[w] = n;
        for(int i = 0; i < NTABLE; i++) {
            if((w & c28_table[i].m1) == c28_table[i].v1) {
                cand_list[n++] = (uint16_t)i;
                if(c28_table[i].m2 == 0 && c28_table[i].words == 1) {
                    break;
                }
            }
        }
    }
    idx32[65536] = n;
    initialized = 1;
}

static uint32_t extract(const c28_field *f, uint16_t w1, uint16_t w2)
{
    uint32_t v = 0;
    for(int r = 0; r < f->nruns; r++) {
        uint16_t w = f->run[r].word ? w2 : w1;
        uint32_t bits = (w >> f->run[r].lsb) & ((1u << f->run[r].width) - 1);
        v = (v << f->run[r].width) | bits;
    }
    return v;
}

int c28_decode(uint16_t w1, uint16_t w2, c28_insn *d)
{
    if(!initialized) {
        c28_decoder_init();
    }
    const uint32_t *idx32 = cand_index;
    for(uint32_t k = idx32[w1]; k < idx32[w1 + 1]; k++) {
        const c28_entry *e = &c28_table[cand_list[k]];
        if(e->m2 && (w2 & e->m2) != e->v2) {
            continue;
        }
        d->op = e->op;
        d->words = e->words;
        d->w1 = w1;
        d->w2 = w2;
        d->entry = e;
        memset(d->f, 0, sizeof(d->f));
        for(int i = 0; i < e->nfields; i++) {
            d->f[e->field[i].name - 'A'] = extract(&e->field[i], w1, w2);
        }
        return e->words;
    }
    d->op = OP_INVALID;
    d->words = 1;
    d->w1 = w1;
    d->w2 = w2;
    d->entry = NULL;
    return 0;
}

int c28_insn_words(uint16_t w1)
{
    if(!initialized) {
        c28_decoder_init();
    }
    const uint32_t *idx32 = cand_index;
    /* all candidates of a first word share the length, except illegal second words */
    if(idx32[w1] == idx32[w1 + 1]) {
        return 1;
    }
    return c28_table[cand_list[idx32[w1]]].words;
}

/* ---------------------------------------------------------------- disassembly */

static const char *const cond_names[16] = {
    "NEQ", "EQ", "GT", "GEQ", "LT", "LEQ", "HI", "HIS", "LO", "LOS", "NOV", "OV", "NTC", "TC", "NBIO", "UNC"
};
static const char *const fcond_names[16] = {
    "NEQ", "EQ", "GT", "GEQ", "LT", "LEQ", "", "", "", "", "TF", "NTF", "LU", "LV", "UNC", "UNCF"
};
static const char *const st0_names[8] = { "SXM", "OVM", "TC", "C", "INTM", "DBGM", "PAGE0", "VMAP" };
static const char *const mst0_names[8] = { "LVF", "LUF", "NF", "NI", "ZF", "ZI", "CI", "TF" };

static int fmt_loc(char *b, int n, uint32_t loc, int is32, int amode)
{
    static const char *const r16[8] = { "AH", "AL", "PH", "PL", "T", "SP", "*BR0++", "*BR0--" };
    static const char *const r32[8] = { "ACC", "ACC", "P", "P", "XT", "", "*BR0++", "*BR0--" };
    static const char *const c2xlp[7] = { "*", "*++", "*--", "*0++", "*0--", "*SP++", "*--SP" };
    uint32_t hi = loc >> 6, mid = (loc >> 3) & 7, lo = loc & 7;
    if(amode && hi < 2) {
        return snprintf(b, n, "@@0x%x", loc & 0x7F);
    }
    switch(hi) {
    case 0: return snprintf(b, n, "@0x%x", loc & 0x3F);
    case 1: return snprintf(b, n, "*-SP[%u]", loc & 0x3F);
    case 2:
        switch(mid) {
        case 0: return snprintf(b, n, "*XAR%u++", lo);
        case 1: return snprintf(b, n, "*--XAR%u", lo);
        case 2: return snprintf(b, n, "*+XAR%u[AR0]", lo);
        case 3: return snprintf(b, n, "*+XAR%u[AR1]", lo);
        case 4: return snprintf(b, n, is32 ? "XAR%u" : "AR%u", lo);
        case 5:
            return snprintf(b, n, "%s", is32 ? r32[lo] : r16[lo]);
        case 6: return snprintf(b, n, "*ARP%u", lo);
        default:
            if(lo == 7) {
                return snprintf(b, n, amode ? "*+XAR6[AR1%%++]" : "*AR6%%++");
            }
            return snprintf(b, n, "%s", c2xlp[lo]);
        }
    default:
        if(amode) {
            static const char *const lp[6] = { "*++", "*--", "*0++", "*0--", "*BR0++", "*BR0--" };
            if(mid < 6) {
                return snprintf(b, n, "%s, ARP%u", lp[mid], lo);
            }
            return snprintf(b, n, "?");
        }
        return snprintf(b, n, "*+XAR%u[%u]", lo, mid);
    }
}

void c28_disassemble(const c28_insn *d, int amode, char *buf, int size)
{
    if(!d->entry) {
        snprintf(buf, size, ".word 0x%04x", d->w1);
        return;
    }
    const char *t = d->entry->fmt;
    int n = 0;
    while(*t && n < size - 1) {
        if(*t != '{') {
            buf[n++] = *t++;
            continue;
        }
        char name = t[1];
        const char *type = t + 3;
        const char *end = strchr(t, '}');
        char ty[16];
        int tl = (int)(end - type);
        memcpy(ty, type, tl);
        ty[tl] = 0;
        t = end + 1;
        uint32_t v = d->f[name - 'A'];
        int width = 0;
        for(int i = 0; i < d->entry->nfields; i++) {
            if(d->entry->field[i].name == name) {
                for(int r = 0; r < d->entry->field[i].nruns; r++) {
                    width += d->entry->field[i].run[r].width;
                }
            }
        }
        char *o = buf + n;
        int room = size - n;
        int w = 0;
        if(!strcmp(ty, "l16") || !strcmp(ty, "l32")) {
            w = fmt_loc(o, room, v, ty[1] == '3', amode);
        } else if(!strcmp(ty, "d")) {
            w = snprintf(o, room, "%u", v);
        } else if(!strcmp(ty, "d1")) {
            w = snprintf(o, room, "%u", v + 1);
        } else if(!strcmp(ty, "d2")) {
            w = snprintf(o, room, "%u", v + 2);
        } else if(!strcmp(ty, "s8")) {
            w = snprintf(o, room, "%d", (int8_t)v);
        } else if(!strcmp(ty, "s16")) {
            w = snprintf(o, room, "%d", (int16_t)v);
        } else if(!strcmp(ty, "x")) {
            w = snprintf(o, room, "0x%x", v);
        } else if(!strcmp(ty, "p4")) {
            w = snprintf(o, room, "%u", v + 4);
        } else if(!strcmp(ty, "cond")) {
            w = snprintf(o, room, "%s", cond_names[v & 15]);
        } else if(!strcmp(ty, "fcond")) {
            w = snprintf(o, room, "%s", fcond_names[v & 15]);
        } else if(!strcmp(ty, "shl")) {
            w = v ? snprintf(o, room, " << %u", v) : 0;
        } else if(!strcmp(ty, "sh1")) {
            w = snprintf(o, room, " << %u", v + 1);
        } else if(!strcmp(ty, "spm")) {
            w = snprintf(o, room, "%d", 1 - (int)v);
        } else if(!strcmp(ty, "intr")) {
            w = v < 14 ? snprintf(o, room, "INT%u", v + 1) : snprintf(o, room, v == 14 ? "DLOGINT" : "RTOSINT");
        } else if(!strcmp(ty, "st0") || !strcmp(ty, "mst0")) {
            const char *const *names = ty[0] == 's' ? st0_names : mst0_names;
            const char *sep = ty[0] == 's' ? "|" : ",";
            if(!v) {
                w = snprintf(o, room, ty[0] == 's' ? "0" : "#0");
            }
            for(int i = 0; i < 8; i++) {
                if(v & (1u << i)) {
                    w += snprintf(o + w, room - w, "%s%s", w ? sep : "", names[i]);
                }
            }
        } else if(!strcmp(ty, "rh")) {
            w = snprintf(o, room, "R%uH", v);
        } else if(!strcmp(ty, "rl")) {
            w = snprintf(o, room, "R%uL", v);
        } else if(!strcmp(ty, "r")) {
            w = snprintf(o, room, "R%u", v);
        } else if(!strcmp(ty, "vrl")) {
            w = v <= 8 ? snprintf(o, room, "VR%uL", v) : 0;
        } else if(!strcmp(ty, "flags")) {
            static const char *const fl[11] = { "LVF", "LUF", "NF", "ZF", "NI", "ZI", "TF", "RNDQ16", "RNDQ32", "RNDF32", "RNDF64" };
            uint32_t val = d->f['V' - 'A'];
            for(int i = 0; i < 11; i++) {
                if(v & (1u << i)) {
                    w += snprintf(o + w, room - w, "%s%s=%u", w ? "," : "", fl[i], (val >> i) & 1);
                }
            }
        } else if(!strcmp(ty, "vr")) {
            w = v <= 8 ? snprintf(o, room, "VR%u", v) : 0;
        } else if(!strcmp(ty, "f16")) {
            /* 16-bit immediate: upper half of a float */
            union { uint32_t u; float f; } c = { v << 16 };
            w = snprintf(o, room, "%g", (double)c.f);
        } else {
            w = snprintf(o, room, "{%c:%s?}", name, ty);
        }
        (void)width;
        if(w < 0) {
            w = 0;
        }
        n += w < room ? w : room - 1;
    }
    buf[n] = 0;
}
