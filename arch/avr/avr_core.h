/*
 * AVR 8-bit CPU interpreter (AVRe, AVRe+ with 22-bit PC, AVRxt), independent of tlib so that it can be
 * tested natively. One call to avr_step executes one instruction.
 *
 * Copyright (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#pragma once

#include <stdint.h>

#define AVR_SREG_C 0x01
#define AVR_SREG_Z 0x02
#define AVR_SREG_N 0x04
#define AVR_SREG_V 0x08
#define AVR_SREG_S 0x10
#define AVR_SREG_H 0x20
#define AVR_SREG_T 0x40
#define AVR_SREG_I 0x80

/* avr_step event flags */
#define AVR_EV_SLEEP   0x01u    /* SLEEP executed */
#define AVR_EV_WDR     0x02u    /* WDR executed */
#define AVR_EV_BREAK   0x04u    /* BREAK executed */
#define AVR_EV_UNDEF   0x08u    /* undefined opcode (the PC is not advanced) */
#define AVR_EV_SPM     0x10u    /* SPM executed: the bus spm callback has run */
#define AVR_EV_RETI    0x20u    /* RETI executed */
#define AVR_EV_INHIBIT 0x40u    /* SEI or RETI: the next instruction runs before any interrupt */

typedef struct avr_bus {
    void *ctx;
    /* data space (registers, SREG/SP/RAMPx/EIND and, on AVRxt, mapped flash are handled by the core) */
    uint8_t (*rd8)(void *ctx, uint32_t address);
    void (*wr8)(void *ctx, uint32_t address, uint8_t value);
    /* program memory, byte address */
    uint16_t (*flash_rd16)(void *ctx, uint32_t byte_address);
    /* SPM: Z (with RAMPZ) byte address, R1:R0, and whether it was SPM Z+ */
    void (*spm)(void *ctx, uint32_t byte_address, uint16_t data);
} avr_bus;

typedef struct avr_state {
    uint32_t r[32];         /* R0..R31, 8 bits each */
    uint32_t pc;            /* byte address of the next instruction */
    uint32_t sp;
    uint32_t sreg;
    uint32_t rampz, eind, rampd, rampx, rampy;

    /* configuration */
    uint32_t xt;            /* AVRxt (megaAVR-0/tinyAVR-0/1/2): own cycle table, registers not in data space,
                               interrupts do not clear SREG.I */
    uint32_t rc;            /* AVRrc (reduced core, ATtiny4/5/9/10/20/40/102/104): R16-R31 only (register fields 0-15
                               name R16-R31), no MUL/MOVW/ADIW/SBIW/LPM/JMP/CALL/LDD/STD, one-word LDS/STS for
                               0x40-0xBF, own cycle table, registers not in data space */
    uint32_t pc22;          /* 22-bit PC (more than 128 KB flash): 3-byte return addresses */
    uint32_t has_rampz;     /* ELPM, RAMPZ at io_base+0x3B */
    uint32_t has_eind;      /* EIJMP/EICALL, EIND at io_base+0x3C */
    uint32_t io_base;       /* data address of I/O register 0 (0x20 classic, 0x00 AVRxt) */
    uint32_t flash_data_base;  /* AVRxt: flash mapped into data space at this address (0: none) */
    uint32_t flash_data_size;
    uint32_t flash_size;    /* bytes, for PC wrap */
    uint32_t vector_size;   /* bytes per interrupt vector (2 or 4) */
    uint32_t vector_base;   /* byte address of vector 0 */

    /* last instruction */
    uint32_t cycles;
    uint32_t last_insn;
} avr_state;

void avr_reset(avr_state *s);
/* Execute one instruction; returns AVR_EV_* flags. s->cycles is set to its cycle count. */
uint32_t avr_step(avr_state *s, const avr_bus *bus);
/* Number of 16-bit words of the instruction `insn` (1 or 2). */
int avr_insn_words(uint16_t insn);
/* Enter interrupt vector `vector` (push PC, clear I unless AVRxt); sets s->cycles. */
void avr_take_interrupt(avr_state *s, const avr_bus *bus, int vector);
/* Data-space access as the CPU sees it (core registers included). */
uint8_t avr_data_read(avr_state *s, const avr_bus *bus, uint32_t address);
void avr_data_write(avr_state *s, const avr_bus *bus, uint32_t address, uint8_t value);
