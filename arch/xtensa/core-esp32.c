/*
 * Copyright (c) 2018, Max Filippov, Open Source and Linux Lab.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the Open Source and Linux Lab nor the
 *       names of its contributors may be used to endorse or promote products
 *       derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY
 * DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
 * ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 * SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "osdep.h"
#include "cpu.h"

#include "core-esp32/core-isa.h"
#include "overlay_tool.h"

#define xtensa_modules xtensa_modules_esp32
#include "core-esp32/xtensa-modules.c.inc"

/* clock_freq_khz is per nanosecond here, as for the ESP8266: the platform's cycle timer runs at 1 GHz, so
   CCOUNT = ns * 480 / 1000; the Xtensa CPU divides that by 2/3/6 for 240/160/80 MHz (CycleCounterDivider, set by
   the ESP32 DPORT model) and scales CCOMPARE to match (CompareTimeScale). */
XtensaConfig esp32 __attribute__((unused)) = {
    .name = "esp32",
    .isa_internal = &xtensa_modules,
    .clock_freq_khz = 480 /* see above */,
    /* the LX6 single-precision FPU (with DIV0/RECIP0/SQRT0) is the "fpu" ISA, as in de233_fpu */
    .opcode_translators =
        (const XtensaOpcodeTranslators *[]) {
                                             &xtensa_core_opcodes,
                                             &xtensa_fpu_opcodes,
                                             NULL, },
    DEFAULT_SECTIONS
};
