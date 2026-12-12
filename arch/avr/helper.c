/*
 * AVR CPU: device configuration, reset, MMU stubs.
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include <string.h>
#include "cpu.h"
#include "infrastructure.h"
#include "arch_callbacks.h"

typedef struct avr_device {
    const char *name;
    uint32_t flash_size;
    uint32_t ramend;
    uint8_t xt, pc22, rampz, eind;
    uint32_t vector_size;
    uint32_t flash_data_base, flash_data_size;
    uint32_t io_end;
} avr_device;

static const avr_device devices[] = {
    /* name          flash      RAMEND  xt pc22 rampz eind vec  flash in data space  I/O below */
    { "atmega328p",  0x8000,    0x08FF, 0, 0, 0, 0, 4, 0, 0,                   0x0100 },
    { "atmega328",   0x8000,    0x08FF, 0, 0, 0, 0, 4, 0, 0,                   0x0100 },
    { "atmega168",   0x4000,    0x04FF, 0, 0, 0, 0, 4, 0, 0,                   0x0100 },
    { "atmega32u4",  0x8000,    0x0AFF, 0, 0, 0, 0, 4, 0, 0,                   0x0100 },
    { "atmega2560",  0x40000,   0x21FF, 0, 1, 1, 1, 4, 0, 0,                   0x0200 },
    { "atmega1280",  0x20000,   0x21FF, 0, 0, 1, 0, 4, 0, 0,                   0x0200 },
    { "atmega1284p", 0x20000,   0x40FF, 0, 0, 1, 0, 4, 0, 0,                   0x0100 },
    { "atmega4809",  0xC000,    0x3FFF, 1, 0, 0, 0, 4, 0x4000, 0xC000,         0x2800 },
    { "atmega4808",  0xC000,    0x3FFF, 1, 0, 0, 0, 4, 0x4000, 0xC000,         0x2800 },
    { "atmega164p",  0x4000,    0x04FF, 0, 0, 0, 0, 4, 0, 0,                   0x0100 },
    { "atmega324p",  0x8000,    0x08FF, 0, 0, 0, 0, 4, 0, 0,                   0x0100 },
    { "atmega644p",  0x10000,   0x10FF, 0, 0, 0, 0, 4, 0, 0,                   0x0100 },
    { "atmega644",   0x10000,   0x10FF, 0, 0, 0, 0, 4, 0, 0,                   0x0100 },
    { "atmega1284",  0x20000,   0x40FF, 0, 0, 1, 0, 4, 0, 0,                   0x0100 },
    /* the older megaAVR generation: I/O registers end at 0x5F, SRAM starts at 0x60 */
    { "atmega16",    0x4000,    0x045F, 0, 0, 0, 0, 4, 0, 0,                   0x0060 },
    { "atmega16a",   0x4000,    0x045F, 0, 0, 0, 0, 4, 0, 0,                   0x0060 },
    { "atmega32",    0x8000,    0x085F, 0, 0, 0, 0, 4, 0, 0,                   0x0060 },
    { "atmega32a",   0x8000,    0x085F, 0, 0, 0, 0, 4, 0, 0,                   0x0060 },
    { "atmega8",     0x2000,    0x045F, 0, 0, 0, 0, 2, 0, 0,                   0x0060 },
    { "atmega88",    0x2000,    0x04FF, 0, 0, 0, 0, 2, 0, 0,                   0x0100 },
    { "atmega48",    0x1000,    0x02FF, 0, 0, 0, 0, 2, 0, 0,                   0x0100 },
    /* megaAVR 0-series: 48 KB, 32 KB, 16 KB and 8 KB parts; RAM ends at 0x3FFF */
    { "atmega3208",  0x8000,    0x3FFF, 1, 0, 0, 0, 4, 0x4000, 0x8000,         0x2800 },
    { "atmega3209",  0x8000,    0x3FFF, 1, 0, 0, 0, 4, 0x4000, 0x8000,         0x2800 },
    { "atmega1608",  0x4000,    0x3FFF, 1, 0, 0, 0, 4, 0x4000, 0x4000,         0x2800 },
    { "atmega1609",  0x4000,    0x3FFF, 1, 0, 0, 0, 4, 0x4000, 0x4000,         0x2800 },
    { "atmega808",   0x2000,    0x3FFF, 1, 0, 0, 0, 2, 0x4000, 0x2000,         0x2800 },
    { "atmega809",   0x2000,    0x3FFF, 1, 0, 0, 0, 2, 0x4000, 0x2000,         0x2800 },
    { "attiny85",    0x2000,    0x025F, 0, 0, 0, 0, 2, 0, 0,                   0x0060 },
};

static const avr_device *device = &devices[0];

/* start of the application section (megaAVR 0-series BOOTEND fuse): reset and interrupt vectors live there */
uint32_t avr_application_start = 0;

void cpu_reset(CPUState *env)
{
    avr_state *s = &env->a;
    s->xt = device->xt;
    s->pc22 = device->pc22;
    s->has_rampz = device->rampz;
    s->has_eind = device->eind;
    s->io_base = device->xt ? 0x00 : 0x20;
    s->flash_data_base = device->flash_data_base;
    s->flash_data_size = device->flash_data_size;
    s->flash_size = device->flash_size;
    s->vector_size = device->vector_size;
    s->vector_base = avr_application_start;
    avr_reset(s);
    env->ramend = device->ramend;
    s->sp = device->ramend;
    env->pc = s->pc;
    env->pending_vector = -1;
    env->inhibit = 0;
    env->sleeping = 0;
    env->tb_extra = 0;
    env->tb_index = 0;
    env->tb_icount = 0;
    env->tb_flushed = 0;
    env->io_end = device->io_end;
    env->wfi = 0;
}

int cpu_init(const char *cpu_model)
{
    for(unsigned i = 0; i < sizeof(devices) / sizeof(devices[0]); i++) {
        if(cpu_model && !strcmp(cpu_model, devices[i].name)) {
            device = &devices[i];
            break;
        }
    }
    cpu_reset(cpu);
    return 0;
}

void tlib_arch_dispose(void)
{
}

int cpu_handle_mmu_fault(CPUState *env, target_ulong address, int access_type, int mmu_idx, int access_width,
                         int no_page_fault, target_phys_addr_t *paddr)
{
    *paddr = address;
    tlb_set_page(env, address & TARGET_PAGE_MASK, address & TARGET_PAGE_MASK, PAGE_READ | PAGE_WRITE | PAGE_EXEC, mmu_idx,
                 TARGET_PAGE_SIZE);
    return 0;
}

target_phys_addr_t cpu_get_phys_page_debug(CPUState *env, target_ulong addr)
{
    return addr;
}

uint64_t cpu_get_state_for_memory_transaction(CPUState *env, target_ulong addr, int access_type)
{
    return 0;
}
