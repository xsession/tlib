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
    uint8_t rc;             /* AVRrc (reduced core: ATtiny4/5/9/10/20/40/102/104) */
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
    { "atmega808",   0x2000,    0x3FFF, 1, 0, 0, 0, 4, 0x4000, 0x2000,         0x2800 },
    { "atmega809",   0x2000,    0x3FFF, 1, 0, 0, 0, 4, 0x4000, 0x2000,         0x2800 },
    /* tinyAVR, from the ATDF files of Microchip's ATtiny device pack (classic AVR8, AVR8X = AVRxt, AVR8L = AVRrc);
     * the last column marks AVRrc. Flash is mapped into data space at 0x8000 (AVRxt) or 0x4000 (AVRrc). */
    { "attiny10",   0x400,    0x005F, 0, 0, 0, 0, 2, 0x4000, 0x400,                 0x0040, 1 },
    { "attiny102",  0x400,    0x005F, 0, 0, 0, 0, 2, 0x4000, 0x400,                 0x0040, 1 },
    { "attiny104",  0x400,    0x005F, 0, 0, 0, 0, 2, 0x4000, 0x400,                 0x0040, 1 },
    { "attiny13",   0x400,    0x009F, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0060, 0 },
    { "attiny13a",  0x400,    0x009F, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0060, 0 },
    { "attiny1604", 0x4000,   0x3FFF, 1, 0, 0, 0, 4, 0x8000, 0x4000,                0x3C00, 0 },
    { "attiny1606", 0x4000,   0x3FFF, 1, 0, 0, 0, 4, 0x8000, 0x4000,                0x3C00, 0 },
    { "attiny1607", 0x4000,   0x3FFF, 1, 0, 0, 0, 4, 0x8000, 0x4000,                0x3C00, 0 },
    { "attiny1614", 0x4000,   0x3FFF, 1, 0, 0, 0, 4, 0x8000, 0x4000,                0x3800, 0 },
    { "attiny1616", 0x4000,   0x3FFF, 1, 0, 0, 0, 4, 0x8000, 0x4000,                0x3800, 0 },
    { "attiny1617", 0x4000,   0x3FFF, 1, 0, 0, 0, 4, 0x8000, 0x4000,                0x3800, 0 },
    { "attiny1624", 0x4000,   0x3FFF, 1, 0, 0, 0, 4, 0x8000, 0x4000,                0x3800, 0 },
    { "attiny1626", 0x4000,   0x3FFF, 1, 0, 0, 0, 4, 0x8000, 0x4000,                0x3800, 0 },
    { "attiny1627", 0x4000,   0x3FFF, 1, 0, 0, 0, 4, 0x8000, 0x4000,                0x3800, 0 },
    { "attiny1634", 0x4000,   0x04FF, 0, 0, 0, 0, 4, 0x0,   0x0,                   0x0100, 0 },
    { "attiny167",  0x4000,   0x02FF, 0, 0, 0, 0, 4, 0x0,   0x0,                   0x0100, 0 },
    { "attiny20",   0x800,    0x00BF, 0, 0, 0, 0, 2, 0x4000, 0x800,                 0x0040, 1 },
    { "attiny202",  0x800,    0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x800,                 0x3F80, 0 },
    { "attiny204",  0x800,    0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x800,                 0x3F80, 0 },
    { "attiny212",  0x800,    0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x800,                 0x3F80, 0 },
    { "attiny214",  0x800,    0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x800,                 0x3F80, 0 },
    { "attiny2313", 0x800,    0x00DF, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0060, 0 },
    { "attiny2313a", 0x800,    0x00DF, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0060, 0 },
    { "attiny24",   0x800,    0x00DF, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0060, 0 },
    { "attiny24a",  0x800,    0x00DF, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0060, 0 },
    { "attiny25",   0x800,    0x00DF, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0060, 0 },
    { "attiny261",  0x800,    0x00DF, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0060, 0 },
    { "attiny261a", 0x800,    0x00DF, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0060, 0 },
    { "attiny3216", 0x8000,   0x3FFF, 1, 0, 0, 0, 4, 0x8000, 0x8000,                0x3800, 0 },
    { "attiny3217", 0x8000,   0x3FFF, 1, 0, 0, 0, 4, 0x8000, 0x8000,                0x3800, 0 },
    { "attiny3224", 0x8000,   0x3FFF, 1, 0, 0, 0, 4, 0x8000, 0x8000,                0x3400, 0 },
    { "attiny3226", 0x8000,   0x3FFF, 1, 0, 0, 0, 4, 0x8000, 0x8000,                0x3400, 0 },
    { "attiny3227", 0x8000,   0x3FFF, 1, 0, 0, 0, 4, 0x8000, 0x8000,                0x3400, 0 },
    { "attiny4",    0x200,    0x005F, 0, 0, 0, 0, 2, 0x4000, 0x200,                 0x0040, 1 },
    { "attiny40",   0x1000,   0x013F, 0, 0, 0, 0, 2, 0x4000, 0x1000,                0x0040, 1 },
    { "attiny402",  0x1000,   0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x1000,                0x3F00, 0 },
    { "attiny404",  0x1000,   0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x1000,                0x3F00, 0 },
    { "attiny406",  0x1000,   0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x1000,                0x3F00, 0 },
    { "attiny412",  0x1000,   0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x1000,                0x3F00, 0 },
    { "attiny414",  0x1000,   0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x1000,                0x3F00, 0 },
    { "attiny416",  0x1000,   0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x1000,                0x3F00, 0 },
    { "attiny417",  0x1000,   0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x1000,                0x3F00, 0 },
    { "attiny424",  0x1000,   0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x1000,                0x3E00, 0 },
    { "attiny426",  0x1000,   0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x1000,                0x3E00, 0 },
    { "attiny427",  0x1000,   0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x1000,                0x3E00, 0 },
    { "attiny4313", 0x1000,   0x015F, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0060, 0 },
    { "attiny43u",  0x1000,   0x015F, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0060, 0 },
    { "attiny44",   0x1000,   0x015F, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0060, 0 },
    { "attiny441",  0x1000,   0x01FF, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0100, 0 },
    { "attiny44a",  0x1000,   0x015F, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0060, 0 },
    { "attiny45",   0x1000,   0x015F, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0060, 0 },
    { "attiny461",  0x1000,   0x015F, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0060, 0 },
    { "attiny461a", 0x1000,   0x015F, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0060, 0 },
    { "attiny48",   0x1000,   0x01FF, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0100, 0 },
    { "attiny5",    0x200,    0x005F, 0, 0, 0, 0, 2, 0x4000, 0x200,                 0x0040, 1 },
    { "attiny804",  0x2000,   0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x2000,                0x3E00, 0 },
    { "attiny806",  0x2000,   0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x2000,                0x3E00, 0 },
    { "attiny807",  0x2000,   0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x2000,                0x3E00, 0 },
    { "attiny814",  0x2000,   0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x2000,                0x3E00, 0 },
    { "attiny816",  0x2000,   0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x2000,                0x3E00, 0 },
    { "attiny817",  0x2000,   0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x2000,                0x3E00, 0 },
    { "attiny824",  0x2000,   0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x2000,                0x3C00, 0 },
    { "attiny826",  0x2000,   0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x2000,                0x3C00, 0 },
    { "attiny827",  0x2000,   0x3FFF, 1, 0, 0, 0, 2, 0x8000, 0x2000,                0x3C00, 0 },
    { "attiny828",  0x2000,   0x02FF, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0100, 0 },
    { "attiny84",   0x2000,   0x025F, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0060, 0 },
    { "attiny841",  0x2000,   0x02FF, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0100, 0 },
    { "attiny84a",  0x2000,   0x025F, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0060, 0 },
    { "attiny85",   0x2000,   0x025F, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0060, 0 },
    { "attiny861",  0x2000,   0x025F, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0060, 0 },
    { "attiny861a", 0x2000,   0x025F, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0060, 0 },
    { "attiny87",   0x2000,   0x02FF, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0100, 0 },
    { "attiny88",   0x2000,   0x02FF, 0, 0, 0, 0, 2, 0x0,   0x0,                   0x0100, 0 },
    { "attiny9",    0x400,    0x005F, 0, 0, 0, 0, 2, 0x4000, 0x400,                 0x0040, 1 },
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
    s->rc = device->rc;
    s->io_base = (device->xt || device->rc) ? 0x00 : 0x20;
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
    env->debt = 0;
    env->io_end = device->io_end;
    env->wfi = 0;
}

/* set when cpu_init does not know the device name (the defaults of devices[0] are used) */
int avr_unknown_device = 0;

int cpu_init(const char *cpu_model)
{
    avr_unknown_device = 1;
    for(unsigned i = 0; i < sizeof(devices) / sizeof(devices[0]); i++) {
        if(cpu_model && !strcmp(cpu_model, devices[i].name)) {
            device = &devices[i];
            avr_unknown_device = 0;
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
