/* Copyright (c) 2026 embeddyn contributors; MIT License. See interp8/cpu_state.h. */
#include "interp8/op_helper.inc.c"

/* the interpreter's surroundings: registers of peripherals and program memory are on the system bus */
uint32_t core_bus_read(uint32_t address)
{
    core_flush_cycles();
    return ldub_data(address);
}

void core_bus_write(uint32_t address, uint32_t value)
{
    core_flush_cycles();
    stb_data(address, value);
}

uint32_t core_fetch8(uint32_t address)
{
    return ldub_data(address);
}

uint32_t core_ram_read(uint32_t address)
{
    return ldub_data(address);
}

void core_ram_write(uint32_t address, uint32_t value)
{
    stb_data(address, value);
}
