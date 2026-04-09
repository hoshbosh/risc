#pragma once

#include<cstdint>

class Dram {
    uint8_t* data;

    public:
        Dram(uint64_t size);
        uint64_t read(uint64_t addr, uint8_t size);
        void write(uint64_t addr, uint8_t size, uint64_t value);
};