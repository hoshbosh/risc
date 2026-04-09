#include "cpu/mem/dram.h"

Dram::Dram(uint64_t size){
    data = new uint8_t[size]{};
}

uint64_t Dram::read(uint64_t addr, uint8_t size){
    uint64_t value = 0;

    for (uint8_t i = 0; i < size; i++){
        value |= static_cast<uint64_t>(data[addr + i]) << (i * 8);
    }

    return value;
}

void Dram::write(uint64_t addr, uint8_t size, uint64_t value){
    for (uint8_t i = 0; i < size; i++)
        data[addr + i] = static_cast<uint8_t>(value >> (i * 8));
}