#pragma once

#include "Arduino.h"
#include <array>
#include <cstring>

class TestEeprom {
public:
    std::array<uint8_t, FLASH_TOTAL_SIZE> memory;
    int failedWriteBytes = -1;
    unsigned int writes = 0;

    TestEeprom() { memory.fill(0xff); }
    uint8_t read(int address) const { return memory.at(address); }

    template <typename T> void get(int address, T& value) const {
        std::memcpy(&value, memory.data() + address, sizeof(value));
    }

    template <typename T> void put(int address, const T& value) {
        ++writes;
        const int base = address - address % FLASH_BLOCK_SIZE;
        std::array<uint8_t, FLASH_BLOCK_SIZE> page;
        std::memcpy(page.data(), memory.data() + base, page.size());
        std::memcpy(page.data() + address - base, &value, sizeof(value));
        std::fill_n(memory.begin() + base, page.size(), 0xff);
        const size_t count = failedWriteBytes < 0 ? page.size() : static_cast<size_t>(failedWriteBytes);
        std::memcpy(memory.data() + base, page.data(), count);
        failedWriteBytes = -1;
    }
};

inline TestEeprom EEPROM;
