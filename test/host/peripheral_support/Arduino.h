#pragma once

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <iomanip>
#include <sstream>
#include <string>

using byte = uint8_t;
using boolean = bool;
using pin_size_t = uint8_t;
using std::abs;
using std::max;
using std::min;
using std::isfinite;

#define constrain(value, low, high) ((value) < (low) ? (low) : ((value) > (high) ? (high) : (value)))

#define FLASH_BLOCK_SIZE 1024
#define FLASH_TOTAL_SIZE 8192

constexpr int A0 = 14;
constexpr int SDA = 18;
constexpr int SCL = 19;
constexpr int LOW = 0;
constexpr int HIGH = 1;
constexpr int INPUT = 0;
constexpr int INPUT_PULLUP = 2;
constexpr int OUTPUT = 1;
constexpr int FALLING = 3;

inline unsigned long hostMillis = 0;
inline unsigned int hostSubMillisUs = 0;
inline bool hostClockStuck = false;
inline int hostAdcReading = 6000;
inline std::array<int, 32> hostPinStates = [] {
    std::array<int, 32> states;
    states.fill(HIGH);
    return states;
}();
inline unsigned long millis() { return hostMillis; }
inline unsigned long micros() { return hostMillis * 1000 + hostSubMillisUs; }
inline void delay(unsigned long ms) { hostMillis += ms; }
inline void delayMicroseconds(unsigned int) {}
inline void pinMode(int pin, int mode) {
    if ((pin == SDA || pin == SCL) && mode == INPUT_PULLUP) hostPinStates.at(pin) = HIGH;
}
inline void digitalWrite(int pin, int value) { hostPinStates.at(pin) = value; }
inline int digitalRead(int pin) { return pin == SCL && hostClockStuck ? LOW : hostPinStates.at(pin); }
inline void analogReadResolution(int) {}
inline int analogRead(int) { return hostAdcReading; }
inline void noInterrupts() {}
inline void interrupts() {}
inline int digitalPinToInterrupt(int pin) { return pin; }
inline void attachInterrupt(int, void (*)(), int) {}

class Print {
public:
    virtual size_t write(uint8_t byte) = 0;

    template <typename T> void print(const T& value) {
        std::ostringstream stream;
        stream << value;
        send(stream.str());
    }

    void print(double value, int precision) {
        std::ostringstream stream;
        stream << std::fixed << std::setprecision(precision) << value;
        send(stream.str());
    }

    void println() { send("\r\n"); }

    template <typename T> void println(const T& value) {
        print(value);
        println();
    }

    void println(double value, int precision) {
        print(value, precision);
        println();
    }

private:
    void send(const std::string& value) {
        for (const unsigned char byte : value) write(byte);
    }
};

struct TestSerial {
    std::deque<uint8_t> rx;
    std::string tx;
    int capacity = 0;
    unsigned int writes = 0;

    void begin(long) {}
    int available() const { return static_cast<int>(rx.size()); }
    int availableForWrite() const { return capacity; }
    int read() {
        if (rx.empty()) return -1;
        const uint8_t byte = rx.front();
        rx.pop_front();
        return byte;
    }
    size_t write(const uint8_t* bytes, size_t count) {
        assert(count <= static_cast<size_t>(capacity));
        tx.append(reinterpret_cast<const char*>(bytes), count);
        capacity -= static_cast<int>(count);
        ++writes;
        return count;
    }
    void feed(const std::string& value) {
        rx.insert(rx.end(), value.begin(), value.end());
    }
};

inline TestSerial Serial;
