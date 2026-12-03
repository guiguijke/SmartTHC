#pragma once

#include <cstdint>

using byte = uint8_t;
using pin_size_t = uint8_t;
enum PinMode { INPUT, INPUT_PULLUP, OUTPUT };
enum PinStatus { LOW, HIGH };
constexpr pin_size_t SDA = 18;
constexpr pin_size_t SCL = 19;
constexpr pin_size_t A0 = 14;

void pinMode(pin_size_t pin, PinMode mode);
void digitalWrite(pin_size_t pin, PinStatus value);
PinStatus digitalRead(pin_size_t pin);
unsigned long millis();
unsigned long micros();

template <typename T>
T constrain(T value, T minimum, T maximum) {
    return value < minimum ? minimum : value > maximum ? maximum : value;
}
