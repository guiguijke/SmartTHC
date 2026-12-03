#pragma once

#include <cmath>
#include <cstdint>
#include <cstdlib>

using boolean = bool;
using byte = uint8_t;
using std::abs;

constexpr int LOW = 0;
constexpr int HIGH = 1;
constexpr int INPUT = 0;
constexpr int OUTPUT = 1;
constexpr int INPUT_PULLUP = 2;
constexpr int FALLING = 3;
constexpr int A0 = 14;

template <typename T>
T max(T first, T second) {
    return first > second ? first : second;
}

template <typename T>
T constrain(T value, T minimum, T maximum) {
    return value < minimum ? minimum : (value > maximum ? maximum : value);
}

void pinMode(uint8_t pin, int mode);
void digitalWrite(uint8_t pin, int value);
int digitalRead(uint8_t pin);
unsigned long millis();
unsigned long micros();
int analogRead(uint8_t pin);
void analogReadResolution(int bits);
void delayMicroseconds(unsigned int delay);
void attachInterrupt(int pin, void (*callback)(), int mode);
void noInterrupts();
void interrupts();

inline int digitalPinToInterrupt(int pin) {
    return pin;
}
