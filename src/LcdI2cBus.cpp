#include "LcdI2cBus.h"
#include <Arduino.h>

namespace {
constexpr uint32_t BUS_PHASE_US = 8;    // Standard-mode timings, including bus rise time
constexpr uint32_t CLOCK_TIMEOUT_US = 2000;
constexpr uint8_t RECOVERY_CLOCKS = 9;
constexpr uint8_t ACK_BIT = 8;

void release(pin_size_t pin) {
    pinMode(pin, INPUT_PULLUP);
}

void pullLow(pin_size_t pin) {
    // On the Uno R4, OUTPUT configures the output latch low. Preload it
    // explicitly before enabling the output so the bus is never driven high.
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
}
}

void LcdI2cBus::begin() {
    release(SDA);
    release(SCL);
}

void LcdI2cBus::send(uint8_t address, const uint8_t* data, uint8_t size, uint32_t now) {
    bytes[0] = address << 1;
    for (uint8_t index = 0; index < size; ++index) {
        bytes[index + 1] = data[index];
    }
    length = size + 1;
    byteIndex = 0;
    bitIndex = 0;
    transferResult = Result::Pending;
    next(State::Start, now);
}

void LcdI2cBus::recover(uint32_t now) {
    release(SDA);
    release(SCL);
    recoveryClocks = 0;
    transferResult = Result::Pending;
    next(State::RecoverCheck, now, BUS_PHASE_US);
}

void LcdI2cBus::service(uint32_t now) {
    if (now - stateSince < stateDelay) {
        return;
    }

    switch (state) {
        case State::Idle:
            break;
        case State::Start:
            if (clockHigh(now)) {
                if (digitalRead(SDA) == LOW) {
                    finish(Result::Timeout);
                } else {
                    pullLow(SDA);
                    next(State::StartHold, now, BUS_PHASE_US);
                }
            }
            break;
        case State::StartHold:
            pullLow(SCL);
            next(State::DataSetup, now);
            break;
        case State::DataSetup:
            if (bitIndex == ACK_BIT || (bytes[byteIndex] & (0x80 >> bitIndex))) {
                release(SDA);
            } else {
                pullLow(SDA);
            }
            next(State::ClockRise, now, BUS_PHASE_US);
            break;
        case State::ClockRise:
            release(SCL);
            next(State::ClockHigh, now);
            break;
        case State::ClockHigh:
            if (clockHigh(now)) {
                next(State::ClockFall, now, BUS_PHASE_US);
            }
            break;
        case State::ClockFall: {
            const bool nack = bitIndex == ACK_BIT && digitalRead(SDA) == HIGH;
            pullLow(SCL);
            if (nack) {
                stop(Result::Nack, now);
            } else if (bitIndex != ACK_BIT) {
                ++bitIndex;
                next(State::DataSetup, now);
            } else if (++byteIndex == length) {
                stop(Result::Ack, now);
            } else {
                bitIndex = 0;
                next(State::DataSetup, now);
            }
            break;
        }
        case State::StopRise:
            release(SCL);
            next(State::StopHigh, now);
            break;
        case State::StopHigh:
            if (clockHigh(now)) {
                next(State::StopRelease, now, BUS_PHASE_US);
            }
            break;
        case State::StopRelease:
            release(SDA);
            next(State::StopCheck, now, BUS_PHASE_US);
            break;
        case State::StopCheck:
            finish(digitalRead(SDA) == HIGH && digitalRead(SCL) == HIGH ?
                   stopResult : Result::Timeout);
            break;
        case State::RecoverCheck:
            if (clockHigh(now)) {
                if (digitalRead(SDA) == HIGH) {
                    finish(Result::Ack);
                } else {
                    pullLow(SCL);
                    next(State::RecoverRise, now, BUS_PHASE_US);
                }
            }
            break;
        case State::RecoverRise:
            release(SCL);
            next(State::RecoverHigh, now);
            break;
        case State::RecoverHigh:
            if (clockHigh(now)) {
                // Allow the target to change SDA before the next falling edge.
                ++recoveryClocks;
                next(State::RecoverPulse, now, BUS_PHASE_US);
            }
            break;
        case State::RecoverPulse:
            if (digitalRead(SDA) == HIGH) {
                pullLow(SCL);
                stop(Result::Ack, now);
            } else if (recoveryClocks == RECOVERY_CLOCKS) {
                finish(Result::Timeout);
            } else {
                pullLow(SCL);
                next(State::RecoverRise, now, BUS_PHASE_US);
            }
            break;
    }
}

void LcdI2cBus::next(State newState, uint32_t now, uint32_t delay) {
    state = newState;
    stateSince = now;
    stateDelay = delay;
}

bool LcdI2cBus::clockHigh(uint32_t now) {
    if (digitalRead(SCL) == HIGH) {
        return true;
    }
    if (now - stateSince >= CLOCK_TIMEOUT_US) {
        finish(Result::Timeout);
    }
    return false;
}

void LcdI2cBus::stop(Result result, uint32_t now) {
    pullLow(SDA);
    stopResult = result;
    next(State::StopRise, now, BUS_PHASE_US);
}

void LcdI2cBus::finish(Result result) {
    if (result == Result::Timeout) {
        release(SDA);
        release(SCL);
    }
    state = State::Idle;
    transferResult = result;
}
