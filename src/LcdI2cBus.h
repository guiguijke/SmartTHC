#ifndef LCD_I2C_BUS_H
#define LCD_I2C_BUS_H

#include <stdint.h>

// Single-master I2C transport for the LCD expander. It advances at most one
// state per service call, including during clock stretching and bus recovery.
class LcdI2cBus {
public:
    enum class Result : uint8_t { Idle, Pending, Ack, Nack, Timeout };

    void begin();
    void send(uint8_t address, const uint8_t* data, uint8_t size, uint32_t now);
    void recover(uint32_t now);
    void service(uint32_t now);
    Result result() const { return transferResult; }

    static constexpr uint8_t MAX_DATA_BYTES = 6;

private:
    enum class State : uint8_t {
        Idle, Start, StartHold, DataSetup, ClockRise, ClockHigh, ClockFall,
        StopRise, StopHigh, StopRelease, StopCheck,
        RecoverCheck, RecoverRise, RecoverHigh, RecoverPulse
    };

    State state = State::Idle;
    Result transferResult = Result::Idle;
    Result stopResult = Result::Idle;
    uint8_t bytes[1 + MAX_DATA_BYTES];
    uint8_t length = 0;
    uint8_t byteIndex = 0;
    uint8_t bitIndex = 0;
    uint8_t recoveryClocks = 0;
    uint32_t stateSince = 0;
    uint32_t stateDelay = 0;

    void next(State newState, uint32_t now, uint32_t delay = 0);
    bool clockHigh(uint32_t now);
    void stop(Result result, uint32_t now);
    void finish(Result result);
};

#endif
