#include "Arduino.h"
#include "DisplayManager.h"

// Use the real header getters with test data and avoid linking motor control
// or interrupt logic during the LCD transport test.
#define private public
#include "THCController.h"
#include "SpeedMonitor.h"
#undef private

#include <array>
#include <cassert>
#include <string>

namespace {
uint32_t timeUs;

struct FakeLcd {
    std::array<char, 32> characters{};
    std::array<uint8_t, 8> arrowGlyph{};
    bool fourBit = false;
    bool secondNibble = false;
    bool isCgram = false;
    bool displayEnabled = false;
    bool entryIncrement = true;
    uint8_t upper = 0;
    uint8_t address = 0;
    uint8_t lastPort = 0;
    unsigned int clearWrites = 0;
    unsigned int displayOffWrites = 0;
    unsigned int eightBitTransitions = 0;

    void expanderWrite(uint8_t port) {
        const bool latch = (lastPort & 0x04) && !(port & 0x04);
        lastPort = port;
        if (!latch) {
            return;
        }

        const bool data = port & 0x01;
        uint8_t value = port & 0xf0;
        if (fourBit) {
            if (!secondNibble) {
                upper = value;
                secondNibble = true;
                return;
            }
            value = upper | (value >> 4);
            secondNibble = false;
        } else if (data) {
            return;
        }

        if (data) {
            if (isCgram && address < arrowGlyph.size()) {
                arrowGlyph[address] = value;
            } else if (!isCgram && address < 16) {
                characters[address] = char(value);
            } else if (!isCgram && address >= 0x40 && address < 0x50) {
                characters[16 + address - 0x40] = char(value);
            }
            address += entryIncrement ? 1 : -1;
        } else if (value & 0x80) {
            address = value & 0x7f;
            isCgram = false;
        } else if (value & 0x40) {
            address = value & 0x3f;
            isCgram = true;
        } else if (value >= 0x20 && value < 0x40) {
            if (fourBit && (value & 0x10)) {
                ++eightBitTransitions;
            }
            fourBit = !(value & 0x10);
        } else if (value >= 0x08 && value < 0x10) {
            displayEnabled = value & 0x04;
            if (!displayEnabled) {
                ++displayOffWrites;
            }
        } else if (value >= 0x04 && value < 0x08) {
            entryIncrement = value & 0x02;
        } else if (value == 1) {
            ++clearWrites;
            characters.fill(' ');
            address = 0;
            isCgram = false;
        } else if (value == 2 || value == 3) {
            address = 0;
            isCgram = false;
        }
    }

    std::string row(int index) const {
        return std::string(characters.data() + index * 16, 16);
    }
};

struct FakeBus {
    FakeLcd lcd;
    bool clockMasterLow = false;
    bool dataMasterLow = false;
    bool clockStuck = false;
    int dataStuckForClocks = 0;
    bool ackLow = false;
    bool transaction = false;
    bool nackNextData = false;
    uint8_t bits = 0;
    uint8_t value = 0;
    unsigned int bytes = 0;
    unsigned int starts = 0;
    unsigned int recoveryPulses = 0;

    bool clockHigh() const { return !clockMasterLow && !clockStuck; }
    bool dataHigh() const { return !dataMasterLow && !dataStuckForClocks && !ackLow; }

    void setPin(pin_size_t pin, bool output) {
        const bool oldClock = clockHigh();
        const bool oldData = dataHigh();
        if (pin == SCL) {
            clockMasterLow = output;
        } else {
            assert(pin == SDA);
            dataMasterLow = output;
        }

        if (oldClock && clockHigh() && oldData != dataHigh()) {
            transaction = !dataHigh();
            if (transaction) {
                bits = value = 0;
                bytes = 0;
                ++starts;
            }
        } else if (!oldClock && clockHigh()) {
            if (transaction) {
                if (bits < 8) {
                    value = uint8_t((value << 1) | uint8_t(dataHigh()));
                }
                ++bits;
            } else if (dataStuckForClocks > 0) {
                --dataStuckForClocks;
                ++recoveryPulses;
            }
        } else if (oldClock && !clockHigh() && transaction) {
            if (bits == 8) {
                if (bytes == 0) {
                    ackLow = value == (LCD_I2C_ADDRESS << 1);
                } else {
                    ackLow = !nackNextData;
                    nackNextData = false;
                }
            } else if (bits == 9) {
                if (ackLow && bytes > 0) {
                    lcd.expanderWrite(value);
                }
                ++bytes;
                bits = value = 0;
                ackLow = false;
            }
        }
    }
};

FakeBus bus;

void run(DisplayManager& display, uint32_t duration) {
    for (uint32_t passed = 0; passed < duration; passed += 5) {
        timeUs += 5;
        display.service(timeUs);
    }
}
}

void pinMode(pin_size_t pin, PinMode mode) {
    bus.setPin(pin, mode == OUTPUT);
}

void digitalWrite(pin_size_t, PinStatus value) {
    assert(value == LOW); // Never actively drive high on an open-drain bus.
}

PinStatus digitalRead(pin_size_t pin) {
    return (pin == SCL ? bus.clockHigh() : bus.dataHigh()) ? HIGH : LOW;
}

unsigned long micros() { return timeUs; }
unsigned long millis() { return timeUs / 1000; }

THCController::THCController() :
    Setpoint(110.0), Kp(1500.0), Ki(50.0), Kd(100.0),
    fastVoltage(123.4f), uncorrectedFast(120.0f), enablePinLow(true),
    plasmaStabilized(true), thcActive(true), zReferencePosition(0),
    zOwnership(ZOwnership::Settling), antiDiveHolding(false), adcVoltageValid(true) {
    stepper.setCurrentPosition(long(1.5f * STEPS_PER_MM_Z));
}

SpeedMonitor::SpeedMonitor() : cutSpeed(10000.0f), thresholdRatio(0.8f), filteredSpeed(789.0f) {}

void testPeriodicRefresh(THCController& thc, SpeedMonitor& speed) {
    constexpr uint32_t interval = 60000000;
    bus = FakeBus{};
    timeUs = UINT32_MAX - 10000000;
    DisplayManager display;
    display.begin();
    thc.adcVoltageValid = true;
    thc.fastVoltage = 123.4f;
    display.update(millis(), 0, &thc, &speed, 1.0f);
    for (unsigned int attempt = 0; attempt < 40000 && !display.getDiagnostics().ready; ++attempt) {
        run(display, 5);
    }
    assert(display.getDiagnostics().ready);
    const uint32_t firstInitializedAt = timeUs;
    run(display, 150000);
    const auto healthyImage = bus.lcd.characters;
    const auto healthyGlyph = bus.lcd.arrowGlyph;
    assert(bus.lcd.row(0) == "Act:123.4V   789");

    timeUs = firstInitializedAt + interval - 10; // First deadline crosses micros() rollover.
    const auto idleStarts = bus.starts;
    run(display, 5);
    assert(bus.starts == idleStarts && display.getDiagnostics().periodicRefreshes == 0);

    const auto clears = bus.lcd.clearWrites;
    const auto offWrites = bus.lcd.displayOffWrites;
    const auto modeChanges = bus.lcd.eightBitTransitions;
    for (unsigned int attempt = 0; attempt < 35000; ++attempt) {
        run(display, 5);
        assert(bus.lcd.displayEnabled && bus.lcd.characters == healthyImage);
        assert(bus.lcd.arrowGlyph == healthyGlyph && bus.lcd.fourBit);
    }
    assert(bus.lcd.clearWrites == clears && bus.lcd.displayOffWrites == offWrites);
    assert(bus.lcd.eightBitTransitions == modeChanges);
    assert(display.getDiagnostics().periodicRefreshes == 1);
    assert(display.getDiagnostics().resyncs == 0);
    const auto refreshedStarts = bus.starts;
    run(display, 175000);
    assert(bus.starts == refreshedStarts && display.getDiagnostics().periodicRefreshes == 1);

    // Both desynchronizations below leave the backpack working and need no user command.
    for (const bool halfNibblePending : {false, true}) {
        bus.lcd.fourBit = halfNibblePending;
        bus.lcd.secondNibble = halfNibblePending;
        bus.lcd.upper = 0x40;
        bus.lcd.characters.fill('?');
        bus.lcd.arrowGlyph.fill(0xff);
        bus.lcd.entryIncrement = false;
        bus.lcd.displayEnabled = false;
        timeUs += interval;
        run(display, 175000);
        assert(bus.lcd.displayEnabled && bus.lcd.characters == healthyImage);
        assert(bus.lcd.arrowGlyph == healthyGlyph && bus.lcd.fourBit);
        assert(bus.lcd.clearWrites == clears);
        assert(display.getDiagnostics().nacks == 0 && display.getDiagnostics().timeouts == 0);
        assert(display.getDiagnostics().resyncs == 0);
        assert(display.getDiagnostics().periodicRefreshes == (halfNibblePending ? 3u : 2u));
    }

    bus.nackNextData = true;
    timeUs += interval;
    run(display, 20000);
    assert(display.getDiagnostics().nacks == 1 && !display.getDiagnostics().ready);
    assert(display.getDiagnostics().periodicRefreshes == 3);
    run(display, 400000);
    assert(display.getDiagnostics().ready && display.getDiagnostics().resyncs == 1);
    assert(display.getDiagnostics().periodicRefreshes == 3 && bus.lcd.characters == healthyImage);
}

int main() {
    // Exercise power-on and GPIO scheduling across micros() rollover.
    timeUs = UINT32_MAX - 10000;
    DisplayManager display;
    THCController thc;
    SpeedMonitor speed;
    display.begin();
    display.update(millis(), 0, &thc, &speed, 1.0f);
    run(display, 225000);
    assert(display.getDiagnostics().ready);
    assert(display.getDiagnostics().resyncs == 0);
    assert(bus.lcd.row(0) == "Act:123.4V   789");
    const std::string expectedTarget = std::string("Tgt") + '\0' + "110.0V Z+1.5";
    assert(bus.lcd.row(1) == expectedTarget);

    const auto starts = bus.starts;
    display.update(millis(), 0, &thc, &speed, 1.0f);
    run(display, 5000);
    assert(bus.starts == starts);
    thc.adcVoltageValid = false;
    display.update(millis(), 0, &thc, &speed, 1.0f);
    run(display, 20000);
    assert(bus.lcd.row(0) == "Act:-----V   789");
    thc.adcVoltageValid = true;

    // Interrupt a transfer with a new desired page. The old ACK must commit
    // exactly the byte sent, and a NACK must restart and restore the newest page.
    display.update(millis(), 1, &thc, &speed, 1.0f);
    run(display, 400);
    display.update(millis(), 2, &thc, &speed, 1.25f);
    bus.nackNextData = true;
    run(display, 20000);
    assert(display.getDiagnostics().nacks == 1);
    assert(!display.getDiagnostics().ready);
    run(display, 435000);
    assert(display.getDiagnostics().ready);
    assert(display.getDiagnostics().resyncs == 1);
    assert(bus.lcd.row(0) == "V Corr: 1.25    ");
    assert(bus.lcd.row(1) == "B:120.0 A:150.0 ");

    for (int page = 3; page < 8; ++page) {
        static const char* const rows[] = {
            "CutSpd: 10000   ", "Spd Ths:  80.0% ", "PID Kp: 1500.000",
            "PID Ki:  50.0000", "PID Kd:  100.000"
        };
        display.update(millis(), page, &thc, &speed, 1.0f);
        run(display, 175000);
        assert(bus.lcd.row(0) == rows[page - 3]);
    }

    // With SCL held low a transfer expires and both lines are released.
    bus.clockStuck = true;
    display.update(millis(), 3, &thc, &speed, 1.0f);
    run(display, 10000);
    assert(display.getDiagnostics().timeouts == 1);
    assert(!bus.clockMasterLow && !bus.dataMasterLow);
    bus.clockStuck = false;

    // A target holding SDA low can release after the software recovery pulses.
    bus.dataStuckForClocks = 6;
    run(display, 425000);
    assert(bus.recoveryPulses == 6);
    assert(display.getDiagnostics().resyncs == 2);
    assert(bus.lcd.row(0) == "CutSpd: 10000   ");

    // The expander still ACKs after the LCD itself loses its 4-bit state.
    bus.lcd.fourBit = false;
    bus.lcd.characters.fill('?');
    display.requestResync();
    run(display, 175000);
    assert(display.getDiagnostics().resyncs == 3);
    assert(display.getDiagnostics().nacks == 1);
    assert(display.getDiagnostics().timeouts == 1);
    assert(bus.lcd.row(0) == "CutSpd: 10000   ");
    assert(bus.lcd.row(1).substr(0, 12) == "Unit: mm/min");

    // The first update can occur after notification and after millis() rolls
    // over. Blinking and expiry use the event timestamp.
    const uint32_t liftStarted = UINT32_MAX - 100;
    display.notifyAntiDiveActivated(liftStarted);
    display.update(uint32_t(liftStarted + ANTI_DIVE_BLINK_INTERVAL), 0, &thc, &speed, 1.0f);
    run(display, 175000);
    assert(bus.lcd.row(0).substr(12) == "    ");
    display.update(uint32_t(liftStarted + ANTI_DIVE_DISPLAY_DURATION - 2 * ANTI_DIVE_BLINK_INTERVAL),
                   0, &thc, &speed, 1.0f);
    run(display, 40000);
    assert(bus.lcd.row(0).substr(12) == "ADIV");
    display.update(uint32_t(liftStarted + ANTI_DIVE_DISPLAY_DURATION), 0, &thc, &speed, 1.0f);
    run(display, 40000);
    assert(bus.lcd.row(0).substr(12) == " 789");

    display.notifyAntiDiveActivated(liftStarted);
    thc.antiDiveHolding = true;
    display.update(uint32_t(liftStarted + ANTI_DIVE_BLINK_INTERVAL), 0, &thc, &speed, 1.0f);
    run(display, 40000);
    assert(bus.lcd.row(0).substr(12) == "HOLD");
    thc.antiDiveHolding = false;
    display.update(uint32_t(liftStarted + 2 * ANTI_DIVE_BLINK_INTERVAL), 0, &thc, &speed, 1.0f);
    run(display, 40000);
    assert(bus.lcd.row(0).substr(12) == " 789"); // No residual ADIV blink after HOLD.
    thc.antiDiveHolding = true;
    display.update(uint32_t(liftStarted + ANTI_DIVE_DISPLAY_DURATION + 1), 0, &thc, &speed, 1.0f);
    run(display, 40000);
    assert(bus.lcd.row(0).substr(12) == "HOLD"); // Resume high with no fresh lift event.
    display.update(uint32_t(liftStarted + 2 * ANTI_DIVE_DISPLAY_DURATION), 0, &thc, &speed, 1.0f);
    run(display, 40000);
    assert(bus.lcd.row(0).substr(12) == "HOLD");
    thc.antiDiveHolding = false;

    thc.fastVoltage = 9.96f;
    thc.setMotorPosition(long(-1.5f * STEPS_PER_MM_Z));
    display.update(millis(), 0, &thc, &speed, 1.0f);
    run(display, 40000);
    assert(bus.lcd.row(0).substr(4, 5) == " 10.0");
    assert(bus.lcd.row(0).substr(12) == " 789");
    assert(bus.lcd.row(1).substr(12) == "-1.5");
    thc.fastVoltage = 999.96f; // Rounds to a value too wide for the five-cell field.
    display.update(millis(), 0, &thc, &speed, 1.0f);
    run(display, 40000);
    assert(bus.lcd.row(0).substr(4, 5) == "-----");

    testPeriodicRefresh(thc, speed);
}
