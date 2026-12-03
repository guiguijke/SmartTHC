#include "DisplayManager.h"
#include "SpeedMonitor.h"
#include "THCController.h"
#include <cmath>
#include <string.h>

namespace {
constexpr uint8_t ENABLE_BIT = 0x04;
constexpr uint8_t BACKLIGHT_BIT = 0x08;
constexpr uint8_t REGISTER_SELECT_BIT = 0x01;
constexpr uint8_t SET_DDRAM_ADDRESS = 0x80;
constexpr uint8_t SECOND_ROW_OFFSET = 0x40;
constexpr uint32_t POWER_ON_WAIT_US = 50000;
constexpr uint32_t RETRY_INTERVAL_US = 250000;
constexpr uint32_t PERIODIC_REFRESH_US = 60000000;
constexpr uint32_t DECIMAL_SCALE[] = {1, 10, 100, 1000, 10000};
constexpr double MAX_SCALED_VALUE = 100000000.0; // At most eight digits in any field

enum class TransferType : uint8_t { ExpanderIdle, Nibble, Command, Data };
enum class InitScope : uint8_t { Both, FullOnly, PeriodicOnly };
struct InitStep {
    uint8_t value;
    TransferType type;
    uint16_t waitUs;
    InitScope scope = InitScope::Both;
};

constexpr InitStep initSequence[] = {
    {BACKLIGHT_BIT, TransferType::ExpanderIdle, 2000},
    {0x30, TransferType::Nibble, 4500, InitScope::FullOnly},
    {0x30, TransferType::Nibble, 150, InitScope::FullOnly},
    {0x30, TransferType::Nibble, 150, InitScope::FullOnly},
    {0x20, TransferType::Nibble, 50, InitScope::FullOnly},
    // A synchronized LCD decodes 0x83 and 0x82, changing only the cursor
    // address. If a nibble is pending, the first 0x8 completes it and the
    // middle pair becomes 0x38 (8-bit mode) unless already in 8-bit mode.
    // An 8-bit LCD sees the final 0x2 as Function Set to 4-bit mode.
    {0x80, TransferType::Nibble, 150, InitScope::PeriodicOnly},
    {0x30, TransferType::Nibble, 150, InitScope::PeriodicOnly},
    {0x80, TransferType::Nibble, 150, InitScope::PeriodicOnly},
    {0x20, TransferType::Nibble, 50, InitScope::PeriodicOnly},
    {0x28, TransferType::Command, 50},   // 4-bit, two lines, 5x8 characters
    {0x08, TransferType::Command, 50, InitScope::FullOnly},   // Display off
    {0x01, TransferType::Command, 2000, InitScope::FullOnly}, // Clear display
    {0x02, TransferType::Command, 2000, InitScope::PeriodicOnly}, // Undo shift, preserve DDRAM
    {0x06, TransferType::Command, 50},   // Increment cursor, no display shift
    {0x40 | (CHAR_ARROW_RIGHT << 3), TransferType::Command, 50},
    {0x00, TransferType::Data, 50},
    {0x04, TransferType::Data, 50},
    {0x06, TransferType::Data, 50},
    {0x1f, TransferType::Data, 50},
    {0x1f, TransferType::Data, 50},
    {0x06, TransferType::Data, 50},
    {0x04, TransferType::Data, 50},
    {0x00, TransferType::Data, 50},
    {0x0c, TransferType::Command, 50}    // Display on, cursor and blink off
};
constexpr uint8_t INIT_STEPS = sizeof(initSequence) / sizeof(initSequence[0]);
}

void DisplayManager::begin() {
    bus.begin();
    memset(desired, ' ', sizeof(desired));
    restart(micros(), POWER_ON_WAIT_US);
}

void DisplayManager::restart(uint32_t now, uint32_t delay, InitMode mode) {
    phase = Phase::RecoverBus;
    initMode = mode;
    diagnostics.ready = false;
    memset(shown, UNKNOWN_CELL, sizeof(shown));
    nextAddress = UNKNOWN_CELL;
    scanIndex = 0;
    dirty = true;
    initIndex = 0;
    waitSince = now;
    waitDuration = delay;
}

void DisplayManager::service(uint32_t now) {
    if (transfersPending) {
        bus.service(now);
        const auto result = bus.result();
        if (result != LcdI2cBus::Result::Pending) {
            transfersPending = false;
            completeTransfer(result, now);
        }
        return;
    }

    if (resyncRequested) {
        resyncRequested = false;
        restart(now, 0);
    } else if (phase == Phase::Draw && now - lastInitAt >= PERIODIC_REFRESH_US) {
        // The backpack can keep acknowledging even if the LCD has lost
        // 4-bit synchronization. Recover the protocol without erasing DDRAM
        // or turning the display off on every routine refresh.
        restart(now, 0, InitMode::Periodic);
    }

    if (now - waitSince < waitDuration) {
        return;
    }

    switch (phase) {
        case Phase::RecoverBus:
            bus.recover(now);
            transfersPending = true;
            break;
        case Phase::Initialize:
            while (initIndex < INIT_STEPS) {
                const InitScope scope = initSequence[initIndex].scope;
                if (scope == InitScope::Both ||
                    (scope == InitScope::FullOnly && initMode == InitMode::Full) ||
                    (scope == InitScope::PeriodicOnly && initMode == InitMode::Periodic)) {
                    break;
                }
                ++initIndex;
            }
            if (initIndex < INIT_STEPS) {
                const InitStep& step = initSequence[initIndex];
                if (step.type == TransferType::ExpanderIdle) {
                    bus.send(LCD_I2C_ADDRESS, &step.value, 1, now);
                    transfersPending = true;
                } else {
                    sendByte(step.value, step.type == TransferType::Data,
                             step.type == TransferType::Nibble, now);
                }
            } else {
                phase = Phase::Draw;
                diagnostics.ready = true;
                lastInitAt = now;
                if (initMode == InitMode::Periodic) {
                    ++diagnostics.periodicRefreshes;
                } else if (initializedOnce) {
                    ++diagnostics.resyncs;
                }
                initializedOnce = true;
            }
            break;
        case Phase::Draw:
            if (dirty) {
                drawNextCell(now);
            }
            break;
    }
}

void DisplayManager::completeTransfer(LcdI2cBus::Result result, uint32_t now) {
    if (result != LcdI2cBus::Result::Ack) {
        if (result == LcdI2cBus::Result::Nack) {
            ++diagnostics.nacks;
        } else {
            ++diagnostics.timeouts;
        }
        restart(now, RETRY_INTERVAL_US);
        return;
    }

    switch (phase) {
        case Phase::RecoverBus:
            phase = Phase::Initialize;
            break;
        case Phase::Initialize:
            waitSince = now;
            waitDuration = initSequence[initIndex++].waitUs;
            break;
        case Phase::Draw:
            if (writeCursor) {
                nextAddress = writeIndex;
            } else {
                shown[writeIndex] = writeValue;
                scanIndex = (writeIndex + 1) % CELL_COUNT;
                nextAddress = scanIndex % LCD_COLUMNS != 0 ? scanIndex : UNKNOWN_CELL;
            }
            break;
    }
}

void DisplayManager::sendByte(uint8_t value, bool data, bool nibbleOnly, uint32_t now) {
    const uint8_t control = BACKLIGHT_BIT | (data ? REGISTER_SELECT_BIT : 0);
    const uint8_t high = (value & 0xf0) | control;
    const uint8_t low = ((value << 4) & 0xf0) | control;
    // The expander latches each byte as it arrives. Three expander writes set
    // the nibble while E is low, raise E, then lower E. At standard speed they
    // also space the enable edges far enough apart for HD44780 commands.
    const uint8_t packet[] = {high, uint8_t(high | ENABLE_BIT), high,
                              low,  uint8_t(low | ENABLE_BIT),  low};
    bus.send(LCD_I2C_ADDRESS, packet, nibbleOnly ? 3 : sizeof(packet), now);
    transfersPending = true;
}

void DisplayManager::drawNextCell(uint32_t now) {
    for (uint8_t offset = 0; offset < CELL_COUNT; ++offset) {
        const uint8_t index = (scanIndex + offset) % CELL_COUNT;
        if (shown[index] == desired[index]) {
            continue;
        }

        writeIndex = index;
        writeCursor = nextAddress != index;
        if (writeCursor) {
            const uint8_t rowOffset = index < LCD_COLUMNS ? 0 : SECOND_ROW_OFFSET;
            sendByte(SET_DDRAM_ADDRESS | (rowOffset + index % LCD_COLUMNS), false, false, now);
        } else {
            writeValue = desired[index];
            sendByte(writeValue, true, false, now);
        }
        return;
    }
    dirty = false;
}

void DisplayManager::update(unsigned long currentTime, int currentScreen,
                            THCController* thc, SpeedMonitor* speedMonitor,
                            float tempCorrectionFactor) {
    memset(desired, ' ', sizeof(desired));
    switch (currentScreen) {
        case 0:
            drawMain(currentTime, thc, speedMonitor);
            break;
        case 1:
            putText(0, 0, "Set V:");
            putNumber(0, 7, 5, 1, thc->getSetpoint());
            putText(0, 12, "V");
            break;
        case 2: {
            const float base = thc->getUncorrectedFast();
            putText(0, 0, "V Corr:");
            putNumber(0, 8, 4, 2, tempCorrectionFactor);
            putText(1, 0, "B:");
            putText(1, 8, "A:");
            if (thc->isAdcVoltageValid()) {
                putNumber(1, 2, 5, 1, base);
                putNumber(1, 10, 5, 1, base * tempCorrectionFactor);
            } else {
                putText(1, 2, "-----");
                putText(1, 10, "-----");
            }
            break;
        }
        case 3:
            putText(0, 0, "CutSpd:");
            putNumber(0, 8, 5, 0, speedMonitor->getCutSpeed());
            putText(1, 0, "Unit:");
            putText(1, 6, SPEED_UNIT_LONG);
            break;
        case 4:
            putText(0, 0, "Spd Ths:");
            putNumber(0, 9, 5, 1, speedMonitor->getThresholdRatio() * 100.0f);
            putText(0, 14, "%");
            break;
        case 5:
            putText(0, 0, "PID Kp:");
            putNumber(0, 8, 8, 3, thc->getKp());
            break;
        case 6:
            putText(0, 0, "PID Ki:");
            putNumber(0, 8, 8, 4, thc->getKi());
            break;
        case 7:
            putText(0, 0, "PID Kd:");
            putNumber(0, 8, 8, 3, thc->getKd());
            break;
    }
    dirty = true;
}

void DisplayManager::drawMain(unsigned long now, THCController* thc, SpeedMonitor* speedMonitor) {
    putText(0, 0, "Act:     V");
    if (thc->isTHCActive() && thc->isZOwnershipReady()) {
        desired[3] = CHAR_ARROW_RIGHT;
    }
    if (thc->isAdcVoltageValid()) {
        putNumber(0, 4, 5, 1, thc->getFastVoltage());
    } else {
        putText(0, 4, "-----");
    }

    const bool holding = thc->isAntiDiveHolding();
    const uint32_t antiDiveElapsed = uint32_t(now) - antiDiveAt;
    if (holding || antiDiveElapsed >= ANTI_DIVE_DISPLAY_DURATION) {
        showAntiDive = false;
    }
    if (holding) {
        putText(0, 12, "HOLD");
    } else if (showAntiDive) {
        if ((antiDiveElapsed / ANTI_DIVE_BLINK_INTERVAL) % 2 == 0) {
            putText(0, 12, "ADIV");
        }
    } else {
        const float speed = speedMonitor->getFilteredSpeed();
        putNumber(0, 12, 4, 0, std::isfinite(speed) ? int(constrain(speed, 0.0f, 9999.0f)) : 0);
    }

    putText(1, 0, "Tgt:     V");
    if (thc->isEnableLow()) {
        desired[LCD_COLUMNS + 3] = CHAR_ARROW_RIGHT;
    }
    putNumber(1, 4, 5, 1, thc->getSetpoint());
    if (thc->isPlasmaStabilized()) {
        const float delta = constrain(thc->getZDeltaMm(), -9.9f, 9.9f);
        putText(1, 10, std::signbit(delta) ? " Z-" : " Z+");
        putNumber(1, 13, 3, 1, std::fabs(delta));
    } else {
        putText(1, 10, " Z----");
    }
}

void DisplayManager::putText(uint8_t row, uint8_t column, const char* text) {
    while (column < LCD_COLUMNS && *text) {
        desired[row * LCD_COLUMNS + column++] = *text++;
    }
}

void DisplayManager::putNumber(uint8_t row, uint8_t column, uint8_t width,
                               uint8_t decimals, double value) {
    uint8_t* const field = &desired[row * LCD_COLUMNS + column];
    const double scaled = std::fabs(value) * DECIMAL_SCALE[decimals] + 0.5;
    if (!(scaled < MAX_SCALED_VALUE)) {
        memset(field, '-', width);
        return;
    }

    // Scale and round once, then emit the decimal digits with integer ops.
    // LCD fields are already padded with spaces by update().
    uint32_t magnitude = static_cast<uint32_t>(scaled);
    char text[LCD_COLUMNS];
    char* const end = text + sizeof(text);
    char* digit = end;
    for (uint8_t fraction = 0; fraction < decimals; ++fraction) {
        *--digit = char('0' + magnitude % 10);
        magnitude /= 10;
    }
    if (decimals > 0) {
        *--digit = '.';
    }
    do {
        *--digit = char('0' + magnitude % 10);
        magnitude /= 10;
    } while (magnitude != 0);
    if (std::signbit(value)) {
        *--digit = '-';
    }

    const auto length = end - digit;
    if (length <= width) {
        memcpy(field + width - length, digit, length);
    } else {
        memset(field, '-', width);
    }
}

void DisplayManager::notifyAntiDiveActivated(uint32_t startTime) {
    showAntiDive = true;
    antiDiveAt = startTime;
}
