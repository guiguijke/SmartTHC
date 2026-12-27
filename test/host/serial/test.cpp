#include "DisplayManager.h"
#include "EEPROMManager.h"
#include "SerialCommand.h"
#include "SpeedMonitor.h"
#include "THCController.h"

#include <cassert>
#include <iostream>

namespace {

struct Fixture {
    EEPROMManager eeprom;
    THCController thc;
    SpeedMonitor speed;
    DisplayManager display;
    SerialCommand commands;
    float tempFactor = 1.25f;

    Fixture() {
        Serial = TestSerial{};
        hostPinStates.fill(HIGH);
        commands.begin();
        eeprom.begin();
    }

    void tick(int capacity = 64) {
        Serial.capacity = capacity;
        commands.update(&eeprom, &thc, &speed, &display, tempFactor);
    }

    void drain(int capacity = 64) {
        for (int i = 0; i < 128; ++i) tick(capacity);
    }
};

void partialAndOversizedInput() {
    Fixture fixture;
    Serial.feed(" st");
    fixture.tick();
    hostMillis += Z_TEST_RX_TIMEOUT_MS;
    fixture.tick();
    assert(Serial.tx.empty());
    Serial.feed("AtUs \r\n");
    fixture.drain();
    assert(Serial.tx.find("state=WDT_FAULT\r\n") != std::string::npos);
    assert(Serial.tx.find("lcd_ready=no\r\n") != std::string::npos);

    Serial.tx.clear();
    fixture.thc.setWatchdogReady(true);
    Serial.feed("STATUS\n");
    fixture.drain();
    assert(Serial.tx.find("state=ADC_INVALID\r\n") != std::string::npos);

    Serial.tx.clear();
    Serial.feed("RESET_EEPROM" + std::string(80, ' ') + "\nHELP\n");
    fixture.tick();
    assert(Serial.available() > 0);
    fixture.drain();
    assert(fixture.tempFactor == 1.25f);
    assert(Serial.tx.find("command too long\r\n") != std::string::npos);
    assert(Serial.tx.find("TEST_Z_UP, STOP, HELP") != std::string::npos);
    assert(Serial.tx.find("STOP cancels TEST_Z_UP only.") != std::string::npos);
}

void zTestRequiresAnExactCommand() {
    Fixture fixture;
    Serial.feed("TEST_Z_UP\nSTOP\n");
    fixture.drain();
    assert(Serial.tx == "TEST_Z_UP REFUSED WDT\r\nSTOP No Z test active\r\n");

    fixture.thc.begin();
    fixture.thc.setWatchdogReady(true);
    fixture.thc.setSpeedMonitor(&fixture.speed);
    hostPinStates[ENABLE_PIN] = LOW;
    hostAdcReading = 0;
    const auto advance = [&fixture](int elapsed) {
        for (int i = 0; i < elapsed; ++i) {
            fixture.speed.update(++hostMillis);
            fixture.thc.update(hostMillis);
            fixture.commands.logStatus(hostMillis, &fixture.thc, &fixture.speed);
            fixture.tick();
        }
    };
    advance(1200);
    Serial.tx.clear();
    Serial.feed("TEST_Z_UP 5\nTEST_Z_UPX\nTEST_Z_UP" + std::string(80, ' ') + "\n");
    for (char byte : {'\0', '\v', '\f', '\x7f', static_cast<char>(0xff)}) {
        Serial.feed(std::string("TEST_Z_UP") + byte + "\n");
    }
    fixture.drain();
    assert(!fixture.thc.isZTestActive());
    assert(Serial.tx.find("ACCEPTED") == std::string::npos);
    assert(Serial.tx.find("command too long") != std::string::npos);
    assert(Serial.tx.find("invalid command byte") != std::string::npos);

    for (const char* prefix : {"TEST_Z_UP", "TEST_Z_UP\r", "TEST_", " "}) {
        Serial.tx.clear();
        Serial.feed(prefix);
        fixture.tick();
        hostMillis += Z_TEST_RX_TIMEOUT_MS;
        const std::string partial(prefix);
        if (partial == "TEST_") Serial.feed("Z_UP");
        if (partial == " ") Serial.feed("TEST_Z_UP");
        fixture.tick();
        Serial.feed("\n");
        fixture.drain();
        assert(!fixture.thc.isZTestActive());
        assert(Serial.tx == "TEST_Z_UP REFUSED STALE\r\n");
    }

    Serial.tx.clear();
    Serial.feed(" teSt_z_uP");
    fixture.drain();
    assert(!fixture.thc.isZTestActive());
    hostMillis += Z_TEST_RX_TIMEOUT_MS - 1;
    Serial.feed(" \r\nTEST_Z_UP\nRESET_EEPROM\n");
    fixture.drain();
    assert(fixture.thc.isZTestActive());
    assert(Serial.tx == "TEST_Z_UP ACCEPTED +5 mm\r\nTEST_Z_UP REFUSED BUSY\r\n"
                        "EEPROM reset rejected: Z test active\r\n");
    assert(fixture.tempFactor == 1.25f);

    Serial.feed("DEBUG\n");
    advance(Z_RELAY_SETTLE_MS + 10);
    Serial.feed("STATUS\nDEBUG\n");
    fixture.drain();
    assert(Serial.tx.find("state=Z_TEST\r\n") != std::string::npos);
    assert(Serial.tx.find("thc_active=no\r\n") != std::string::npos);
    assert(Serial.tx.find("z_owned=yes\r\n") != std::string::npos);
    assert(Serial.tx.find(" THC active (") == std::string::npos);

    // STOP must cancel even with a full TX queue. Report the result once
    // when the transport drains and never replay a rejected move.
    Serial.tx.clear();
    for (int i = 0; i < 50; ++i) {
        Serial.feed("unknown\n");
        fixture.tick(0);
    }
    Serial.feed("sT");
    fixture.tick(0);
    hostMillis += Z_TEST_RX_TIMEOUT_MS;
    Serial.feed("op\nTEST_Z_UP\n");
    fixture.tick(0);
    assert(!fixture.thc.isZTestActive());
    fixture.tick(0);
    fixture.drain();
    assert(!fixture.thc.isZTestActive());
    const auto result = Serial.tx.find("TEST_Z_UP ABORTED STOP\r\n");
    assert(result != std::string::npos);
    assert(Serial.tx.find("TEST_Z_UP ABORTED", result + 1) == std::string::npos);
}

void resetRequiresIdleAndValidAdc() {
    Fixture fixture;
    Serial.feed("RESET_EEPROM\n");
    fixture.drain();
    assert(Serial.tx.find("watchdog unavailable") != std::string::npos);
    assert(fixture.tempFactor == 1.25f);

    fixture.thc.setWatchdogReady(true);
    Serial.feed("RESET_EEPROM\n");
    fixture.drain();
    assert(Serial.tx.find("ADC unavailable") != std::string::npos);
    assert(fixture.tempFactor == 1.25f);

    fixture.thc.begin();
    hostAdcReading = 6000;
    for (int i = 0; i < FAST_AVERAGE_SIZE; ++i) fixture.thc.update(++hostMillis);
    assert(fixture.thc.isAdcVoltageValid());
    assert(fixture.thc.isArcDetected());
    Serial.feed("RESET_EEPROM\n");
    fixture.drain();
    assert(Serial.tx.find("arc or THC active") != std::string::npos);
    assert(fixture.tempFactor == 1.25f);

    hostAdcReading = 0;
    for (int i = 0; i < 2 * FAST_AVERAGE_SIZE; ++i) fixture.thc.update(++hostMillis);
    assert(!fixture.thc.isArcDetected());
    Serial.feed("RESET_EEPROM\n");
    fixture.drain();
    assert(fixture.tempFactor == DEFAULT_CORRECTION_FACTOR);
    assert(fixture.thc.getCorrectionFactor() == DEFAULT_CORRECTION_FACTOR);
}

void saturatedTransportDropsWholeLines() {
    Fixture fixture;
    for (int i = 0; i < 16; ++i) {
        Serial.feed("STATUS\n");
        fixture.tick(0);
    }
    assert(Serial.rx.empty());
    assert(Serial.writes == 0);

    fixture.drain(16);
    assert(Serial.tx.rfind("=== SmartTHC Status ===\r\n", 0) == 0);
    assert(Serial.tx.size() <= 1024);
    assert(Serial.tx.substr(Serial.tx.size() - 2) == "\r\n");
    size_t snapshot = 0;
    while (snapshot < Serial.tx.size()) {
        assert(Serial.tx.find("=== SmartTHC Status ===\r\n", snapshot) == snapshot);
        const std::string footer = "thc_inactive_reason=WDT_FAULT\r\n";
        const auto end = Serial.tx.find(footer, snapshot);
        assert(end != std::string::npos);
        assert(Serial.tx.find("=== SmartTHC Status ===\r\n", snapshot + 1) >= end);
        snapshot = end + footer.size();
    }

    Serial.tx.clear();
    Serial.feed("STATUS\n");
    fixture.drain(16);
    const auto marker = Serial.tx.find("serial_dropped_lines=");
    assert(marker != std::string::npos);
    assert(std::stoul(Serial.tx.substr(marker + sizeof("serial_dropped_lines=") - 1)) > 0);
}

void countLiftsWhenDebugIsOff() {
    Fixture fixture;
    fixture.thc.begin();
    fixture.thc.setWatchdogReady(true);
    fixture.thc.setSpeedMonitor(&fixture.speed);
    fixture.speed.setCutSpeed(USE_IMPERIAL ? 5.0f : 200.0f);
    hostPinStates[PLASMA_PIN] = LOW;
    hostPinStates[ENABLE_PIN] = LOW;
    hostAdcReading = 7000;

    const auto run = [&fixture](int elapsed) {
        for (int i = 0; i < elapsed; ++i) {
            ++hostMillis;
            SpeedMonitor::onStepX();
            fixture.speed.update(hostMillis);
            fixture.thc.update(hostMillis);
            fixture.commands.logStatus(hostMillis, &fixture.thc, &fixture.speed);
            fixture.tick();
        }
    };

    run(4000);
    assert(fixture.thc.isZOwnershipReady());
    Serial.feed("TEST_Z_UP\nSTOP\n");
    run(5);
    assert(Serial.tx.find("TEST_Z_UP REFUSED ") != std::string::npos);
    assert(Serial.tx.find("STOP No Z test active") != std::string::npos);
    assert(fixture.thc.isTHCActive() && fixture.thc.isZOwnershipReady());
    Serial.feed("DEBUG\n");
    run(5);
    hostAdcReading = 11000;
    run(40);
    Serial.feed("STATUS\n");
    run(30);
    assert(Serial.tx.find("state=SPIKE_HOLD") != std::string::npos);
    hostAdcReading = 7000;
    run(80);
    assert(Serial.tx.find("SPIKE_HOLD start") != std::string::npos);
    assert(Serial.tx.find("SPIKE_HOLD end") != std::string::npos);
    assert(Serial.tx.find("anti-dive TRIGGERED") == std::string::npos);
    Serial.feed("DEBUG\n");
    run(5);
    Serial.tx.clear();
    hostAdcReading = 11000;
    run(300);
    assert(fixture.thc.isAntiDiveActive());

    const std::string oneLift = "cum_lift=" + std::to_string(ANTI_DIVE_LIFT_STEPS) + "\r\n";
    Serial.feed("DEBUG\n");
    run(200);
    assert(Serial.tx.find(oneLift) != std::string::npos);
    assert(Serial.tx.find("anti-dive TRIGGERED") == std::string::npos);

    hostPinStates[ENABLE_PIN] = HIGH;
    run(10);
    assert(fixture.thc.isAntiDiveReturnRequired());
    assert(!fixture.thc.isAntiDiveActive());
    hostPinStates[ENABLE_PIN] = LOW;
    run(400);
    assert(fixture.thc.isAntiDiveHolding());
    assert(Serial.tx.find("anti-dive HOLD reason=waiting_for_voltage_return") != std::string::npos);
    assert(Serial.tx.find("anti-dive TRIGGERED") == std::string::npos);
    assert(Serial.tx.find("cum_lift=" + std::to_string(2 * ANTI_DIVE_LIFT_STEPS)) == std::string::npos);
}

} // namespace

int main() {
    partialAndOversizedInput();
    resetRequiresIdleAndValidAdc();
    zTestRequiresAnExactCommand();
    saturatedTransportDropsWholeLines();
    countLiftsWhenDebugIsOff();
    std::cout << "Serial framing, status, reset, Z test and TX backpressure passed\n";
}
