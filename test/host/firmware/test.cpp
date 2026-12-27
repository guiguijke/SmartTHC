#include "DisplayManager.h"
#include "EEPROMManager.h"
#include "THCController.h"
#include "WDT.h"
#include <cassert>

void setup();
void loop();
extern DisplayManager display;
extern EEPROMManager eeprom;
extern THCController thc;

// Each loop gets a 50 us slot. Simulate a 5 kHz step source using the real ISR.
static void runLoops(unsigned milliseconds, bool moving = true) {
    for (unsigned i = 0; i < milliseconds * 20; ++i) {
        hostSubMillisUs += 50;
        if (hostSubMillisUs == 1000) {
            hostSubMillisUs = 0;
            ++hostMillis;
        }
        if (moving && hostSubMillisUs % 200 == 0) SpeedMonitor::onStepX();
        loop();
    }
}

static void nextScreen() {
    hostPinStates[BUTTON_PIN] = LOW;
    runLoops(40);
    hostPinStates[BUTTON_PIN] = HIGH;
    runLoops(270);
}

int main() {
    hostClockStuck = true;
    hostAdcReading = 4011;  // 100 V through the configured 81.7:1 divider
    hostPinStates[ENABLE_PIN] = LOW;
    hostPinStates[THC_OFF_PIN] = HIGH;
    setup();
    Serial.feed("STA");
    // The host consumes no USB output and has not terminated its command.
    runLoops(1050);
    assert(thc.isZOwnershipReady() && thc.getMotorPosition() > 0);
    assert(display.getDiagnostics().timeouts > 0);
    const long firstPosition = thc.getMotorPosition();
    eeprom.scheduleSaveSetpoint(120.0f);
    runLoops(1050);
    assert(thc.getMotorPosition() > firstPosition && EEPROM.writes == 0);

    Serial.capacity = 4096;
    Serial.feed("TUS\n");
    runLoops(100);
    assert(Serial.tx.find("state=THC_ACTIVE") != std::string::npos);
    assert(Serial.tx.find(std::string("firmware_version=") + FIRMWARE_VERSION + "\r\n") != std::string::npos);
    assert(Serial.tx.find("lcd_ready=no") != std::string::npos);

    nextScreen();
    nextScreen();
    // Turn the calibration knob one detent, then leave the preview.
    hostPinStates[ENCODER_PIN_A] = LOW;
    runLoops(1);
    hostPinStates[ENCODER_PIN_B] = LOW;
    hostPinStates[ENCODER_PIN_A] = HIGH;
    runLoops(200);
    nextScreen();
    assert(thc.getCorrectionFactor() == 1.0f);
    hostPinStates[ENABLE_PIN] = HIGH;
    runLoops(5);
    const long stopped = thc.getMotorPosition();
    runLoops(50);
    assert(thc.getMotorPosition() == stopped && !thc.isZOwnershipReady());
    assert(thc.getCorrectionFactor() == 1.0f);
    assert(hostPinStates[SWITCH1] == HIGH && hostPinStates[SWITCH2] == HIGH);
    hostAdcReading = 0;
    runLoops(1100);
    assert(std::fabs(thc.getCorrectionFactor() - 1.01f) < 0.0001f);
    assert(EEPROM.writes > 0 && WDT.refreshes > 30000);
    EEPROMManager rebooted;
    rebooted.begin();
    THCParameters persisted;
    rebooted.loadParameters(persisted);
    assert(std::fabs(persisted.correctionFactor - 1.01f) < 0.0001f);

    // Test the complete serial-to-motor path with a stuck LCD bus and no XY source.
    hostPinStates[ENABLE_PIN] = LOW;
    runLoops(700, false);
    Serial.tx.clear();
    Serial.capacity = 4096;
    Serial.feed("test_z_up\r\nSTATUS\nTEST_Z_UP\nRESET_EEPROM\n");
    runLoops(100, false);
    assert(Serial.tx.find("TEST_Z_UP ACCEPTED") != std::string::npos);
    assert(Serial.tx.find("state=Z_TEST") != std::string::npos);
    assert(Serial.tx.find("TEST_Z_UP REFUSED BUSY") != std::string::npos);
    assert(Serial.tx.find("EEPROM reset rejected") != std::string::npos);
    const auto writes = EEPROM.writes;
    eeprom.scheduleSaveSetpoint(115.0f);
    runLoops(1400, false);
    assert(EEPROM.writes == writes && thc.getMotorPosition() > stopped);
    runLoops(2000, false);
    assert(EEPROM.writes > writes && thc.getMotorPosition() == stopped + Z_TEST_STEPS);
    assert(Serial.tx.find("TEST_Z_UP DONE") != std::string::npos);

    Serial.tx.clear();
    Serial.feed("TEST_Z_UP\n");
    runLoops(250, false);
    assert(thc.isZTestActive());
    Serial.feed("STOP\n");
    runLoops(5, false);
    assert(Serial.tx.find("TEST_Z_UP ABORTED STOP") != std::string::npos);
    const long cancelled = thc.getMotorPosition();
    assert(cancelled > stopped + Z_TEST_STEPS && cancelled < stopped + 2 * Z_TEST_STEPS);
    runLoops(3000, false);
    assert(!thc.isZTestActive() && thc.getMotorPosition() == cancelled);
    assert(hostPinStates[SWITCH1] == HIGH && hostPinStates[SWITCH2] == HIGH);
}
