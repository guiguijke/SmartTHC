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
static void runLoops(unsigned milliseconds) {
    for (unsigned i = 0; i < milliseconds * 20; ++i) {
        hostSubMillisUs += 50;
        if (hostSubMillisUs == 1000) {
            hostSubMillisUs = 0;
            ++hostMillis;
        }
        if (hostSubMillisUs % 200 == 0) SpeedMonitor::onStepX();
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
}
