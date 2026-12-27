/**
 * SmartTHC - Main
 *
 * Modular THC system orchestration
 * Arduino Uno R4 Minima
 */

#include <Arduino.h>
#include <WDT.h>
#include "Config.h"
#include "EncoderManager.h"
#include "SpeedMonitor.h"
#include "EEPROMManager.h"
#include "THCController.h"
#include "DisplayManager.h"
#include "SerialCommand.h"

// ============================================================================
// MODULE INSTANCES
// ============================================================================

EncoderManager encoder;
SpeedMonitor speedMonitor;
EEPROMManager eeprom;
THCController thc;
DisplayManager display;
SerialCommand serialCmd;

// ============================================================================
// GLOBAL VARIABLES
// ============================================================================

int currentScreen = 0;
int prevScreen = -1;
float tempCorrectionFactor = DEFAULT_CORRECTION_FACTOR;
float pendingCorrectionFactor = DEFAULT_CORRECTION_FACTOR;
bool correctionPending = false;

// Timing
unsigned long lastDisplayTime = 0;
unsigned long lastPidTime = 0;

// Loop stats
unsigned long statsWindowStart = 0;
unsigned long previousLoopStartUs = 0;
unsigned long loopExecutionTimeSum = 0;
unsigned int loopCount = 0;
unsigned long maxLoopUs = 0;
unsigned long maxPidGapUs = 0;

// ============================================================================
// PROTOTYPES
// ============================================================================

void handleParameterAdjustment(int delta);
void notifyAntiDiveIfNeeded();

// ============================================================================
// SETUP
// ============================================================================

void setup() {
    // Serial init
    serialCmd.begin(115200);

    serialCmd.logMessage("SmartTHC - Initializing...");

    // EEPROM init
    eeprom.begin();

    // Load parameters
    THCParameters params;
    eeprom.loadParameters(params);

    // Apply parameters
    thc.setSetpoint(params.setpoint);
    thc.setCorrectionFactor(params.correctionFactor);
    tempCorrectionFactor = params.correctionFactor;

    speedMonitor.setCutSpeed(params.cutSpeed);
    speedMonitor.setThresholdRatio(params.thresholdRatio);

    thc.setKp(params.kp);
    thc.setKi(params.ki);
    thc.setKd(params.kd);

    // Module init
    encoder.begin();
    speedMonitor.begin();
    thc.begin();
    thc.setSpeedMonitor(&speedMonitor);
    display.begin();

    // DFU flash window: hold 3 s before arming the watchdog so PlatformIO
    // can catch the board in a stable state during re-flash. If the user
    // firmware ever crashes in a tight loop (WDT-triggered reboot cycle),
    // without this delay the host can't complete the 1200-baud touch +
    // dfu-util upload before the next reset fires. 3 s is a comfortable
    // margin for dfu-util on the Uno R4 Minima; raise if flashing over a
    // slow USB hub.
    // WDT.begin() on the Uno R4 takes a value in MILLISECONDS (range
    // 1..5592 ms). The WDT_TIMEOUT_* enum values from the FSP header are
    // plain indices starting at 0 — do NOT pass them here.
    serialCmd.logMessage("SmartTHC - DFU window 3s before WDT arms...");
    const unsigned long wdtBootDelayStart = millis();
    while (millis() - wdtBootDelayStart < 3000) {
        delay(10);
    }
    bool watchdogReady = WDT.begin(5500) != 0;
    thc.setWatchdogReady(watchdogReady);
    serialCmd.logMessage(watchdogReady ? "SmartTHC - WDT armed; ready"
                                       : "SmartTHC - WDT failed; Z inhibited");
    statsWindowStart = millis();
    previousLoopStartUs = lastPidTime = micros();
}

// ============================================================================
// MAIN LOOP
// ============================================================================

void loop() {
    WDT.refresh();
    unsigned long loopStartUs = micros();
    unsigned long loopIntervalUs = loopStartUs - previousLoopStartUs;
    previousLoopStartUs = loopStartUs;
    loopExecutionTimeSum += loopIntervalUs;
    if (loopIntervalUs > maxLoopUs) maxLoopUs = loopIntervalUs;
    loopCount++;
    unsigned long currentTime = millis();

    // ------------------------------------------------------------------------
    // 1. Encoder update (rotation + button)
    // ------------------------------------------------------------------------
    encoder.update();
    if (encoder.takeLongPress()) {
        display.requestResync();
    }

    // ------------------------------------------------------------------------
    // 2. Button handling (screen change)
    // ------------------------------------------------------------------------
    if (encoder.isButtonClicked()) {
        prevScreen = currentScreen;
        currentScreen = (currentScreen + 1) % NB_SCREENS;

        // Enter/exit temporary correction screen
        if (currentScreen == 2 && prevScreen != 2) {
            tempCorrectionFactor = correctionPending ? pendingCorrectionFactor : thc.getCorrectionFactor();
            serialCmd.logMessage("Entering temporary voltage_correction_factor adjustment mode");
        }
        if (prevScreen == 2 && currentScreen != 2) {
            pendingCorrectionFactor = tempCorrectionFactor;
            correctionPending = abs(pendingCorrectionFactor - thc.getCorrectionFactor()) > 0.001f;
            if (correctionPending) serialCmd.logMessage("Voltage calibration queued until arc off");
        }
    }

    // ------------------------------------------------------------------------
    // 3. Rotary encoder handling (parameter adjustment)
    // ------------------------------------------------------------------------
    int encoderDelta = encoder.getDelta();
    if (encoderDelta != 0) {
        handleParameterAdjustment(encoderDelta);
    }

    // ------------------------------------------------------------------------
    // 4. Speed monitor update
    // ------------------------------------------------------------------------
    speedMonitor.update(currentTime);

    // ------------------------------------------------------------------------
    // 5. THC controller update (PID, anti-dive, motor)
    // ------------------------------------------------------------------------
    // Run at 1kHz
    unsigned long currentMicros = micros();
    unsigned long pidGapUs = currentMicros - lastPidTime;
    if (pidGapUs >= PID_INTERVAL_US) {
        if (pidGapUs > maxPidGapUs) maxPidGapUs = pidGapUs;
        thc.update(currentTime);
        lastPidTime = currentMicros;

        // Notify display if anti-dive just activated
        notifyAntiDiveIfNeeded();
    }

    // Run motor as often as possible
    thc.runMotor();
    display.service(micros());

    // ------------------------------------------------------------------------
    // 6. LCD display update
    // ------------------------------------------------------------------------
    if (currentTime - lastDisplayTime >= DISPLAY_INTERVAL) {
        display.update(currentTime, currentScreen, &thc, &speedMonitor,
                       tempCorrectionFactor);
        lastDisplayTime = currentTime;
    }

    // ------------------------------------------------------------------------
    // 7. Serial command processing and logging
    // ------------------------------------------------------------------------
    if (correctionPending && thc.isIdleForSettings()) {
        thc.setCorrectionFactor(pendingCorrectionFactor);
        eeprom.scheduleSaveCorrectionFactor(pendingCorrectionFactor);
        correctionPending = false;
        serialCmd.logMessage("Voltage calibration applied");
    }
    serialCmd.update(&eeprom, &thc, &speedMonitor, &display, tempCorrectionFactor);
    serialCmd.logStatus(currentTime, &thc, &speedMonitor);

    // ------------------------------------------------------------------------
    // 8. Deferred EEPROM saves
    // ------------------------------------------------------------------------
    // A serial command may have started a Z test during this loop.
    if (thc.isIdleForSettings()) {
        eeprom.update();
    }

    // ------------------------------------------------------------------------
    // 9. Execution stats
    // ------------------------------------------------------------------------
    if (currentTime - statsWindowStart >= LOOP_LOG_INTERVAL) {
        unsigned long avgLoopTime = loopExecutionTimeSum / loopCount;
        serialCmd.logLoopStats(currentTime, avgLoopTime, maxLoopUs, maxPidGapUs);
        statsWindowStart = currentTime;
        loopExecutionTimeSum = 0;
        loopCount = 0;
        maxLoopUs = 0;
        maxPidGapUs = 0;
    }
}

// ============================================================================
// HELPER FUNCTIONS
// ============================================================================

void handleParameterAdjustment(int delta) {
    switch (currentScreen) {
        case 1: { // Setpoint
            float newSetpoint = thc.getSetpoint() + delta;
            if (newSetpoint < SETPOINT_MIN) newSetpoint = SETPOINT_MIN;
            if (newSetpoint > SETPOINT_MAX) newSetpoint = SETPOINT_MAX;
            thc.setSetpoint(newSetpoint);
            eeprom.scheduleSaveSetpoint(newSetpoint);
            break;
        }
        case 2: { // Correction factor (temporary)
            tempCorrectionFactor += delta * 0.01f;
            if (tempCorrectionFactor < CORRECTION_FACTOR_MIN)
                tempCorrectionFactor = CORRECTION_FACTOR_MIN;
            if (tempCorrectionFactor > CORRECTION_FACTOR_MAX)
                tempCorrectionFactor = CORRECTION_FACTOR_MAX;
            break;
        }
        case 3: { // Cut speed
            float newSpeed = speedMonitor.getCutSpeed() + delta * CUT_SPEED_ADJUST_STEP;
            speedMonitor.setCutSpeed(newSpeed);
            eeprom.scheduleSaveCutSpeed(speedMonitor.getCutSpeed());
            break;
        }
        case 4: { // Threshold ratio
            float newRatio = speedMonitor.getThresholdRatio() + delta * 0.1f;
            speedMonitor.setThresholdRatio(newRatio);
            eeprom.scheduleSaveThresholdRatio(speedMonitor.getThresholdRatio());
            break;
        }
        case 5: { // Kp
            double newKp = thc.getKp() + delta * 1.0;
            thc.setKp(newKp);
            eeprom.scheduleSaveKp(thc.getKp());
            break;
        }
        case 6: { // Ki
            double newKi = thc.getKi() + delta * 0.5;
            thc.setKi(newKi);
            eeprom.scheduleSaveKi(thc.getKi());
            break;
        }
        case 7: { // Kd
            double newKd = thc.getKd() + delta * 0.5;
            thc.setKd(newKd);
            eeprom.scheduleSaveKd(thc.getKd());
            break;
        }
        default:
            break;
    }
}

void notifyAntiDiveIfNeeded() {
    // Check if anti-dive just activated
    AntiDiveEvent event = thc.getAntiDiveEvent();
    if (event.justActivated) {
        display.notifyAntiDiveActivated(event.startTime);
        thc.clearAntiDiveJustActivated();
    }
}
