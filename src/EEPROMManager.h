/**
 * SmartTHC - EEPROM Manager
 *
 * Manages parameter save/load to EEPROM
 */

#ifndef EEPROM_MANAGER_H
#define EEPROM_MANAGER_H

#include <Arduino.h>
#include <EEPROM.h>
#include "Config.h"

// Parameter structure
struct THCParameters {
    float setpoint;
    float correctionFactor;
    float cutSpeed;
    float thresholdRatio;
    double kp;
    double ki;
    double kd;

    // Valid default values
    THCParameters()
        : setpoint(DEFAULT_SETPOINT)
        , correctionFactor(DEFAULT_CORRECTION_FACTOR)
        , cutSpeed(DEFAULT_CUT_SPEED)
        , thresholdRatio(DEFAULT_THRESHOLD_RATIO)
        , kp(DEFAULT_KP)
        , ki(DEFAULT_KI)
        , kd(DEFAULT_KD)
    {}
};

class EEPROMManager {
public:
    EEPROMManager();

    // Initialization - loads parameters or initializes with defaults
    void begin();

    // Load the current settings, including any pending changes.
    void loadParameters(THCParameters& params) const;
    void saveParameters(const THCParameters& params);

    // Individual saves (deferred)
    void scheduleSaveSetpoint(float value);
    void scheduleSaveCorrectionFactor(float value);
    void scheduleSaveCutSpeed(float value);
    void scheduleSaveThresholdRatio(float value);
    void scheduleSaveKp(double value);
    void scheduleSaveKi(double value);
    void scheduleSaveKd(double value);

    // Process deferred saves (call in loop)
    void update();

    // Reset to defaults
    void resetToDefaults();

    // Validation
    static bool validateSetpoint(float value);
    static bool validateCorrectionFactor(float value);
    static bool validateCutSpeed(float value);
    static bool validateThresholdRatio(float value);
    static bool validateKp(double value);
    static bool validateKi(double value);
    static bool validateKd(double value);

private:
    THCParameters pending;
    float pendingCutSpeedMm;
    bool dirty;
    uint32_t generation;
    int currentSlot;
    unsigned long lastWriteAttempt;
};

#endif // EEPROM_MANAGER_H
