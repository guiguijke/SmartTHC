#include "EEPROMManager.h"

#include <cassert>
#include <cmath>
#include <iostream>

namespace {

THCParameters load(const EEPROMManager& manager) {
    THCParameters params;
    manager.loadParameters(params);
    return params;
}

void flush(EEPROMManager& manager) {
    hostMillis += EEPROM_WRITE_INTERVAL;
    manager.update();
}

void legacyMigrationAndUnits() {
    EEPROM = TestEeprom{};
    EEPROM.put(EEPROM_SETPOINT_ADDR, 123.0f);
    EEPROM.put(EEPROM_CUT_SPEED_ADDR, 300.0f);
    EEPROM.put(EEPROM_KP_ADDR, 42.0);
    EEPROM.put(EEPROM_INITIALIZED_FLAG, EEPROM_INIT_FLAG_VALUE);

    EEPROMManager manager;
    manager.begin();
    assert(load(manager).setpoint == 123.0f);
    assert(load(manager).cutSpeed == DEFAULT_CUT_SPEED);
    assert(load(manager).kp == 42.0);
    manager.scheduleSaveCutSpeed(USE_IMPERIAL ? 10.0f : 254.0f);
    flush(manager);

    // Both builds write the same physical speed to the versioned format.
    float stored;
    EEPROM.get(FLASH_BLOCK_SIZE + 16, stored);
    assert(std::fabs(stored - 254.0f) < 0.001f);

    EEPROMManager rebooted;
    rebooted.begin();
    assert(std::fabs(load(rebooted).cutSpeed - (USE_IMPERIAL ? 10.0f : 254.0f)) < 0.001f);
    assert(load(rebooted).setpoint == 123.0f);
    assert(load(rebooted).kp == 42.0);
}

void legacyZeroIsUnitIndependent() {
    EEPROM = TestEeprom{};
    EEPROM.put(EEPROM_CUT_SPEED_ADDR, 0.0f);
    EEPROM.put(EEPROM_INITIALIZED_FLAG, EEPROM_INIT_FLAG_VALUE);
    EEPROMManager manager;
    manager.begin();
    assert(load(manager).cutSpeed == 0.0f);
    flush(manager);

    EEPROMManager rebooted;
    rebooted.begin();
    assert(load(rebooted).cutSpeed == 0.0f);
}

void changeBackToDefaultAndResetPendingSettings() {
    EEPROM = TestEeprom{};
    EEPROMManager manager;
    manager.begin();
    manager.scheduleSaveSetpoint(111.0f);
    flush(manager);

    EEPROMManager rebooted;
    rebooted.begin();
    assert(load(rebooted).setpoint == 111.0f);
    rebooted.scheduleSaveSetpoint(DEFAULT_SETPOINT);
    flush(rebooted);

    EEPROMManager adjusted;
    adjusted.begin();
    assert(load(adjusted).setpoint == DEFAULT_SETPOINT);
    adjusted.scheduleSaveKp(77.0);
    adjusted.scheduleSaveCorrectionFactor(1.25f);
    adjusted.resetToDefaults();
    assert(load(adjusted).kp == DEFAULT_KP);
    assert(load(adjusted).correctionFactor == DEFAULT_CORRECTION_FACTOR);
    flush(adjusted);

    EEPROMManager reset;
    reset.begin();
    assert(load(reset).kp == DEFAULT_KP);
    assert(load(reset).correctionFactor == DEFAULT_CORRECTION_FACTOR);
}

void interruptedWriteKeepsPreviousSlot() {
    EEPROM = TestEeprom{};
    EEPROMManager manager;
    manager.begin();
    manager.scheduleSaveSetpoint(120.0f);
    flush(manager);
    manager.scheduleSaveSetpoint(125.0f);
    EEPROM.failedWriteBytes = 20;
    flush(manager);

    EEPROMManager rebooted;
    rebooted.begin();
    assert(load(rebooted).setpoint == 120.0f);

    // A write that did not verify remains pending on the running instance.
    const unsigned int attempts = EEPROM.writes;
    manager.update();
    assert(EEPROM.writes == attempts);
    flush(manager);
    EEPROMManager recovered;
    recovered.begin();
    assert(load(recovered).setpoint == 125.0f);
}

} // namespace

int main() {
    legacyMigrationAndUnits();
    legacyZeroIsUnitIndependent();
    changeBackToDefaultAndResetPendingSettings();
    interruptedWriteKeepsPreviousSlot();
    std::cout << "EEPROM migration, defaults, interrupted write and retry passed\n";
}
