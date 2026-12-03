/**
 * SmartTHC - EEPROM Manager
 *
 * Manages parameter save/load to EEPROM
 */

#include "EEPROMManager.h"

#include <stddef.h>

namespace {

// The Uno R4 EEPROM emulation erases and rewrites a whole data-flash block.
// Keep both copies in separate physical blocks and leave the legacy block intact.
constexpr int SLOT_ADDRESSES[] = {FLASH_BLOCK_SIZE, 2 * FLASH_BLOCK_SIZE};
constexpr uint32_t RECORD_MAGIC = 0x54484301u;
#if USE_IMPERIAL
constexpr float MILLIMETRES_PER_SPEED_UNIT = MM_PER_INCH;
#else
constexpr float MILLIMETRES_PER_SPEED_UNIT = 1.0f;
#endif

struct SettingsRecord {
    uint32_t magic;
    uint32_t generation;
    float setpoint;
    float correctionFactor;
    float cutSpeedMm;
    float thresholdRatio;
    double kp;
    double ki;
    double kd;
    uint32_t reserved;
    uint32_t crc;
};

static_assert(sizeof(SettingsRecord) <= FLASH_BLOCK_SIZE, "Settings record crosses an erase block");
static_assert(SLOT_ADDRESSES[1] + sizeof(SettingsRecord) <= FLASH_TOTAL_SIZE, "EEPROM is too small");
static_assert(EEPROM_INITIALIZED_FLAG < SLOT_ADDRESSES[0], "Settings overlap the legacy EEPROM layout");

uint32_t recordCrc(const SettingsRecord& record) {
    const auto* bytes = reinterpret_cast<const uint8_t*>(&record);
    uint32_t crc = 0xffffffffu;
    for (size_t i = 0; i < offsetof(SettingsRecord, crc); ++i) {
        crc ^= bytes[i];
        for (int bit = 0; bit < 8; ++bit) {
            const uint32_t mask = 0u - (crc & 1u);
            crc = (crc >> 1) ^ (0xedb88320u & mask);
        }
    }
    return ~crc;
}

bool readSlot(int slot, SettingsRecord& record) {
    EEPROM.get(SLOT_ADDRESSES[slot], record);
    return record.magic == RECORD_MAGIC && record.crc == recordCrc(record);
}

float toMillimetres(float speed) {
    return speed * MILLIMETRES_PER_SPEED_UNIT;
}

float fromMillimetres(float speed) {
    const float converted = speed / MILLIMETRES_PER_SPEED_UNIT;
    return constrain(converted, 0.0f, MAX_CUT_SPEED);
}

THCParameters validated(THCParameters params) {
    if (!EEPROMManager::validateSetpoint(params.setpoint)) params.setpoint = DEFAULT_SETPOINT;
    if (!EEPROMManager::validateCorrectionFactor(params.correctionFactor)) params.correctionFactor = DEFAULT_CORRECTION_FACTOR;
    if (!EEPROMManager::validateCutSpeed(params.cutSpeed)) params.cutSpeed = DEFAULT_CUT_SPEED;
    if (!EEPROMManager::validateThresholdRatio(params.thresholdRatio)) params.thresholdRatio = DEFAULT_THRESHOLD_RATIO;
    if (!EEPROMManager::validateKp(params.kp)) params.kp = DEFAULT_KP;
    if (!EEPROMManager::validateKi(params.ki)) params.ki = DEFAULT_KI;
    if (!EEPROMManager::validateKd(params.kd)) params.kd = DEFAULT_KD;
    return params;
}

} // namespace

EEPROMManager::EEPROMManager()
    : pendingCutSpeedMm(toMillimetres(DEFAULT_CUT_SPEED))
    , dirty(false)
    , generation(0)
    , currentSlot(-1)
    , lastWriteAttempt(0)
{
}

void EEPROMManager::begin() {
    SettingsRecord first{};
    SettingsRecord second{};
    const bool firstValid = readSlot(0, first);
    const bool secondValid = readSlot(1, second);
    lastWriteAttempt = millis();

    if (firstValid || secondValid) {
        // The generation increments by one per write. Compare modulo 2^32.
        const bool secondNewer = second.generation != first.generation &&
                                 second.generation - first.generation < 0x80000000u;
        currentSlot = secondValid && (!firstValid || secondNewer) ? 1 : 0;
        const SettingsRecord& record = currentSlot == 0 ? first : second;
        generation = record.generation;

        pending.setpoint = record.setpoint;
        pending.correctionFactor = record.correctionFactor;
        const bool validSpeed = isfinite(record.cutSpeedMm) && record.cutSpeedMm >= 0.0f;
        pending.cutSpeed = validSpeed ? fromMillimetres(record.cutSpeedMm) : DEFAULT_CUT_SPEED;
        pending.thresholdRatio = record.thresholdRatio;
        pending.kp = record.kp;
        pending.ki = record.ki;
        pending.kd = record.kd;
        pending = validated(pending);
        // Keep the canonical speed when the current build has a lower limit.
        pendingCutSpeedMm = validSpeed ? record.cutSpeedMm : toMillimetres(DEFAULT_CUT_SPEED);
        return;
    }

    if (EEPROM.read(EEPROM_INITIALIZED_FLAG) == EEPROM_INIT_FLAG_VALUE) {
        EEPROM.get(EEPROM_SETPOINT_ADDR, pending.setpoint);
        EEPROM.get(EEPROM_CORRECTION_FACTOR_ADDR, pending.correctionFactor);
        EEPROM.get(EEPROM_THRESHOLD_RATIO_ADDR, pending.thresholdRatio);
        EEPROM.get(EEPROM_KP_ADDR, pending.kp);
        EEPROM.get(EEPROM_KI_ADDR, pending.ki);
        EEPROM.get(EEPROM_KD_ADDR, pending.kd);
        float legacyCutSpeed;
        EEPROM.get(EEPROM_CUT_SPEED_ADDR, legacyCutSpeed);
        // Zero converts identically in both units. Any other legacy speed
        // has no unit marker, so use the build's default.
        if (legacyCutSpeed == 0.0f) {
            pending.cutSpeed = 0.0f;
            pendingCutSpeedMm = 0.0f;
        }
        pending = validated(pending);
    }
    dirty = true;
}

void EEPROMManager::loadParameters(THCParameters& params) const {
    params = pending;
}

void EEPROMManager::saveParameters(const THCParameters& params) {
    pending = validated(params);
    pendingCutSpeedMm = toMillimetres(pending.cutSpeed);
    dirty = true;
}

void EEPROMManager::scheduleSaveSetpoint(float value) {
    if (validateSetpoint(value) && value != pending.setpoint) {
        pending.setpoint = value;
        dirty = true;
    }
}

void EEPROMManager::scheduleSaveCorrectionFactor(float value) {
    if (validateCorrectionFactor(value) && value != pending.correctionFactor) {
        pending.correctionFactor = value;
        dirty = true;
    }
}

void EEPROMManager::scheduleSaveCutSpeed(float value) {
    if (validateCutSpeed(value) && value != pending.cutSpeed) {
        pending.cutSpeed = value;
        pendingCutSpeedMm = toMillimetres(value);
        dirty = true;
    }
}

void EEPROMManager::scheduleSaveThresholdRatio(float value) {
    if (validateThresholdRatio(value) && value != pending.thresholdRatio) {
        pending.thresholdRatio = value;
        dirty = true;
    }
}

void EEPROMManager::scheduleSaveKp(double value) {
    if (validateKp(value) && value != pending.kp) {
        pending.kp = value;
        dirty = true;
    }
}

void EEPROMManager::scheduleSaveKi(double value) {
    if (validateKi(value) && value != pending.ki) {
        pending.ki = value;
        dirty = true;
    }
}

void EEPROMManager::scheduleSaveKd(double value) {
    if (validateKd(value) && value != pending.kd) {
        pending.kd = value;
        dirty = true;
    }
}

void EEPROMManager::update() {
    const unsigned long now = millis();
    if (!dirty || now - lastWriteAttempt < EEPROM_WRITE_INTERVAL) {
        return;
    }
    lastWriteAttempt = now;

    const int nextSlot = currentSlot == 0 ? 1 : 0;
    SettingsRecord record{
        RECORD_MAGIC, generation + 1u, pending.setpoint, pending.correctionFactor,
        pendingCutSpeedMm, pending.thresholdRatio, pending.kp, pending.ki, pending.kd, 0, 0
    };
    record.crc = recordCrc(record);
    EEPROM.put(SLOT_ADDRESSES[nextSlot], record);

    SettingsRecord written{};
    if (readSlot(nextSlot, written) && written.generation == record.generation &&
        written.crc == record.crc) {
        currentSlot = nextSlot;
        generation = record.generation;
        dirty = false;
    }
}

void EEPROMManager::resetToDefaults() {
    saveParameters(THCParameters{});
}

bool EEPROMManager::validateSetpoint(float value) {
    return value >= SETPOINT_MIN && value <= SETPOINT_MAX;
}

bool EEPROMManager::validateCorrectionFactor(float value) {
    return value >= CORRECTION_FACTOR_MIN && value <= CORRECTION_FACTOR_MAX;
}

bool EEPROMManager::validateCutSpeed(float value) {
    return value >= 0 && value <= MAX_CUT_SPEED;
}

bool EEPROMManager::validateThresholdRatio(float value) {
    return value >= THRESHOLD_RATIO_MIN && value <= THRESHOLD_RATIO_MAX;
}

bool EEPROMManager::validateKp(double value) {
    return value >= 0.0 && value <= KP_MAX;
}

bool EEPROMManager::validateKi(double value) {
    return value >= 0.0 && value <= KI_MAX;
}

bool EEPROMManager::validateKd(double value) {
    return value >= 0.0 && value <= KD_MAX;
}
