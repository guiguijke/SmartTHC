/**
 * SmartTHC - THC Controller
 *
 * Handles THC logic: voltage reading, PID, anti-dive, Z motor control
 */

#ifndef THC_CONTROLLER_H
#define THC_CONTROLLER_H

#include <Arduino.h>
#include <AccelStepper.h>
#include "Config.h"
#include "SpeedMonitor.h"

enum class AntiDiveEndReason : uint8_t {
    None,
    VoltageReturned,
    Disarmed,
};

// Anti-dive event for display and serial notification
struct AntiDiveEvent {
    bool active = false;
    uint32_t startTime = 0;
    bool justActivated = false;
    AntiDiveEndReason endReason = AntiDiveEndReason::None;
    uint32_t endTime = 0;
};

class THCController {
public:
    THCController();

    // Initialization
    void begin();

    // Main update (called at 1kHz)
    void update(uint32_t currentTime);
    void setSpeedMonitor(SpeedMonitor* monitor);
    void setWatchdogReady(bool ready) { watchdogReady = ready; }

    // Motor update (called as often as possible)
    void runMotor();

    // One fixed upward bench move. A null start result means accepted.
    const char* startZTest();
    void cancelZTest();
    bool isZTestActive() const { return zTestActive; }
    const char* takeZTestResult();

    // PID configuration
    void setSetpoint(float value);
    void setKp(double value);
    void setKi(double value);
    void setKd(double value);
    void setCorrectionFactor(float value);

    // Getters
    float getSetpoint() const { return (float)Setpoint; }
    double getKp() const { return Kp; }
    double getKi() const { return Ki; }
    double getKd() const { return Kd; }
    float getCorrectionFactor() const { return voltageCorrectionFactor; }
    float getFastVoltage() const { return fastVoltage; }
    float getSlowVoltage() const { return slowVoltage; }
    float getUncorrectedFast() const { return uncorrectedFast; }
    double getPidOutput() const { return Output; }

    // States
    bool isPlasmaActive() const { return plasmaPinLow; }
    bool isPlasmaStabilized() const { return plasmaStabilized; }
    bool isArcDetected() const { return arcDetected; }
    bool isTHCActive() const { return thcActive; }
    bool isWatchdogReady() const { return watchdogReady; }
    bool isZOwnershipReady() const { return zOwnership == ZOwnership::THC; }
    bool isAdcVoltageValid() const { return adcVoltageValid; }
    bool isSpikeHolding() const { return spikeHold != SpikeHold::Off; }
    bool isAntiDiveActive() const { return antiDiveActive; }
    bool isAntiDiveHolding() const { return antiDiveHolding; }
    bool isAntiDiveReturnRequired() const { return antiDiveReturnRequired; }
    bool isIdleForSettings() const {
        return !zTestActive && adcVoltageValid && !plasmaPinLow && !arcDetected && !antiDiveReturnRequired;
    }
    bool isSlowFilterConverged() const { return slowFilterConverged; }
    bool isEnableLow() const { return enablePinLow; }
    bool isTHCOff() const { return thcOff; }
    bool isThcOnReStabilized() const { return thcOnStabilized; }
    bool isCutMotionGateReady() const { return cutMotionGateReady; }

    // Anti-dive event for display
    AntiDiveEvent getAntiDiveEvent() const;
    void clearAntiDiveJustActivated();

    // Motor position
    long getMotorPosition() { return stepper.currentPosition(); }
    void setMotorPosition(long position) { stepper.setCurrentPosition(position); }

    // Z delta in mm relative to the cut-start height. The reference is
    // snapshotted once at the plasmaStabilized rising edge (arc stabilized =
    // cut start) and frozen for the whole cut, so the readout survives
    // cut-motion-gate flicker, anti-dive lifts, and THC_OFF toggles. It resets
    // between cuts (arc drops). Display-only.
    float getZDeltaMm() { return (float)(stepper.currentPosition() - zReferencePosition) / (float)STEPS_PER_MM_Z; }

    // Reset
    void reset();

private:
    // Motor
    AccelStepper stepper;

    // PID
    double Setpoint;
    double Input;
    double Output;
    double Kp;
    double Ki;
    double Kd;
    bool pidHasSample;
    uint32_t lastPidSampleTimeUs;
    double lastPidInput;
    double lastPidError;
    double pidIntegral;

    // Parameters
    float voltageCorrectionFactor;

    // Voltages
    float fastVoltage;
    float slowVoltage;
    float uncorrectedFast;

    // Fast filter state
    float lastFastInput;
    float fastAverageSamples[FAST_AVERAGE_SIZE];
    int fastAverageIdx;
    bool fastAverageReady;

    // Slow-filter rolling average (10-point @ 1 kHz → 100 Hz input to slow buffer)
    float slowAverageSamples[SLOW_AVERAGE_SIZE];
    int slowAverageIdx;
    float slowAverageSum;
    bool slowAverageReady;
    uint32_t lastSlowSampleTime;

    // Slow filter
    float slowSamples[N_SLOW];
    int slowIdx;
    float slowSum;
    bool slowInit;
    float slowLp;
    bool slowGateWasOn;   // previous (plasmaPinLow && arcDetected), for off->on detection

    // Plasma state
    bool plasmaPinLow;
    bool enablePinLow;
    bool arcDetected;
    bool thcOff;
    bool plasmaStabilized;
    bool plasmaTimingStarted;
    uint32_t plasmaActiveTime;

    // THC state
    bool thcActive;
    uint32_t thcActiveStartTime;
    bool antiDiveStartDelayPassed;
    long zReferencePosition;        // stepper.currentPosition() snapshot when plasma stabilizes
    SpeedMonitor* speedMonitor;
    bool watchdogReady;

    // Re-stabilization after THC_OFF -> THC_ON
    bool prevThcOff;                    // previous thcOff state
    bool thcOnStabilized;               // true when re-stab delay has elapsed
    uint32_t thcOnTransitionTime;        // transition timestamp

    // Cut-motion gate (last computed value, exposed for diagnostics)
    bool cutMotionGateReady;

    enum class ZOwnership : uint8_t { CNC, Settling, THC };
    ZOwnership zOwnership;
    uint32_t zRelayTransitionTimeUs;

    bool zTestActive = false;
    uint32_t zTestStartTime = 0;
    const char* zTestResult = nullptr;
    float rawVoltage = 0.0f;

    enum class SpikeHold : uint8_t { Off, Holding, Recovering };
    SpikeHold spikeHold = SpikeHold::Off;
    uint32_t spikeReturnTime = 0;

    // Anti-dive
    bool antiDiveActive;
    bool antiDiveHolding;
    bool antiDiveReturnRequired;
    bool antiDivePending;               // drop detected, awaiting confirmation
    uint32_t antiDivePendingStartTime;
    uint32_t antiDiveStartTime;
    float antiDiveRawReturnLimit;
    enum class AntiDiveRecovery : uint8_t { None, VoltageReturned, ArcEnded };
    AntiDiveRecovery antiDiveRecovery;
    uint32_t antiDiveRecoveryStartTime;
    bool justAntiDiveActivated;
    AntiDiveEndReason antiDiveEndReason;
    uint32_t antiDiveEndTime;

    // Slow-filter convergence gate (prevents false anti-dive at cut start)
    bool slowFilterConverged;
    int  slowFilterSamplesSinceReseed;

    // Warm-up
    bool adcWarmedUp;
    uint32_t adcStartTime;
    bool adcVoltageValid;

    // Internal methods
    void readAndFilterVoltage();
    void updateSlowFilter(uint32_t currentTime);
    void updateSpikeHold(uint32_t currentTime, bool voltageHigh);
    void updateAntiDive(uint32_t currentTime);
    void updateAntiDiveRecovery(uint32_t currentTime);
    void finishAntiDive(uint32_t currentTime, AntiDiveEndReason reason);
    void updatePlasmaState(uint32_t currentTime);
    void updateTHCState(uint32_t currentTime);
    void updateRelays();
    const char* zTestInterlock() const;
    void finishZTest(const char* result);
    void stopMotor();
    void normalTHCControl(uint32_t sampleTimeUs);
    void resetPid();
    void reseedSlowFilter(float avgRaw);
};

#endif // THC_CONTROLLER_H
