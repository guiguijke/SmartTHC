/**
 * SmartTHC - THC Controller
 *
 * THC logic implementation
 */

#include "THCController.h"
#include <limits.h>
#include <stdlib.h>  // qsort for trimmed average

// qsort comparator for float array
static int compareFloat(const void* a, const void* b) {
    float fa = *(const float*)a;
    float fb = *(const float*)b;
    if (fa < fb) return -1;
    if (fa > fb) return 1;
    return 0;
}

THCController::THCController()
    : stepper(AccelStepper::DRIVER, STEP_PIN, DIR_PIN)
    , Setpoint(DEFAULT_SETPOINT)
    , Input(0)
    , Output(0)
    , Kp(DEFAULT_KP)
    , Ki(DEFAULT_KI)
    , Kd(DEFAULT_KD)
    , pidHasSample(false)
    , lastPidSampleTimeUs(0)
    , lastPidInput(0.0)
    , lastPidError(0.0)
    , pidIntegral(0.0)
    , voltageCorrectionFactor(DEFAULT_CORRECTION_FACTOR)
    , fastVoltage(0.0f)
    , slowVoltage(0.0f)
    , uncorrectedFast(0.0f)
    , lastFastInput(0.0f)
    , fastAverageIdx(0)
    , fastAverageReady(false)
    , slowAverageIdx(0)
    , slowAverageSum(0.0f)
    , slowAverageReady(false)
    , lastSlowSampleTime(0)
    , slowIdx(0)
    , slowSum(0.0f)
    , slowInit(false)
    , slowLp(0.0f)
    , slowGateWasOn(false)
    , plasmaPinLow(false)
    , enablePinLow(false)
    , arcDetected(false)
    , thcOff(false)
    , plasmaStabilized(false)
    , plasmaTimingStarted(false)
    , plasmaActiveTime(0)
    , thcActive(false)
    , thcActiveStartTime(0)
    , antiDiveStartDelayPassed(false)
    , zReferencePosition(0)
    , speedMonitor(nullptr)
    , watchdogReady(false)
    , prevThcOff(false)
    , thcOnStabilized(true)
    , thcOnTransitionTime(0)
    , cutMotionGateReady(false)
    , zOwnership(ZOwnership::CNC)
    , zRelayTransitionTimeUs(0)
    , antiDiveActive(false)
    , antiDiveHolding(false)
    , antiDiveReturnRequired(false)
    , antiDivePending(false)
    , antiDivePendingStartTime(0)
    , antiDiveStartTime(0)
    , antiDiveRawReturnLimit(0.0f)
    , antiDiveRecovery(AntiDiveRecovery::None)
    , antiDiveRecoveryStartTime(0)
    , justAntiDiveActivated(false)
    , antiDiveEndReason(AntiDiveEndReason::None)
    , antiDiveEndTime(0)
    , slowFilterConverged(false)
    , slowFilterSamplesSinceReseed(0)
    , adcWarmedUp(false)
    , adcStartTime(0)
    , adcVoltageValid(false)
{
    // Initialize slowSamples array
    for (int i = 0; i < N_SLOW; i++) {
        slowSamples[i] = 0.0f;
    }

    // Initialize fast-filter rolling average
    for (int i = 0; i < FAST_AVERAGE_SIZE; i++) {
        fastAverageSamples[i] = 0.0f;
    }

    // Initialize slow-filter rolling average
    for (int i = 0; i < SLOW_AVERAGE_SIZE; i++) {
        slowAverageSamples[i] = 0.0f;
    }
}

void THCController::begin() {
    // Configure pins
#if ARC_OK_PIN
    pinMode(PLASMA_PIN, INPUT);
#endif
    pinMode(ENABLE_PIN, INPUT_PULLUP);
    pinMode(THC_OFF_PIN, INPUT);
    pinMode(SWITCH1, OUTPUT);
    pinMode(SWITCH2, OUTPUT);
    pinMode(PLASMA_VOLTAGE, INPUT);

    // Initial switch state
    digitalWrite(SWITCH1, HIGH);
    digitalWrite(SWITCH2, HIGH);

    // Configure motor — Z_DIR_INVERT flips the DIR output at the pin level so
    // both the PID (runSpeed) and the anti-dive lift (moveTo) agree on which
    // physical direction is "up". The firmware semantics always treat positive
    // = up; this flag is the single boundary where wiring polarity is
    // reconciled.
    stepper.setPinsInverted(Z_DIR_INVERT, false, false);
    stepper.setMaxSpeed(STEPPER_MAX_SPEED);
    stepper.setAcceleration(STEPPER_ACCELERATION);

    // ADC resolution
    analogReadResolution(VOLTAGE_ADC_BITS);

    // Start ADC warm-up
    adcStartTime = millis();
    zRelayTransitionTimeUs = micros();
}

void THCController::update(uint32_t currentTime) {
    // ADC warm-up
    if (!adcWarmedUp) {
        if (currentTime - adcStartTime >= 1000) {
            adcWarmedUp = true;
        }
    }

    const uint32_t sampleTimeUs = micros();
    readAndFilterVoltage();
    updatePlasmaState(currentTime);
    updateSlowFilter(currentTime);
    updateTHCState(currentTime);
    if (zTestActive) {
        // Check a fresh ADC sample before taking the relays. Keep both
        // cutting modes out of the stepper until the test has released Z.
        if (const char* fault = zTestInterlock()) {
            finishZTest(fault);
        } else {
            updateRelays();
        }
        return;
    }
    updateRelays();
    updateAntiDive(currentTime);

    if (isZOwnershipReady() && !antiDiveActive && !isSpikeHolding()) {
        normalTHCControl(sampleTimeUs);
    }
}

void THCController::runMotor() {
    if (zTestActive) {
        if (const char* fault = zTestInterlock()) {
            finishZTest(fault);
        } else if (isZOwnershipReady() && !stepper.run()) {
            finishZTest("DONE");
        }
        return;
    }
    if (!watchdogReady || !thcActive || !isZOwnershipReady()) {
        return;
    }
    // The motor is driven by two different AccelStepper modes depending on
    // state, and they MUST NOT both pump steps at the same time:
    //
    //   - During normal cutting, normalTHCControl() sets the PID-commanded
    //     speed via setSpeed() at 1 kHz and runSpeed() is pumped here on
    //     every loop iteration. This matters: runSpeed() issues at most one
    //     step per call and does not catch up missed intervals, so calling
    //     it only from the 1 kHz PID tick would cap the correction authority
    //     at 1000 steps/s regardless of the commanded speed (up to ±2500).
    //   - During anti-dive, we instead command a position move via moveTo()
    //     and need run() pumped as fast as possible so the acceleration
    //     profile resolves smoothly within the dive window.
    //
    // run() and runSpeed() share the stepper's internal _speed state; calling
    // run() during normal cutting would fight runSpeed() and produce step
    // glitching. antiDiveActive takes precedence over thcActive here, which
    // keeps the two regimes clean.
    if (antiDiveActive) {
        if (!antiDiveHolding) {
            stepper.run();
        }
    } else if (!isSpikeHolding()) {
        stepper.runSpeed();
    }
}

const char* THCController::zTestInterlock() const {
    if (!watchdogReady) {
        return zTestActive ? "ABORTED WDT" : "WDT";
    }
    if (!adcWarmedUp || !adcVoltageValid) {
        return zTestActive ? "ABORTED ADC" : "ADC";
    }
    if (plasmaPinLow || arcDetected || rawVoltage * voltageCorrectionFactor > ARC_THRESHOLD
#if ARC_OK_PIN
        || digitalRead(PLASMA_PIN) == LOW
#endif
    ) {
        return zTestActive ? "ABORTED ARC" : "ARC";
    }
    if (thcActive || antiDiveActive || antiDiveReturnRequired || isSpikeHolding()) {
        return zTestActive ? "ABORTED BUSY" : "BUSY";
    }
    if (!enablePinLow || digitalRead(ENABLE_PIN) != LOW) {
        return zTestActive ? "ABORTED ENABLE" : "ENABLE";
    }
    if (!thcOnStabilized || digitalRead(THC_OFF_PIN) != HIGH) {
        return zTestActive ? "ABORTED THC_OFF" : "THC_OFF";
    }
    if (!speedMonitor || speedMonitor->hasRecentStepEdge()) {
        return zTestActive ? "ABORTED XY_MOTION" : "XY_MOTION";
    }
    if (zTestActive && uint32_t(millis() - zTestStartTime) >= Z_TEST_TIMEOUT_MS) {
        return "ABORTED TIMEOUT";
    }
    return nullptr;
}

const char* THCController::startZTest() {
    if (zTestActive || zTestResult || zOwnership != ZOwnership::CNC) {
        return "BUSY";
    }
    if (const char* fault = zTestInterlock()) {
        return fault;
    }
    if (stepper.currentPosition() > LONG_MAX - Z_TEST_STEPS) {
        return "POSITION";
    }
    stopMotor();
    stepper.setMaxSpeed(Z_TEST_SPEED);
    stepper.setAcceleration(Z_TEST_ACCEL);
    stepper.moveTo(stepper.currentPosition() + Z_TEST_STEPS);
    zTestStartTime = millis();
    zTestActive = true;
    return nullptr;
}

void THCController::finishZTest(const char* result) {
    stopMotor();
    stepper.setMaxSpeed(STEPPER_MAX_SPEED);
    stepper.setAcceleration(STEPPER_ACCELERATION);
    zTestActive = false;
    updateRelays();
    zTestResult = result;
}

void THCController::cancelZTest() {
    if (zTestActive) {
        finishZTest("ABORTED STOP");
    }
}

const char* THCController::takeZTestResult() {
    const char* result = zTestResult;
    zTestResult = nullptr;
    return result;
}

void THCController::setSpeedMonitor(SpeedMonitor* monitor) {
    speedMonitor = monitor;
}

void THCController::reseedSlowFilter(float avgRaw) {
    for (int i = 0; i < N_SLOW; i++) {
        slowSamples[i] = avgRaw;
    }
    slowSum = avgRaw * N_SLOW;
    slowLp = avgRaw;
    slowVoltage = slowLp * voltageCorrectionFactor;
    slowIdx = 0;
    slowInit = true;
}

void THCController::readAndFilterVoltage() {
    // Raw ADC reading — one sample per PID tick (1 kHz)
    const int reading = analogRead(PLASMA_VOLTAGE);
    if (reading < 0 || reading >= VOLTAGE_ADC_MAX) {
        // Check the raw rail before trimming outliers. Require a fresh window
        // before any gate can use the voltage again.
        adcVoltageValid = false;
        fastAverageIdx = 0;
        fastAverageReady = false;
        lastFastInput = 0.0f;
        uncorrectedFast = 0.0f;
        fastVoltage = 0.0f;
        Input = 0.0;
        arcDetected = false;
        slowAverageIdx = 0;
        slowAverageSum = 0.0f;
        slowAverageReady = false;
        for (float& sample : slowAverageSamples) {
            sample = 0.0f;
        }
        return;
    }
    const float raw = (reading / static_cast<float>(VOLTAGE_ADC_MAX)) *
                      5.0f * DEFAULT_VOLTAGEDIVIDER;
    rawVoltage = raw;

    // === FAST filter trimmed rolling average + EMA (PID input) ===
    // Maintain a rolling window of raw ADC values. Once full, reject the
    // FAST_AVERAGE_TRIM smallest and largest samples (outliers) and average
    // the rest. This is far more robust to impulse noise than a plain mean.
    fastAverageSamples[fastAverageIdx] = raw;
    fastAverageIdx = (fastAverageIdx + 1) % FAST_AVERAGE_SIZE;

    if (fastAverageIdx == 0) {
        fastAverageReady = true;
        adcVoltageValid = true;
    }

    float fastRaw = raw;
    if (fastAverageReady) {
        float sorted[FAST_AVERAGE_SIZE];
        for (int i = 0; i < FAST_AVERAGE_SIZE; i++) {
            sorted[i] = fastAverageSamples[i];
        }
        qsort(sorted, FAST_AVERAGE_SIZE, sizeof(float), compareFloat);

        float sum = 0.0f;
        for (int i = FAST_AVERAGE_TRIM; i < FAST_AVERAGE_SIZE - FAST_AVERAGE_TRIM; i++) {
            sum += sorted[i];
        }
        fastRaw = sum / (FAST_AVERAGE_SIZE - 2 * FAST_AVERAGE_TRIM);
    }

    uncorrectedFast = INPUT_ALPHA * fastRaw + (1.0f - INPUT_ALPHA) * lastFastInput;
    lastFastInput = uncorrectedFast;
    fastVoltage = uncorrectedFast * voltageCorrectionFactor;
    Input = fastVoltage;

    // Arc detection from the fast voltage.
    arcDetected = adcVoltageValid && fastVoltage > ARC_THRESHOLD;

    // === SLOW filter rolling average ===
    // The slow filter needs a stable 100 Hz input (10 ms period). Maintain
    // a 10-point rolling average of the raw ADC values; every 10 ms feed the
    // average into the 200-sample slow buffer, preserving the original ~2 s
    // anti-dive reference window.
    slowAverageSum -= slowAverageSamples[slowAverageIdx];
    slowAverageSamples[slowAverageIdx] = raw;
    slowAverageSum += raw;
    slowAverageIdx = (slowAverageIdx + 1) % SLOW_AVERAGE_SIZE;

    if (slowAverageIdx == 0) {
        slowAverageReady = true;
    }
}

void THCController::updateSlowFilter(uint32_t currentTime) {
    if (!plasmaPinLow || !arcDetected) {
        slowGateWasOn = false;
        return;
    }
    // Keep the pre-void reference through the lift and any timeout hold.
    // Finish initial convergence even if a spike arrives during startup.
    const bool freezeReference = antiDiveReturnRequired || (isSpikeHolding() && slowFilterConverged);
    if (slowAverageReady && !freezeReference &&
        currentTime - lastSlowSampleTime >= SLOW_SAMPLE_INTERVAL_MS) {

        float avgRaw = slowAverageSum / SLOW_AVERAGE_SIZE;

        if (!slowInit || !slowGateWasOn) {
            reseedSlowFilter(avgRaw);
            slowFilterSamplesSinceReseed = 0;
            slowFilterConverged = false;
        } else {
            slowSum -= slowSamples[slowIdx];
            slowSamples[slowIdx] = avgRaw;
            slowSum += avgRaw;
            slowIdx = (slowIdx + 1) % N_SLOW;

            if (!slowFilterConverged) {
                slowFilterSamplesSinceReseed++;
                if (slowFilterSamplesSinceReseed >= SLOW_FILTER_CONVERGE_SAMPLES) {
                    slowFilterConverged = true;
                }
            }
        }

        float slowRawAvg = slowSum / N_SLOW;
        slowLp = ALPHA_SLOW * slowRawAvg + (1.0f - ALPHA_SLOW) * slowLp;
        slowVoltage = slowLp * voltageCorrectionFactor;

        lastSlowSampleTime = currentTime;
        slowGateWasOn = true;
    }
}

void THCController::updateSpikeHold(uint32_t currentTime, bool voltageHigh) {
    // Stop at the current step, even while the lift is still inhibited.
    // A rise below the target still needs normal upward PID correction.
    if (voltageHigh && fastVoltage > Setpoint) {
        if (!isSpikeHolding()) {
            stopMotor();
            resetPid();
        }
        spikeHold = SpikeHold::Holding;
    } else if (spikeHold == SpikeHold::Holding) {
        spikeHold = SpikeHold::Recovering;
        spikeReturnTime = currentTime;
    } else if (spikeHold == SpikeHold::Recovering &&
               currentTime - spikeReturnTime >= SPIKE_HOLD_RETURN_MS) {
        spikeHold = SpikeHold::Off;
    }
}

void THCController::updateAntiDive(uint32_t currentTime) {
    if (!thcActive || !isZOwnershipReady()) {
        spikeHold = SpikeHold::Off;
        antiDivePending = false;
        if (antiDiveActive) {
            finishAntiDive(currentTime, AntiDiveEndReason::Disarmed);
        }
    }

    updateAntiDiveRecovery(currentTime);
    if (!thcActive || !isZOwnershipReady()) {
        return;
    }

    if (antiDiveActive) {
        if (!antiDiveHolding && currentTime - antiDiveStartTime >= MAX_ANTI_DIVE_DURATION) {
            stopMotor();
            antiDiveHolding = true;
        }
        return;
    }
    if (antiDiveReturnRequired) {
        // A temporary gate loss returns the relays to the CNC. Reopening the
        // gate over the same void restores the hold without another lift.
        antiDiveActive = true;
        antiDiveHolding = true;
        return;
    }

    const float dropThreshold = max(ANTI_DIVE_THRESHOLD_MIN,
                                    static_cast<float>(Setpoint) * ANTI_DIVE_THRESHOLD_RATIO);
    const bool voltageHigh = fastVoltage > slowVoltage + dropThreshold;
    updateSpikeHold(currentTime, voltageHigh);
    if (currentTime - thcActiveStartTime >= ANTI_DIVE_IGNORE_AFTER_START_MS) {
        antiDiveStartDelayPassed = true;
    }
    if (!adcWarmedUp || !slowFilterConverged || !antiDiveStartDelayPassed ||
        !voltageHigh) {
        antiDivePending = false;
        return;
    }

    if (!antiDivePending) {
        antiDivePending = true;
        antiDivePendingStartTime = currentTime;
        return;
    }
    if (currentTime - antiDivePendingStartTime < ANTI_DIVE_CONFIRM_MS) {
        return;
    }

    spikeHold = SpikeHold::Off;
    antiDiveActive = true;
    antiDiveReturnRequired = true;
    justAntiDiveActivated = true;
    antiDivePending = false;
    antiDiveStartTime = currentTime;
    antiDiveEndReason = AntiDiveEndReason::None;
    antiDiveEndTime = 0;
    antiDiveRawReturnLimit = slowLp + RETURN_THRESHOLD / voltageCorrectionFactor;

    // Discard the previous velocity and acceleration history before creating
    // the retract target. The lift must begin in the positive direction.
    resetPid();
    stopMotor();
    stepper.setMaxSpeed(ANTI_DIVE_LIFT_SPEED);
    stepper.setAcceleration(ANTI_DIVE_LIFT_ACCEL);
    stepper.moveTo(stepper.currentPosition() + ANTI_DIVE_LIFT_STEPS);
}

void THCController::updateAntiDiveRecovery(uint32_t currentTime) {
    if (!antiDiveReturnRequired) {
        return;
    }

#if ARC_OK_PIN
    const bool arcEnded = !plasmaPinLow;
#else
    // In voltage-only mode a saturated or unverified reading cannot prove
    // that a cut has ended. Require a sustained reading below arc detection.
    const bool arcEnded = adcVoltageValid && !arcDetected;
#endif
    AntiDiveRecovery recovery = AntiDiveRecovery::None;
    if (arcEnded) {
        recovery = AntiDiveRecovery::ArcEnded;
    } else if (plasmaPinLow && arcDetected && uncorrectedFast <= antiDiveRawReturnLimit) {
        recovery = AntiDiveRecovery::VoltageReturned;
    }

    if (recovery != antiDiveRecovery) {
        antiDiveRecovery = recovery;
        antiDiveRecoveryStartTime = currentTime;
    }
    if (recovery == AntiDiveRecovery::None) {
        return;
    }
    const uint32_t confirmDelay = recovery == AntiDiveRecovery::ArcEnded ?
                                  ANTI_DIVE_ARC_OFF_CONFIRM_MS : ANTI_DIVE_RETURN_CONFIRM_MS;
    if (currentTime - antiDiveRecoveryStartTime < confirmDelay) {
        return;
    }

    antiDiveReturnRequired = false;
    antiDiveRecovery = AntiDiveRecovery::None;
    if (antiDiveActive) {
        finishAntiDive(currentTime, AntiDiveEndReason::VoltageReturned);
    } else if (recovery == AntiDiveRecovery::VoltageReturned) {
        reseedSlowFilter(uncorrectedFast);
    }
}

void THCController::finishAntiDive(uint32_t currentTime, AntiDiveEndReason reason) {
    antiDiveActive = false;
    antiDiveHolding = false;
    justAntiDiveActivated = false;
    antiDiveEndReason = reason;
    antiDiveEndTime = currentTime;

    stopMotor();
    stepper.setMaxSpeed(STEPPER_MAX_SPEED);
    stepper.setAcceleration(STEPPER_ACCELERATION);
    resetPid();

    if (reason == AntiDiveEndReason::VoltageReturned) {
        reseedSlowFilter(uncorrectedFast);
    }
    slowFilterSamplesSinceReseed = 0;
    slowFilterConverged = false;
}

void THCController::updatePlasmaState(uint32_t currentTime) {
    // Read inputs
#if ARC_OK_PIN
    plasmaPinLow = (digitalRead(PLASMA_PIN) == LOW);
#else
    plasmaPinLow = adcVoltageValid && fastVoltage > ARC_OK_FALLBACK_VOLTAGE;
#endif
    enablePinLow = (digitalRead(ENABLE_PIN) == LOW);
    thcOff = (digitalRead(THC_OFF_PIN) == HIGH);

    // Stabilization handling
    const bool plasmaReady = plasmaPinLow && adcVoltageValid;
    if (plasmaReady && !plasmaStabilized) {
        if (!plasmaTimingStarted) {
            plasmaTimingStarted = true;
            plasmaActiveTime = currentTime;
        }
        if (currentTime - plasmaActiveTime >= STABILIZATION_DELAY) {
            plasmaStabilized = true;
            // Anchor the LCD Z reference before motion gating can flicker at
            // corners. Start the slow reference with the stabilized voltage.
            zReferencePosition = stepper.currentPosition();
            if (slowAverageReady && !antiDiveReturnRequired) {
                reseedSlowFilter(uncorrectedFast);
                slowFilterSamplesSinceReseed = 0;
                slowFilterConverged = false;
            }
        }
    } else if (!plasmaReady) {
        plasmaTimingStarted = false;
        plasmaStabilized = false;
        slowFilterConverged = false;
        slowFilterSamplesSinceReseed = 0;
    }
}

void THCController::updateTHCState(uint32_t currentTime) {
    // Detect THC_OFF -> THC_ON transition (thcOff goes from false to true)
    if (thcOff && !prevThcOff) {
        // THC just re-enabled: enforce re-stabilization delay
        thcOnStabilized = false;
        thcOnTransitionTime = currentTime;
    }
    if (!thcOff) {
        thcOnStabilized = false;
    }
    // Check if re-stabilization delay has elapsed
    if (!thcOnStabilized && thcOff &&
        (currentTime - thcOnTransitionTime >= THC_ON_RESTAB_DELAY)) {
        thcOnStabilized = true;
    }
    prevThcOff = thcOff;

    cutMotionGateReady = speedMonitor != nullptr && speedMonitor->isCutMotionReady(currentTime);

    // Determine new THC state (thcOnStabilized prevents immediate activation)
    const bool thcActiveNew = !zTestActive && watchdogReady && adcVoltageValid && thcOff && thcOnStabilized &&
                              enablePinLow && plasmaPinLow && plasmaStabilized && arcDetected &&
                              cutMotionGateReady;

    // PID start/stop handling
    if (thcActiveNew != thcActive) {
        resetPid();
        if (thcActiveNew) {
            thcActiveStartTime = currentTime;
            antiDiveStartDelayPassed = false;
        }
    }

    thcActive = thcActiveNew;
}

void THCController::updateRelays() {
    if (!thcActive && !zTestActive) {
        if (zOwnership != ZOwnership::CNC) {
            stopMotor();
            digitalWrite(SWITCH1, HIGH);
            digitalWrite(SWITCH2, HIGH);
            zOwnership = ZOwnership::CNC;
            zRelayTransitionTimeUs = micros();
        }
        return;
    }

    // Allow contacts to settle after either transition before accepting a
    // new request or emitting a step through the THC path.
    if (zOwnership == ZOwnership::THC) {
        return;
    }
    const uint32_t nowUs = micros();
    if (nowUs - zRelayTransitionTimeUs < Z_RELAY_SETTLE_MS * 1000u) {
        return;
    }
    if (zOwnership == ZOwnership::CNC) {
        digitalWrite(SWITCH1, LOW);
        digitalWrite(SWITCH2, LOW);
        zOwnership = ZOwnership::Settling;
        zRelayTransitionTimeUs = micros();
    } else if (zOwnership == ZOwnership::Settling) {
        zOwnership = ZOwnership::THC;
    }
}

void THCController::stopMotor() {
    stepper.setCurrentPosition(stepper.currentPosition());
}

void THCController::normalTHCControl(uint32_t sampleTimeUs) {
    const double error = Setpoint - Input;
    const uint32_t elapsedUs = sampleTimeUs - lastPidSampleTimeUs;
    if (pidHasSample && elapsedUs == 0) {
        return;
    }

    double derivative = 0.0;
    if (pidHasSample && elapsedUs <= PID_MAX_SAMPLE_GAP_US) {
        const double seconds = elapsedUs / 1000000.0;
        derivative = -Kd * (Input - lastPidInput) / seconds;
        pidIntegral += Ki * ((error + lastPidError) / 2.0) * seconds;
    } else {
        pidIntegral = 0.0;
    }
    pidHasSample = true;
    lastPidSampleTimeUs = sampleTimeUs;
    lastPidInput = Input;
    lastPidError = error;

    const double proportionalAndDerivative = Kp * error + derivative;
    const double integralMin = constrain(PID_OUTPUT_MIN - proportionalAndDerivative, PID_OUTPUT_MIN, 0.0);
    const double integralMax = constrain(PID_OUTPUT_MAX - proportionalAndDerivative, 0.0, PID_OUTPUT_MAX);
    pidIntegral = Ki == 0.0 ? 0.0 : constrain(pidIntegral, PID_WINDUP_MIN, PID_WINDUP_MAX);
    pidIntegral = constrain(pidIntegral, integralMin, integralMax);
    Output = abs(error) > STEPPER_DEADZONE ?
             constrain(proportionalAndDerivative + pidIntegral, PID_OUTPUT_MIN, PID_OUTPUT_MAX) : 0.0;
    stepper.setSpeed(Output);
}

void THCController::resetPid() {
    pidHasSample = false;
    pidIntegral = 0.0;
    Output = 0.0;
}

void THCController::setSetpoint(float value) {
    if (value >= SETPOINT_MIN && value <= SETPOINT_MAX) {
        Setpoint = value;
    }
}

void THCController::setKp(double value) {
    if (value >= 0 && value <= KP_MAX) {
        Kp = value;
    }
}

void THCController::setKi(double value) {
    if (value >= 0 && value <= KI_MAX) {
        Ki = value;
    }
}

void THCController::setKd(double value) {
    if (value >= 0 && value <= KD_MAX) {
        Kd = value;
    }
}

void THCController::setCorrectionFactor(float value) {
    if (value >= CORRECTION_FACTOR_MIN && value <= CORRECTION_FACTOR_MAX &&
        value != voltageCorrectionFactor) {
        voltageCorrectionFactor = value;
        slowVoltage = slowLp * value;
        resetPid();
    }
}

AntiDiveEvent THCController::getAntiDiveEvent() const {
    AntiDiveEvent event;
    event.active = antiDiveActive;
    event.startTime = antiDiveStartTime;
    event.justActivated = justAntiDiveActivated;
    event.endReason = antiDiveEndReason;
    event.endTime = antiDiveEndTime;
    return event;
}

void THCController::clearAntiDiveJustActivated() {
    justAntiDiveActivated = false;
}

void THCController::reset() {
    cancelZTest();
    resetPid();
    stopMotor();
    spikeHold = SpikeHold::Off;
    antiDivePending = false;
}
