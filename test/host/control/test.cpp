#include "THCController.h"

#include <array>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {
uint64_t timeUs = 0;
int adcReading = 0;
std::array<int, 32> pinLevels{};
std::array<void (*)(), 32> interruptHandlers{};
std::vector<int> stepDirections;

void check(bool passed, const char* expression, int line) {
    if (!passed) {
        std::fprintf(stderr, "line %d: %s\n", line, expression);
        std::exit(1);
    }
}

#define CHECK(expression) check((expression), #expression, __LINE__)
}

void pinMode(uint8_t pin, int mode) {
    if (mode == INPUT_PULLUP) {
        pinLevels[pin] = HIGH;
    }
}

void digitalWrite(uint8_t pin, int value) {
    if (pin == STEP_PIN && value == HIGH && pinLevels[pin] == LOW) {
        CHECK(pinLevels[SWITCH1] == LOW && pinLevels[SWITCH2] == LOW);
        stepDirections.push_back(pinLevels[DIR_PIN]);
    }
    pinLevels[pin] = value;
}

int digitalRead(uint8_t pin) { return pinLevels[pin]; }
unsigned long millis() { return static_cast<uint32_t>(timeUs / 1000); }
unsigned long micros() { return static_cast<uint32_t>(timeUs); }
int analogRead(uint8_t pin) {
    CHECK(pin == PLASMA_VOLTAGE);
    return adcReading;
}
void analogReadResolution(int bits) { CHECK(bits == VOLTAGE_ADC_BITS); }
void delayMicroseconds(unsigned int) {}
void noInterrupts() {}
void interrupts() {}

void attachInterrupt(int pin, void (*callback)(), int mode) {
    CHECK(mode == FALLING);
    interruptHandlers[pin] = callback;
}

namespace {
class Rig {
public:
    THCController thc;
    SpeedMonitor speed;
    bool moving = true;

    explicit Rig(uint64_t startUs = 0, bool watchdogReady = true) {
        timeUs = startUs;
        pinLevels.fill(LOW);
        interruptHandlers.fill(nullptr);
        stepDirections.clear();
        speed.begin();
        thc.begin();
        thc.setSpeedMonitor(&speed);
        thc.setWatchdogReady(watchdogReady);
        pinLevels[ENABLE_PIN] = LOW;
        pinLevels[THC_OFF_PIN] = HIGH;
        pinLevels[PLASMA_PIN] = LOW;
        setVoltage(DEFAULT_SETPOINT);
        tick();
    }

    void setVoltage(float volts) {
        adcReading = static_cast<int>(std::lround(volts * VOLTAGE_ADC_MAX /
                      (5.0 * DEFAULT_VOLTAGEDIVIDER)));
    }

    void tick() {
        speed.update(millis());
        thc.update(millis());
    }

    void advance(uint32_t durationUs, bool samplePid = true) {
        CHECK(durationUs % 100 == 0);
        for (uint32_t elapsedUs = 0; elapsedUs < durationUs; elapsedUs += 100) {
            timeUs += 100;
            if (moving && timeUs % 200 == 0) {
                interruptHandlers[STEP_X_PIN]();
            }
            if (samplePid && timeUs % 1000 == 0) {
                tick();
            }
            thc.runMotor();
        }
    }

    template <typename Condition>
    void until(Condition condition, uint32_t limitMs) {
        for (uint32_t elapsedMs = 0; elapsedMs < limitMs && !condition(); ++elapsedMs) {
            advance(1000);
        }
        CHECK(condition());
    }

    void prepareZTest() {
        moving = false;
        pinLevels[PLASMA_PIN] = HIGH;
        setVoltage(0);
        advance(1100000);
    }

    void triggerLift() {
        setVoltage(DEFAULT_SETPOINT + 20);
        until([this] { return thc.isAntiDiveActive(); }, 200);
        CHECK(thc.getAntiDiveEvent().endReason == AntiDiveEndReason::None);
    }
};

void allNewStepsUp(std::size_t firstStep) {
    CHECK(stepDirections.size() > firstStep);
    for (std::size_t index = firstStep; index < stepDirections.size(); ++index) {
        CHECK(stepDirections[index] == (Z_DIR_INVERT ? LOW : HIGH));
    }
}

void testBenchTravel() {
    // Cross the 32-bit millisecond rollover during the move.
    Rig rig((0x100000000ULL - 2000) * 1000);
    CHECK(rig.thc.startZTest() != nullptr);
    rig.prepareZTest();
    rig.thc.setMotorPosition(-73);
    CHECK(rig.thc.startZTest() == nullptr);
    CHECK(!rig.thc.isIdleForSettings() && !rig.thc.isTHCActive());
    rig.until([] { return pinLevels[SWITCH1] == LOW; }, 25);
    rig.advance((Z_RELAY_SETTLE_MS - 1) * 1000);
    CHECK(stepDirections.empty() && !rig.thc.isZOwnershipReady());
    CHECK(rig.thc.startZTest() != nullptr);
    rig.until([&rig] { return !rig.thc.isZTestActive(); }, 4000);
    const char* result = rig.thc.takeZTestResult();
    CHECK(result && std::strcmp(result, "DONE") == 0);
    CHECK(rig.thc.takeZTestResult() == nullptr);
    CHECK(pinLevels[SWITCH1] == HIGH && pinLevels[SWITCH2] == HIGH);
    rig.advance(500000);
    CHECK(rig.thc.isIdleForSettings());
    allNewStepsUp(0);
    CHECK(stepDirections.size() == std::lround(5.0 * STEPS_PER_MM_Z));
    CHECK(rig.thc.getMotorPosition() == -73 + Z_TEST_STEPS);

    // A subsequent cut can acquire the relays and command downward motion.
    rig.moving = true;
    pinLevels[PLASMA_PIN] = LOW;
    rig.setVoltage(DEFAULT_SETPOINT + 4);
    rig.until([&rig] { return rig.thc.isZOwnershipReady(); }, 2000);
    rig.advance(100000);
    CHECK(rig.thc.startZTest() != nullptr);
    CHECK(rig.thc.getMotorPosition() < -73 + Z_TEST_STEPS);
}

void testBenchInterlocks() {
    Rig rig;
    rig.prepareZTest();
    interruptHandlers[STEP_X_PIN]();
    CHECK(rig.thc.startZTest() != nullptr);
    rig.advance(SPEED_INTERVAL * 1000);
    CHECK(rig.thc.startZTest() != nullptr);
    rig.advance((STEP_TIMEOUT + SPEED_INTERVAL) * 1000);
    CHECK(rig.thc.startZTest() == nullptr);
    pinLevels[ENABLE_PIN] = HIGH;
    rig.advance(50000);
    CHECK(!rig.thc.isZTestActive() && stepDirections.empty());
    CHECK(rig.thc.startZTest() != nullptr);

    // Verify both mid-move revocation and rejection while still inhibited.
    const auto checkAbort = [](auto inhibit) {
        Rig test;
        test.prepareZTest();
        CHECK(test.thc.startZTest() == nullptr);
        test.advance(200000);
        CHECK(test.thc.isZTestActive() && !stepDirections.empty());
        const auto count = stepDirections.size();
        inhibit(test);
        test.tick();
        CHECK(!test.thc.isZTestActive());
        CHECK(pinLevels[SWITCH1] == HIGH && pinLevels[SWITCH2] == HIGH);
        const char* result = test.thc.takeZTestResult();
        CHECK(result && std::strncmp(result, "ABORTED ", 8) == 0);
        CHECK(test.thc.startZTest() != nullptr);
        test.prepareZTest();
        CHECK(stepDirections.size() == count);
    };
    checkAbort([](Rig&) { pinLevels[ENABLE_PIN] = HIGH; });
    checkAbort([](Rig&) { pinLevels[THC_OFF_PIN] = LOW; });
    checkAbort([](Rig&) { interruptHandlers[STEP_Y_PIN](); });
    checkAbort([](Rig& test) { test.thc.setWatchdogReady(false); });
    checkAbort([](Rig& test) { test.setVoltage(110); }); // Before the EMA responds
    checkAbort([](Rig&) { adcReading = VOLTAGE_ADC_MAX; });
#if ARC_OK_PIN
    checkAbort([](Rig&) { pinLevels[PLASMA_PIN] = LOW; });
#endif
}

void testBenchTimeout() {
    Rig rig;
    rig.prepareZTest();
    CHECK(rig.thc.startZTest() == nullptr);
    rig.advance(100000);
    const auto count = stepDirections.size();
    timeUs += 5000000;
    rig.tick();
    rig.advance(50000);
    CHECK(!rig.thc.isZTestActive() && stepDirections.size() == count);
    CHECK(pinLevels[SWITCH1] == HIGH && pinLevels[SWITCH2] == HIGH);
}

void testRelayDelaysAndWatchdog() {
    Rig rig(0, false);
    rig.setVoltage(DEFAULT_SETPOINT - 10);
    rig.advance(1200000);
    CHECK(!rig.thc.isTHCActive());
    CHECK(stepDirections.empty() && pinLevels[SWITCH1] == HIGH);

    rig.thc.setWatchdogReady(true);
    rig.until([] { return pinLevels[SWITCH1] == LOW; }, 25);
    CHECK(rig.thc.isTHCActive() && !rig.thc.isZOwnershipReady());
    rig.advance((Z_RELAY_SETTLE_MS - 1) * 1000);
    CHECK(!rig.thc.isZOwnershipReady() && stepDirections.empty());
    rig.advance(2000);
    CHECK(rig.thc.isZOwnershipReady() && !stepDirections.empty());

    pinLevels[ENABLE_PIN] = HIGH;
    rig.tick();
    const auto stoppedAt = stepDirections.size();
    CHECK(!rig.thc.isTHCActive() && !rig.thc.isZOwnershipReady());
    CHECK(pinLevels[SWITCH1] == HIGH && pinLevels[SWITCH2] == HIGH);
    pinLevels[ENABLE_PIN] = LOW;
    rig.advance((Z_RELAY_SETTLE_MS - 1) * 1000);
    CHECK(pinLevels[SWITCH1] == HIGH && stepDirections.size() == stoppedAt);
    rig.advance(1000);
    CHECK(pinLevels[SWITCH1] == LOW && !rig.thc.isZOwnershipReady());
    rig.advance((Z_RELAY_SETTLE_MS - 1) * 1000);
    CHECK(stepDirections.size() == stoppedAt);
    rig.advance(2000);
    CHECK(stepDirections.size() > stoppedAt);
}

void testRailRevokesOwnership() {
    Rig rig;
    rig.setVoltage(DEFAULT_SETPOINT - 10);
    rig.until([&rig] { return rig.thc.isZOwnershipReady(); }, 1500);
    CHECK(!stepDirections.empty());
    adcReading = VOLTAGE_ADC_MAX;
    rig.tick();
    CHECK(!rig.thc.isAdcVoltageValid() && !rig.thc.isArcDetected());
    CHECK(!rig.thc.isTHCActive() && !rig.thc.isPlasmaStabilized());
#if ARC_OK_PIN
    CHECK(rig.thc.isPlasmaActive());
#else
    CHECK(!rig.thc.isPlasmaActive());
#endif
    CHECK(pinLevels[SWITCH1] == HIGH && pinLevels[SWITCH2] == HIGH);
    const auto stoppedAt = stepDirections.size();
    rig.advance(20000);
    CHECK(stepDirections.size() == stoppedAt);
    rig.setVoltage(DEFAULT_SETPOINT - 10);
    rig.advance((FAST_AVERAGE_SIZE - 1) * 1000);
    CHECK(!rig.thc.isAdcVoltageValid());
    rig.advance(1000);
    CHECK(rig.thc.isAdcVoltageValid() && !rig.thc.isTHCActive());
    rig.until([&rig] { return rig.thc.isZOwnershipReady(); }, 1000);
}

void testZeroThresholdAndClockRollover() {
    Rig stationary;
    stationary.moving = false;
    stationary.speed.setThresholdRatio(0);
    stationary.setVoltage(DEFAULT_SETPOINT - 10);
    stationary.advance(1500000);
    CHECK(!stationary.speed.isSpeedOK() && !stationary.thc.isTHCActive());
    stationary.moving = true;
    stationary.until([&stationary] { return stationary.thc.isZOwnershipReady(); }, 1000);
    stationary.moving = false;
    stationary.advance((2 * SPEED_INTERVAL) * 1000);
    CHECK(!stationary.speed.isSpeedOK() && !stationary.thc.isTHCActive());
    stationary.speed.setThresholdRatio(DEFAULT_THRESHOLD_RATIO);
    stationary.speed.setCutSpeed(0);
    stationary.advance(600000);
    CHECK(!stationary.speed.isSpeedOK() && !stationary.thc.isTHCActive());

    constexpr uint64_t millisRolloverUs = (UINT64_C(1) << 32) * 1000;
    Rig rollover(millisRolloverUs - 1500000);
    rollover.until([&rollover] { return rollover.thc.isZOwnershipReady(); }, 1300);
    rollover.advance(1600000);
    CHECK(millis() < 1500);
    CHECK(rollover.thc.isCutMotionGateReady() && rollover.thc.isZOwnershipReady());
    // The elapsed age of a single uninterrupted motion can wrap, too.
    const uint32_t ageWrapped = static_cast<uint32_t>(rollover.speed.getCutMotionStartTime()) + 100;
    CHECK(rollover.speed.isCutMotionReady(ageWrapped));
}

void testPidUsesSampleIntervals() {
    constexpr uint64_t microsRollover = UINT64_C(1) << 32;
    Rig rig((microsRollover / 1000) * 1000 - 1000000);
    rig.thc.setKp(0);
    rig.thc.setKi(5);
    rig.thc.setKd(0);
    rig.thc.setSetpoint(DEFAULT_SETPOINT + 10);
    rig.until([&rig] { return rig.thc.isZOwnershipReady(); }, 1500);
    CHECK(rig.thc.getPidOutput() == 0.0);
    const double error = rig.thc.getSetpoint() - rig.thc.getFastVoltage();
    const uint32_t elapsedThroughRolloverUs = 350000;
    rig.advance(elapsedThroughRolloverUs);
    CHECK(micros() < 300000);
    const double expected = error * rig.thc.getKi() * elapsedThroughRolloverUs / 1000000.0;
    CHECK(std::fabs(rig.thc.getPidOutput() - expected) < 0.001);

    rig.advance(3000, false);
    rig.tick();
    CHECK(std::fabs(rig.thc.getPidOutput() - expected - error * rig.thc.getKi() * 0.003) < 0.001);
    rig.advance(PID_MAX_SAMPLE_GAP_US + 1000, false);
    rig.tick();
    CHECK(rig.thc.getPidOutput() == 0.0);

    rig.thc.setKi(0);
    rig.thc.setKd(2);
    rig.setVoltage(DEFAULT_SETPOINT - 10);
    bool sawDerivative = false;
    for (int sample = 0; sample < FAST_AVERAGE_SIZE; ++sample) {
        const double previousInput = rig.thc.getFastVoltage();
        rig.advance(2000, false);
        rig.tick();
        const double delta = rig.thc.getFastVoltage() - previousInput;
        if (delta != 0.0) {
            sawDerivative = true;
            CHECK(std::fabs(rig.thc.getPidOutput() - (-rig.thc.getKd() * delta / 0.002)) < 0.001);
        }
    }
    CHECK(sawDerivative);

    // A changed calibration rescales the same raw voltage, not a physical
    // voltage slope that the derivative term should respond to.
    rig.thc.setCorrectionFactor(1.1f);
    rig.advance(1000);
    CHECK(rig.thc.getPidOutput() == 0.0);
}

void testSpikeHoldBeforeAndAfterLiftArming() {
    for (const uint32_t elapsedMs : {448u, 2400u}) {
        Rig rig;
        rig.thc.setSetpoint(140);
        rig.setVoltage(140);
        rig.until([&rig] { return rig.thc.isZOwnershipReady(); }, 1500);
        rig.advance(elapsedMs * 1000);
        rig.setVoltage(150.1f);
        rig.until([&rig] { return rig.thc.isSpikeHolding(); }, 25);
        const auto heldAt = stepDirections.size();
        CHECK(rig.thc.getPidOutput() == 0.0);
        rig.advance(40000);
        rig.setVoltage(140);
        rig.advance(25000);
        CHECK(rig.thc.isSpikeHolding());
        // A second pulse interrupts recovery and starts a fresh confirmation.
        rig.setVoltage(150);
        rig.advance(25000);
        rig.setVoltage(140);
        rig.advance(25000);
        CHECK(rig.thc.isSpikeHolding());
        CHECK(!rig.thc.isAntiDiveActive());
        CHECK(stepDirections.size() == heldAt);
        rig.until([&rig] { return !rig.thc.isSpikeHolding(); }, SPIKE_HOLD_RETURN_MS);
        CHECK(stepDirections.size() == heldAt);
        CHECK(!rig.thc.getAntiDiveEvent().justActivated);
        rig.setVoltage(137);
        rig.advance(40000);
        allNewStepsUp(heldAt);
    }
}

void testSpikeHoldEscalationAndRevocation() {
    Rig rig;
    rig.advance(1500000);
    rig.setVoltage(DEFAULT_SETPOINT + 20);
    rig.until([&rig] { return rig.thc.isSpikeHolding(); }, 25);
    const auto heldAt = stepDirections.size();
    rig.advance(250000);
    CHECK(rig.thc.isSpikeHolding() && !rig.thc.isAntiDiveActive());
    CHECK(stepDirections.size() == heldAt);
    pinLevels[THC_OFF_PIN] = LOW;
    rig.advance(1000);
    CHECK(!rig.thc.isZOwnershipReady() && !rig.thc.isSpikeHolding());
    CHECK(!rig.thc.isAntiDiveReturnRequired());
    pinLevels[THC_OFF_PIN] = HIGH;
    rig.until([&rig] { return rig.thc.isSpikeHolding(); }, 1000);
    rig.advance((ANTI_DIVE_IGNORE_AFTER_START_MS - Z_RELAY_SETTLE_MS) * 1000);
    CHECK(!rig.thc.isAntiDiveActive() && stepDirections.size() == heldAt);
    rig.until([&rig] { return rig.thc.isAntiDiveActive(); }, ANTI_DIVE_CONFIRM_MS + 5);
    CHECK(!rig.thc.isSpikeHolding());
    rig.advance(35000);
    allNewStepsUp(heldAt);
}

void testLiftDirectionHoldAndRevocation() {
    Rig rig;
    rig.advance(3200000);
    CHECK(rig.thc.isZOwnershipReady() && rig.thc.isSlowFilterConverged());
    rig.triggerLift();
    auto activeSince = stepDirections.size();
    rig.advance(35000);
    allNewStepsUp(activeSince);
    rig.setVoltage(DEFAULT_SETPOINT);
    rig.until([&rig] { return !rig.thc.isAntiDiveActive(); }, 100);
    CHECK(rig.thc.getAntiDiveEvent().endReason == AntiDiveEndReason::VoltageReturned);
    rig.advance(650000);

    rig.triggerLift();
    activeSince = stepDirections.size();
    rig.advance((MAX_ANTI_DIVE_DURATION + 200) * 1000);
    allNewStepsUp(activeSince);
    CHECK(rig.thc.isAntiDiveHolding() && rig.thc.isAntiDiveActive());
    CHECK(rig.thc.isZOwnershipReady() && rig.thc.getPidOutput() == 0.0);
    const auto heldAt = stepDirections.size();
    rig.advance(600000);
    CHECK(rig.thc.isAntiDiveHolding() && stepDirections.size() == heldAt);
    rig.setVoltage(DEFAULT_SETPOINT);
    rig.until([&rig] { return !rig.thc.isAntiDiveActive(); }, 100);
    CHECK(!rig.thc.isAntiDiveHolding());
    CHECK(rig.thc.getAntiDiveEvent().endReason == AntiDiveEndReason::VoltageReturned);
    rig.advance(650000);

    rig.triggerLift();
    rig.advance(20000);
    pinLevels[THC_OFF_PIN] = LOW;
    rig.tick();
    CHECK(!rig.thc.isAntiDiveActive() && !rig.thc.isTHCActive());
    CHECK(rig.thc.getAntiDiveEvent().endReason == AntiDiveEndReason::Disarmed);
    CHECK(rig.thc.getAntiDiveEvent().endTime == millis());
    CHECK(pinLevels[SWITCH1] == HIGH && pinLevels[SWITCH2] == HIGH);
    const auto stoppedAt = stepDirections.size();
    rig.advance(200000);
    CHECK(stepDirections.size() == stoppedAt);
}

void testPersistentVoidSurvivesRevocationAndAdcBounce() {
    Rig rig;
    rig.advance(3200000);
    rig.triggerLift();
    rig.advance(25000);

    pinLevels[ENABLE_PIN] = HIGH;
    rig.tick();
    CHECK(!rig.thc.isAntiDiveActive() && rig.thc.isAntiDiveReturnRequired());
    CHECK(pinLevels[SWITCH1] == HIGH);
    const auto stoppedAt = stepDirections.size();
    pinLevels[ENABLE_PIN] = LOW;
    rig.until([&rig] { return rig.thc.isZOwnershipReady(); }, 100);
    CHECK(rig.thc.isAntiDiveHolding());
    CHECK(!rig.thc.getAntiDiveEvent().justActivated && stepDirections.size() == stoppedAt);

    adcReading = VOLTAGE_ADC_MAX;
    rig.tick();
    CHECK(!rig.thc.isAntiDiveActive() && rig.thc.isAntiDiveReturnRequired());
    CHECK(pinLevels[SWITCH1] == HIGH);
    for (int bounce = 0; bounce < 3; ++bounce) {
        rig.advance(10000);
        rig.setVoltage(0);
        rig.advance((FAST_AVERAGE_SIZE + 20) * 1000);
        CHECK(rig.thc.isAntiDiveReturnRequired());
        adcReading = VOLTAGE_ADC_MAX;
        rig.tick();
    }

    rig.setVoltage(DEFAULT_SETPOINT + 20);
    rig.until([&rig] { return rig.thc.isZOwnershipReady(); }, 1000);
    CHECK(rig.thc.isAntiDiveHolding() && stepDirections.size() == stoppedAt);
    rig.thc.setCorrectionFactor(0.8f);
    rig.advance(100000);
    CHECK(rig.thc.isAntiDiveHolding() && stepDirections.size() == stoppedAt);

    // A confirmed new cut can start above the previous cut's return limit.
    pinLevels[PLASMA_PIN] = HIGH;
    rig.setVoltage(0);
    rig.advance((ANTI_DIVE_ARC_OFF_CONFIRM_MS + 50) * 1000);
    CHECK(!rig.thc.isAntiDiveReturnRequired() && !rig.thc.isAntiDiveActive());
    pinLevels[PLASMA_PIN] = LOW;
    rig.setVoltage(DEFAULT_SETPOINT + 20);
    rig.until([&rig] { return rig.thc.isZOwnershipReady(); }, 1000);
    CHECK(!rig.thc.isAntiDiveHolding() && !rig.thc.isAntiDiveActive());
}
}

int main() {
    testBenchTravel();
    testBenchInterlocks();
    testBenchTimeout();
    testRelayDelaysAndWatchdog();
    testRailRevokesOwnership();
    testZeroThresholdAndClockRollover();
    testPidUsesSampleIntervals();
    testSpikeHoldBeforeAndAfterLiftArming();
    testSpikeHoldEscalationAndRevocation();
    testLiftDirectionHoldAndRevocation();
    testPersistentVoidSurvivesRevocationAndAdcBounce();
    std::puts("Control tests passed");
    return 0;
}
