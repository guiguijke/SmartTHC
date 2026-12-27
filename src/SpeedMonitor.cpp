/**
 * SmartTHC - Speed Monitor
 *
 * Torch speed calculation implementation
 */

#include "SpeedMonitor.h"

namespace {
#if defined(ARDUINO_UNOR4_MINIMA)
// A nested Renesas micros() call can re-enable AGT0 while the foreground
// is still reading its timestamp. Debounce in CPU cycles, independent of AGT0.
constexpr uint32_t STEP_TICKS_PER_US = F_CPU / 1000000UL;

inline uint32_t stepTicks() {
    return DWT->CYCCNT;
}
#else
constexpr uint32_t STEP_TICKS_PER_US = 1;

inline uint32_t stepTicks() {
    return micros();
}
#endif

constexpr uint32_t DEBOUNCE_TICKS = DEBOUNCE_US * STEP_TICKS_PER_US;
}

// Static member definitions
volatile uint16_t SpeedMonitor::stepCountX = 0;
volatile uint16_t SpeedMonitor::stepCountY = 0;
volatile uint32_t SpeedMonitor::lastStepXTicks = 0;
volatile uint32_t SpeedMonitor::lastStepYTicks = 0;
volatile bool SpeedMonitor::edgePending = false;

SpeedMonitor::SpeedMonitor()
    : cutSpeed(DEFAULT_CUT_SPEED)
    , thresholdRatio(DEFAULT_THRESHOLD_RATIO)
    , thresholdSpeed(DEFAULT_CUT_SPEED * DEFAULT_THRESHOLD_RATIO)
    , filteredSpeed(0.0f)
    , speedState(false)
    , cutMotionDetected(false)
    , cutMotionReady(false)
    , motionPending(false)
    , motionPendingStartTime(0)
    , cutMotionStartTime(0)
    , speedReadingIndex(0)
    , sumSpeedReadings(0.0f)
    , lastSpeedTime(0)
    , lastStepTime(0)
{
    // Initialize filter array
    for (int i = 0; i < SPEED_FILTER_SIZE; i++) {
        speedReadings[i] = 0.0f;
    }
}

void SpeedMonitor::begin() {
    pinMode(STEP_X_PIN, INPUT);
    pinMode(STEP_Y_PIN, INPUT);

#if defined(ARDUINO_UNOR4_MINIMA)
    // Leave the counter running if a debugger or another library uses it.
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif

    // Attach interrupts
    attachInterrupt(digitalPinToInterrupt(STEP_X_PIN), onStepX, FALLING);
    attachInterrupt(digitalPinToInterrupt(STEP_Y_PIN), onStepY, FALLING);
}

void SpeedMonitor::update(uint32_t currentTime) {
    // Calculate speed at regular intervals
    if (currentTime - lastSpeedTime >= SPEED_INTERVAL) {
        calculateSpeed(currentTime);
    }
}

void SpeedMonitor::setCutSpeed(float speed) {
    if (speed < 0) speed = 0;
    if (speed > MAX_CUT_SPEED) speed = MAX_CUT_SPEED;
    cutSpeed = speed;
    thresholdSpeed = cutSpeed * thresholdRatio;
}

void SpeedMonitor::setThresholdRatio(float ratio) {
    if (ratio < THRESHOLD_RATIO_MIN) ratio = THRESHOLD_RATIO_MIN;
    if (ratio > THRESHOLD_RATIO_MAX) ratio = THRESHOLD_RATIO_MAX;
    thresholdRatio = ratio;
    thresholdSpeed = cutSpeed * thresholdRatio;
}

void SpeedMonitor::calculateSpeed(uint32_t currentTime) {
    // Retrieve and reset counters (critical section)
    noInterrupts();
    uint16_t tempX = stepCountX;
    uint16_t tempY = stepCountY;
    const bool sawEdge = edgePending;
    edgePending = false;
    stepCountX = 0;
    stepCountY = 0;
    interrupts();

    // The bench move must stop even for a single edge rejected by the
    // speed filter. Keep this latch independent of the cutting thresholds.
    if (sawEdge) {
        edgeRecent = true;
        lastEdgeTime = currentTime;
    } else if (currentTime - lastEdgeTime > STEP_TIMEOUT) {
        edgeRecent = false;
    }

    // Calculate speed
    float torchSpeed = 0.0f;
    uint32_t deltaTime = currentTime - lastSpeedTime;

    if ((tempX + tempY) >= MIN_STEPS && deltaTime > 0) {
        float distanceX = tempX * DIST_PER_STEP_X;
        float distanceY = tempY * DIST_PER_STEP_Y;
        float totalDistance = sqrt(distanceX * distanceX + distanceY * distanceY);
        torchSpeed = (totalDistance / (deltaTime / 1000.0f)) * 60.0f * SPEED_CORRECTION;
    }

    // Apply filter
    sumSpeedReadings -= speedReadings[speedReadingIndex];
    speedReadings[speedReadingIndex] = torchSpeed;
    sumSpeedReadings += torchSpeed;
    speedReadingIndex = (speedReadingIndex + 1) % SPEED_FILTER_SIZE;
    filteredSpeed = sumSpeedReadings / SPEED_FILTER_SIZE;

    if (filteredSpeed < 0) filteredSpeed = 0.0f;

    // Reset on timeout
    if ((tempX + tempY) == 0 && (currentTime - lastStepTime > STEP_TIMEOUT)) {
        for (int i = 0; i < SPEED_FILTER_SIZE; i++) {
            speedReadings[i] = 0.0f;
        }
        sumSpeedReadings = 0.0f;
        filteredSpeed = 0.0f;
    }

    if ((tempX + tempY) > 0) {
        lastStepTime = currentTime;
    }

    // Update speed state
    float thresholdLow = thresholdSpeed * (1.0f - CUT_SPEED_HYSTERESIS_RATIO);
    if (filteredSpeed <= 0.0f) {
        speedState = false;
    } else if (!speedState && filteredSpeed >= thresholdSpeed) {
        speedState = true;
    } else if (speedState && filteredSpeed < thresholdLow) {
        speedState = false;
    }

    if (speedState) {
        if (!motionPending) {
            motionPending = true;
            motionPendingStartTime = currentTime;
        }

        if (!cutMotionDetected && (currentTime - motionPendingStartTime >= CUT_MOTION_CONFIRM_DELAY)) {
            cutMotionDetected = true;
            cutMotionStartTime = motionPendingStartTime;
        }
    } else {
        motionPending = false;
        motionPendingStartTime = 0;
        cutMotionDetected = false;
        cutMotionReady = false;
        cutMotionStartTime = 0;
    }

    lastSpeedTime = currentTime;
}

bool SpeedMonitor::isCutMotionReady(uint32_t currentTime) {
    if (cutMotionDetected && currentTime - cutMotionStartTime >= THC_AFTER_CUT_START_DELAY) {
        cutMotionReady = true;
    }
    return cutMotionReady;
}

bool SpeedMonitor::hasRecentStepEdge() const {
    noInterrupts();
    const bool pending = edgePending;
    interrupts();
    return pending || edgeRecent;
}

// Interrupt handlers
void SpeedMonitor::onStepX() {
    const uint32_t now = stepTicks();
    edgePending = true;
    if (now - lastStepXTicks > DEBOUNCE_TICKS) {
        stepCountX++;
    }
    lastStepXTicks = now;
}

void SpeedMonitor::onStepY() {
    const uint32_t now = stepTicks();
    edgePending = true;
    if (now - lastStepYTicks > DEBOUNCE_TICKS) {
        stepCountY++;
    }
    lastStepYTicks = now;
}
