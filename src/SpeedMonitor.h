/**
 * SmartTHC - Speed Monitor
 *
 * Manages torch speed calculation via X/Y step interrupts
 */

#ifndef SPEED_MONITOR_H
#define SPEED_MONITOR_H

#include <Arduino.h>
#include "Config.h"

class SpeedMonitor {
public:
    SpeedMonitor();

    // Initialization
    void begin();

    // Periodic update (called in loop)
    void update(uint32_t currentTime);

    // Getters
    float getFilteredSpeed() const { return filteredSpeed; }
    float getThresholdSpeed() const { return thresholdSpeed; }

    // Configuration
    void setCutSpeed(float speed);
    void setThresholdRatio(float ratio);
    float getCutSpeed() const { return cutSpeed; }
    float getThresholdRatio() const { return thresholdRatio; }

    // Speed state
    bool isSpeedOK() const { return speedState; }
    bool isCutMotionDetected() const { return cutMotionDetected; }
    bool isCutMotionReady(uint32_t currentTime);
    unsigned long getCutMotionStartTime() const { return cutMotionStartTime; }
    bool hasRecentStepEdge() const;

    // Interrupt handlers (static for attachInterrupt)
    static void onStepX();
    static void onStepY();

private:
    // Step counters (volatile as modified by ISR)
    static volatile uint16_t stepCountX;
    static volatile uint16_t stepCountY;
    static volatile uint32_t lastStepXTicks;
    static volatile uint32_t lastStepYTicks;
    static volatile bool edgePending;
    bool edgeRecent = false;
    uint32_t lastEdgeTime = 0;

    // Speed calculation
    float cutSpeed;
    float thresholdRatio;
    float thresholdSpeed;
    float filteredSpeed;
    bool speedState;
    bool cutMotionDetected;
    bool cutMotionReady;
    bool motionPending;
    uint32_t motionPendingStartTime;
    uint32_t cutMotionStartTime;

    // Filter
    float speedReadings[SPEED_FILTER_SIZE];
    int speedReadingIndex;
    float sumSpeedReadings;

    // Timing
    uint32_t lastSpeedTime;
    uint32_t lastStepTime;

    void calculateSpeed(uint32_t currentTime);
};

#endif // SPEED_MONITOR_H
