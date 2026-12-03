#ifndef DISPLAY_MANAGER_H
#define DISPLAY_MANAGER_H

#include "Config.h"
#include "LcdI2cBus.h"

class THCController;
class SpeedMonitor;

struct LcdDiagnostics {
    uint32_t nacks = 0;
    uint32_t timeouts = 0;
    uint32_t resyncs = 0;  // Successful manual or fault-driven reinitializations
    uint32_t periodicRefreshes = 0;
    bool ready = false;
};

class DisplayManager {
public:
    void begin();
    void update(unsigned long currentTime, int currentScreen,
                THCController* thc, SpeedMonitor* speedMonitor,
                float tempCorrectionFactor);
    void service(uint32_t now);
    void notifyAntiDiveActivated(uint32_t startTime);
    void requestResync() { resyncRequested = true; }
    LcdDiagnostics getDiagnostics() const { return diagnostics; }

private:
    static constexpr uint8_t CELL_COUNT = LCD_ROWS * LCD_COLUMNS;
    static constexpr uint8_t UNKNOWN_CELL = 0xff;

    enum class Phase : uint8_t { RecoverBus, Initialize, Draw };
    enum class InitMode : uint8_t { Full, Periodic };

    LcdI2cBus bus;
    LcdDiagnostics diagnostics;
    Phase phase = Phase::RecoverBus;
    InitMode initMode = InitMode::Full;
    uint8_t desired[CELL_COUNT];
    uint8_t shown[CELL_COUNT];
    uint8_t nextAddress = UNKNOWN_CELL;
    uint8_t scanIndex = 0;
    uint8_t writeIndex = 0;
    uint8_t writeValue = 0;
    bool writeCursor = false;
    bool transfersPending = false;
    bool dirty = true;
    bool resyncRequested = false;
    bool initializedOnce = false;
    uint8_t initIndex = 0;
    uint32_t waitSince = 0;
    uint32_t waitDuration = 0;
    uint32_t lastInitAt = 0;
    bool showAntiDive = false;
    uint32_t antiDiveAt = 0;

    void restart(uint32_t now, uint32_t delay, InitMode mode = InitMode::Full);
    void completeTransfer(LcdI2cBus::Result result, uint32_t now);
    void sendByte(uint8_t value, bool data, bool nibbleOnly, uint32_t now);
    void drawNextCell(uint32_t now);
    void drawMain(unsigned long now, THCController* thc, SpeedMonitor* speedMonitor);
    void putText(uint8_t row, uint8_t column, const char* text);
    void putNumber(uint8_t row, uint8_t column, uint8_t width, uint8_t decimals, double value);
};

#endif
