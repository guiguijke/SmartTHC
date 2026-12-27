/**
 * SmartTHC - Serial Command Handler
 *
 * Manages serial port commands (RESET_EEPROM, etc.)
 */

#ifndef SERIAL_COMMAND_H
#define SERIAL_COMMAND_H

#include <Arduino.h>

// Forward declarations
class EEPROMManager;
class THCController;
class SpeedMonitor;
class DisplayManager;

class SerialCommand {
public:
    SerialCommand();

    // Initialization
    void begin(long baudRate = 115200);

    // Process incoming commands
    void update(EEPROMManager* eeprom, THCController* thc, SpeedMonitor* speed,
                DisplayManager* display, float& tempCorrectionFactor);

    // Periodic logging
    void logStatus(unsigned long currentTime, THCController* thc, SpeedMonitor* speed);
    void logLoopStats(unsigned long currentTime, unsigned long avgTime,
                      unsigned long maxLoopTime, unsigned long maxPidGap);
    void logMessage(const char* message);

private:
    class Output : public Print {
    public:
        struct Checkpoint {
            size_t bytes;
            unsigned long queuedLines;
            unsigned long droppedLines;
        };

        size_t write(uint8_t byte) override;
        void send();
        bool canQueueLine() const { return BUFFER_SIZE - count >= LINE_SIZE; }
        unsigned long droppedLines() const { return dropped; }
        Checkpoint checkpoint() const { return {count, queued, dropped}; }
        void discardIfIncomplete(Checkpoint start);

    private:
        static constexpr size_t BUFFER_SIZE = 1024;
        static constexpr size_t LINE_SIZE = 192;
        uint8_t buffer[BUFFER_SIZE]{};
        uint8_t line[LINE_SIZE]{};
        size_t head = 0;
        size_t count = 0;
        size_t lineLength = 0;
        bool lineTooLong = false;
        unsigned long queued = 0;
        unsigned long dropped = 0;
    };

    static constexpr size_t COMMAND_SIZE = 64;
    Output output;
    char commandBuffer[COMMAND_SIZE]{};
    size_t commandLength = 0;
    const char* commandError = nullptr;
    uint32_t lastCommandByteMs = 0;
    bool commandStale = false;

    bool debugEnabled;
    unsigned long lastLogTime;
    unsigned long lastLoopLogTime;

    // Edge-trigger state snapshot — used by detectEvents() to emit
    // one-shot event lines on transitions. These fire on every DEBUG
    // cycle regardless of LOG_INTERVAL, so the event stream stays
    // aligned with physical reality.
    bool lastPlasmaOn;
    bool lastArcDetected;
    bool lastStabilized;
    bool lastThcActive;
    bool lastSpikeHold;
    bool lastAntiDiveActive;
    bool lastAntiDiveHolding;
    bool lastThcSig;
    bool lastMotionGate;
    bool lastReStab;
    bool firstStatusLine;

    // Accumulate commanded lift within one plasma-on interval.
    long cumulativeAntiDiveLift;

    void processCommand(char* command, EEPROMManager* eeprom, THCController* thc,
                        SpeedMonitor* speed, DisplayManager* display, float& tempCorrectionFactor);
    void printStatus(THCController* thc, SpeedMonitor* speed, DisplayManager* display);
    void detectEvents(unsigned long currentTime, THCController* thc, SpeedMonitor* speed);
    void printStatusLine(unsigned long currentTime, THCController* thc, SpeedMonitor* speed);
    const char* currentStateLabel(THCController* thc, SpeedMonitor* speed);
};

#endif // SERIAL_COMMAND_H
