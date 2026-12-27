/**
 * SmartTHC - Serial Command Handler
 *
 * Serial commands and logging implementation
 *
 * Log format (DEBUG ON):
 *   - One compact "st=" line every LOG_INTERVAL ms with full state + numbers,
 *     KV-formatted so it can be grep/awk'd and plotted directly. Example:
 *       t=125340 st=THC_ACTIVE v=122.1/121.7 tgt=120.0 out=+15 spd=600.0 z=+1234 ad=off
 *   - One "EV:" line on every state transition (plasma, THC, anti-dive,
 *     gates). These are edge-triggered, so the event stream is sparse and
 *     directly corresponds to what the physical system just did.
 */

#include "SerialCommand.h"
#include "DisplayManager.h"
#include "EEPROMManager.h"
#include "THCController.h"
#include "SpeedMonitor.h"

#include <ctype.h>
#include <string.h>

// A bench test can own the Z relays with regulation disabled.
static bool isRegulating(const THCController* thc) {
    return thc->isTHCActive() && thc->isZOwnershipReady();
}

SerialCommand::SerialCommand()
    : debugEnabled(false)
    , lastLogTime(0)
    , lastLoopLogTime(0)
    , lastPlasmaOn(false)
    , lastArcDetected(false)
    , lastStabilized(false)
    , lastThcActive(false)
    , lastSpikeHold(false)
    , lastAntiDiveActive(false)
    , lastAntiDiveHolding(false)
    , lastThcSig(false)
    , lastMotionGate(false)
    , lastReStab(false)
    , firstStatusLine(true)
    , cumulativeAntiDiveLift(0)
{
}

void SerialCommand::begin(long baudRate) {
    Serial.begin(baudRate);
}

size_t SerialCommand::Output::write(uint8_t byte) {
    if (lineLength < LINE_SIZE) {
        line[lineLength++] = byte;
    } else {
        lineTooLong = true;
    }

    if (byte == '\n') {
        if (!lineTooLong && lineLength <= BUFFER_SIZE - count) {
            const size_t tail = (head + count) % BUFFER_SIZE;
            const size_t first = min(lineLength, BUFFER_SIZE - tail);
            memcpy(buffer + tail, line, first);
            memcpy(buffer, line + first, lineLength - first);
            count += lineLength;
            ++queued;
        } else {
            ++dropped;
        }
        lineLength = 0;
        lineTooLong = false;
    }
    return 1;
}

void SerialCommand::Output::discardIfIncomplete(Checkpoint start) {
    if (dropped != start.droppedLines) {
        count = start.bytes;
        dropped += queued - start.queuedLines;
        queued = start.queuedLines;
    }
}

void SerialCommand::Output::send() {
    const int available = Serial.availableForWrite();
    if (!count || available <= 0) return;

    // The USB core can block inside write() if its FIFO is full. This is the
    // sole runtime writer and we send at most the reported free space.
    constexpr size_t MAX_TX_BYTES_PER_LOOP = 64;
    const size_t size = min(min(static_cast<size_t>(available), MAX_TX_BYTES_PER_LOOP),
                            min(count, BUFFER_SIZE - head));
    const size_t sent = Serial.write(buffer + head, size);
    head = (head + sent) % BUFFER_SIZE;
    count -= sent;
}

void SerialCommand::logMessage(const char* message) {
    output.println(message);
}

void SerialCommand::update(EEPROMManager* eeprom, THCController* thc, SpeedMonitor* speed,
                           DisplayManager* display, float& tempCorrectionFactor) {
    output.send();

    // Preserve the terminal response through serial backpressure, even with DEBUG off.
    if (output.canQueueLine()) {
        if (const char* result = thc->takeZTestResult()) {
            output.print("TEST_Z_UP ");
            output.println(result);
        }
    }

    // Keep an expired line intact until LF so a suffix cannot start a move.
    // Only motion requests expire. Partial STATUS and STOP remain valid.
    if (commandLength && !commandStale &&
        uint32_t(millis() - lastCommandByteMs) >= Z_TEST_RX_TIMEOUT_MS) {
        commandStale = true;
    }

    constexpr size_t MAX_RX_BYTES_PER_LOOP = 32;
    for (size_t i = 0; i < MAX_RX_BYTES_PER_LOOP && Serial.available() > 0; ++i) {
        const int byte = Serial.read();
        if (byte < 0) break;

        if (byte == '\n') {
            if (commandError) {
                output.println(commandError);
            } else {
                commandBuffer[commandLength] = '\0';
                processCommand(commandBuffer, eeprom, thc, speed, display, tempCorrectionFactor);
            }
            commandLength = 0;
            commandError = nullptr;
            commandStale = false;
            break;
        }

        // Discard the whole line on overflow or binary input. Never execute a
        // truncated prefix or treat a trailing control byte as whitespace.
        if (commandError) continue;
        if (commandLength >= COMMAND_SIZE - 1) {
            commandError = "command too long";
        } else if ((byte < ' ' && byte != '\t' && byte != '\r') || byte > '~') {
            commandError = "invalid command byte";
        } else {
            commandBuffer[commandLength++] = static_cast<char>(byte);
            lastCommandByteMs = millis();
        }
    }
}

void SerialCommand::processCommand(char* command, EEPROMManager* eeprom,
                                   THCController* thc, SpeedMonitor* speed,
                                   DisplayManager* display, float& tempCorrectionFactor) {
    while (isspace(static_cast<unsigned char>(*command))) ++command;
    if (!*command) return;
    char* end = command + strlen(command);
    while (isspace(static_cast<unsigned char>(end[-1]))) --end;
    *end = '\0';
    for (char* ch = command; *ch; ++ch) {
        *ch = static_cast<char>(toupper(static_cast<unsigned char>(*ch)));
    }

    if (strcmp(command, "RESET_EEPROM") == 0) {
        if (!thc->isWatchdogReady()) {
            output.println("EEPROM reset rejected: watchdog unavailable");
            return;
        }
        if (!thc->isAdcVoltageValid()) {
            output.println("EEPROM reset rejected: ADC unavailable; retry when voltage is valid");
            return;
        }
        if (thc->isZTestActive()) {
            output.println("EEPROM reset rejected: Z test active");
            return;
        }
        if (!thc->isIdleForSettings()) {
            output.println("EEPROM reset rejected: arc or THC active; retry after the cut");
            return;
        }
        eeprom->resetToDefaults();

        // Reload parameters
        THCParameters params;
        eeprom->loadParameters(params);

        thc->setSetpoint(params.setpoint);
        thc->setCorrectionFactor(params.correctionFactor);
        tempCorrectionFactor = params.correctionFactor;
        speed->setCutSpeed(params.cutSpeed);
        speed->setThresholdRatio(params.thresholdRatio);
        thc->setKp(params.kp);
        thc->setKi(params.ki);
        thc->setKd(params.kd);

        output.println("Defaults applied; EEPROM save pending");
    }
    else if (strcmp(command, "STATUS") == 0) {
        printStatus(thc, speed, display);
    }
    else if (strcmp(command, "TEST_Z_UP") == 0) {
        if (commandStale) {
            output.println("TEST_Z_UP REFUSED STALE");
            return;
        }
        // Never start movement if we cannot queue the acknowledgement.
        const char* reason = output.canQueueLine() ? thc->startZTest() : "TX_BUSY";
        if (reason) {
            output.print("TEST_Z_UP REFUSED ");
            output.println(reason);
        } else {
            output.print("TEST_Z_UP ACCEPTED +");
            output.print(Z_TEST_MM);
            output.println(" mm");
        }
    }
    else if (strcmp(command, "STOP") == 0) {
        if (thc->isZTestActive()) {
            thc->cancelZTest();
        } else {
            output.println("STOP No Z test active");
        }
    }
    else if (strcmp(command, "DEBUG") == 0) {
        debugEnabled = !debugEnabled;
        output.print("Debug logging: ");
        output.println(debugEnabled ? "ON" : "OFF");
        if (debugEnabled) {
            // Force a header + initial snapshot on next status tick.
            firstStatusLine = true;
            lastLogTime = 0;
        }
    }
    else if (strcmp(command, "LCD_RESET") == 0) {
        display->requestResync();
        output.println("LCD resync requested");
    }
    else if (strcmp(command, "HELP") == 0) {
        output.println("Commands: RESET_EEPROM, STATUS, DEBUG, LCD_RESET, TEST_Z_UP, STOP, HELP");
        output.print("TEST_Z_UP commands +");
        output.print(Z_TEST_MM);
        output.println(" mm. Disconnect plasma, idle CNC, check clearance both ways.");
        output.println("STOP cancels TEST_Z_UP only.");
        output.println("Log format: 'st=' = periodic snapshot, 'EV:' = state transition");
    }
    else {
        output.print("unknown command: ");
        output.print(command);
        output.println(" — type HELP");
    }
}

const char* SerialCommand::currentStateLabel(THCController* thc, SpeedMonitor* speed) {
    if (!thc->isWatchdogReady())      return "WDT_FAULT";
    if (!thc->isAdcVoltageValid())    return "ADC_INVALID";
    if (thc->isZTestActive())         return "Z_TEST";
    if (!thc->isPlasmaActive())       return "PLASMA_OFF";
    if (!thc->isPlasmaStabilized())   return "WAIT_STAB";
    if (!thc->isTHCOff())             return "THC_SIG_OFF";
    if (!thc->isEnableLow())          return "ENABLE_OFF";
    if (!thc->isArcDetected())        return "ARC_LOST";
    if (!thc->isThcOnReStabilized())  return "WAIT_RESTAB";
    if (!speed->isSpeedOK())          return "WAIT_SPEED";
    if (!thc->isCutMotionGateReady()) return "WAIT_MOTION";
    if (thc->isTHCActive() && !thc->isZOwnershipReady()) return "WAIT_RELAY";
    if (thc->isAntiDiveHolding())     return "ANTI_DIVE_HOLD";
    if (thc->isAntiDiveActive())      return "ANTI_DIVE";
    if (thc->isSpikeHolding())       return "SPIKE_HOLD";
    if (thc->isTHCActive())           return "THC_ACTIVE";
    return "ARMED";
}

void SerialCommand::detectEvents(unsigned long currentTime, THCController* thc, SpeedMonitor* speed) {
    const bool plasmaOn  = thc->isPlasmaActive();
    const bool arc       = thc->isArcDetected();
    const bool stab      = thc->isPlasmaStabilized();
    const bool thcSig    = thc->isTHCOff();
    const bool thcActive = isRegulating(thc);
    const bool adActive  = thc->isAntiDiveActive();
    const bool adHolding = thc->isAntiDiveHolding();
    const bool motion    = thc->isCutMotionGateReady();
    const bool reStab    = thc->isThcOnReStabilized();

    if (plasmaOn != lastPlasmaOn) {
        if (plasmaOn) cumulativeAntiDiveLift = 0;
        output.print("EV: t="); output.print(currentTime);
        output.println(plasmaOn ? " plasma ON" : " plasma OFF");
    }
    if (arc != lastArcDetected) {
        output.print("EV: t="); output.print(currentTime);
        output.print(arc ? " arc detected (v=" : " arc lost (v=");
        output.print(thc->getFastVoltage(), 1);
        output.println("V)");
    }
    if (stab != lastStabilized) {
        if (stab) {
            output.print("EV: t="); output.print(currentTime);
            output.print(" plasma stabilized (v=");
            output.print(thc->getFastVoltage(), 1);
            output.println("V)");
        }
    }
    if (thcSig != lastThcSig) {
        output.print("EV: t="); output.print(currentTime);
        output.println(thcSig ? " THC_SIG asserted" : " THC_SIG released");
    }
    if (motion != lastMotionGate) {
        output.print("EV: t="); output.print(currentTime);
        output.println(motion ? " motion gate READY" : " motion gate lost");
    }
    if (reStab != lastReStab) {
        output.print("EV: t="); output.print(currentTime);
        output.println(reStab ? " THC re-stab delay DONE" : " THC re-stab delay ARMED");
    }
    if (thcActive != lastThcActive) {
        output.print("EV: t="); output.print(currentTime);
        if (thcActive) {
            output.print(" THC active (v=");
            output.print(thc->getFastVoltage(), 1);
            output.print(" tgt=");
            output.print(thc->getSetpoint(), 1);
            output.println(")");
        } else {
            output.print(" THC inactive reason=");
            output.println(currentStateLabel(thc, speed));
        }
    }
    if (thc->isSpikeHolding() != lastSpikeHold) {
        lastSpikeHold = thc->isSpikeHolding();
        output.print("EV: t="); output.print(currentTime);
        output.print(lastSpikeHold ? " SPIKE_HOLD start fast=" : " SPIKE_HOLD end fast=");
        output.print(thc->getFastVoltage(), 1);
        output.print(" slow="); output.print(thc->getSlowVoltage(), 1);
        output.print(" z="); output.println(thc->getMotorPosition());
    }
    if (adActive != lastAntiDiveActive && !adHolding) {
        output.print("EV: t="); output.print(currentTime);
        if (adActive) {
            const float fast = thc->getFastVoltage();
            const float slow = thc->getSlowVoltage();
            cumulativeAntiDiveLift += ANTI_DIVE_LIFT_STEPS;  // one lift commanded
            output.print(" anti-dive TRIGGERED fast=");
            output.print(fast, 1);
            output.print(" slow=");
            output.print(slow, 1);
            output.print(" drop=+");
            output.print(fast - slow, 1);
            output.print("V pos=");
            output.print(thc->getMotorPosition());
            output.print(" cum_lift=");
            output.println(cumulativeAntiDiveLift);
        } else {
            const AntiDiveEvent event = thc->getAntiDiveEvent();
            const unsigned long dur = event.endTime - event.startTime;
            const char* reason = "unknown";
            if (event.endReason == AntiDiveEndReason::VoltageReturned) reason = "return";
            if (event.endReason == AntiDiveEndReason::Disarmed) reason = "disarmed";
            output.print(" anti-dive RELEASED duration=");
            output.print(dur);
            output.print("ms reason=");
            output.print(reason);
            output.print(" fast=");
            output.print(thc->getFastVoltage(), 1);
            output.print("V pos=");
            output.print(thc->getMotorPosition());
            output.print(" cum_lift=");
            output.println(cumulativeAntiDiveLift);
        }
    }
    if (adHolding && !lastAntiDiveHolding) {
        output.print("EV: t="); output.print(currentTime);
        output.println(lastAntiDiveActive ? " anti-dive HOLD reason=lift_timeout"
                                          : " anti-dive HOLD reason=waiting_for_voltage_return");
    }

    lastPlasmaOn       = plasmaOn;
    lastArcDetected    = arc;
    lastStabilized     = stab;
    lastThcSig         = thcSig;
    lastThcActive      = thcActive;
    lastAntiDiveActive = adActive;
    lastAntiDiveHolding = adHolding;
    lastMotionGate     = motion;
    lastReStab         = reStab;
}

void SerialCommand::printStatusLine(unsigned long currentTime, THCController* thc, SpeedMonitor* speed) {
    if (firstStatusLine) {
        output.println("# legend: t=ms st=state v=fast/slow tgt=setpoint out=pid_steps_s spd=mm_or_in_per_min z=Z_steps ad=anti_dive");
        firstStatusLine = false;
    }

    output.print("t="); output.print(currentTime);
    output.print(" st="); output.print(currentStateLabel(thc, speed));
    output.print(" v="); output.print(thc->getFastVoltage(), 1);
    output.print('/');   output.print(thc->getSlowVoltage(), 1);
    output.print(" tgt="); output.print(thc->getSetpoint(), 1);
    output.print(" out=");
    const double out = thc->getPidOutput();
    if (out >= 0) output.print('+');
    output.print(out, 0);
    output.print(" spd="); output.print(speed->getFilteredSpeed(), 0);
    output.print(" z=");
    long zpos = thc->getMotorPosition();
    if (zpos >= 0) output.print('+');
    output.print(zpos);
    output.print(" ad=");
    if (thc->isAntiDiveActive()) {
        output.print(thc->isAntiDiveHolding() ? "HOLD cum_lift=" : "ACTIVE cum_lift=");
        output.println(cumulativeAntiDiveLift);
    } else {
        output.println("off");
    }
}

void SerialCommand::logStatus(unsigned long currentTime, THCController* thc, SpeedMonitor* speed) {
    // Events always fire (edge-triggered) when debug is on so we never miss a
    // transition even between periodic ticks.
    if (!debugEnabled) {
        // When debug is off, still refresh the snapshot without printing so
        // re-enabling debug doesn't emit stale transitions as if they just
        // happened.
        if (!lastPlasmaOn && thc->isPlasmaActive()) cumulativeAntiDiveLift = 0;
        if (!lastAntiDiveActive && thc->isAntiDiveActive() && !thc->isAntiDiveHolding()) {
            cumulativeAntiDiveLift += ANTI_DIVE_LIFT_STEPS;
        }
        lastPlasmaOn       = thc->isPlasmaActive();
        lastArcDetected    = thc->isArcDetected();
        lastStabilized     = thc->isPlasmaStabilized();
        lastThcSig         = thc->isTHCOff();
        lastThcActive      = isRegulating(thc);
        lastSpikeHold      = thc->isSpikeHolding();
        lastAntiDiveActive = thc->isAntiDiveActive();
        lastAntiDiveHolding = thc->isAntiDiveHolding();
        lastMotionGate     = thc->isCutMotionGateReady();
        lastReStab         = thc->isThcOnReStabilized();
        return;
    }

    detectEvents(currentTime, thc, speed);

    if (currentTime - lastLogTime < LOG_INTERVAL) {
        return;
    }
    lastLogTime = currentTime;

    printStatusLine(currentTime, thc, speed);
}

void SerialCommand::logLoopStats(unsigned long currentTime, unsigned long avgTime,
                                 unsigned long maxLoopTime, unsigned long maxPidGap) {
    if (debugEnabled && currentTime - lastLoopLogTime >= LOOP_LOG_INTERVAL) {
        output.print("# loop avg="); output.print(avgTime);
        output.print("us freq="); output.print(avgTime ? 1000000.0 / avgTime : 0.0, 0);
        output.print("Hz avg_us="); output.print(avgTime);
        output.print(" max_us="); output.print(maxLoopTime);
        output.print(" max_pid_gap_us="); output.print(maxPidGap);
        output.print(" dropped_lines="); output.println(output.droppedLines());
        lastLoopLogTime = currentTime;
    }
}

void SerialCommand::printStatus(THCController* thc, SpeedMonitor* speed, DisplayManager* display) {
    // Nothing sends from the queue while building the response. Restore the
    // previous tail if the whole snapshot does not fit.
    const auto start = output.checkpoint();
    output.println("=== SmartTHC Status ===");
    output.print("firmware_version="); output.println(FIRMWARE_VERSION);
    output.print("state="); output.println(currentStateLabel(thc, speed));
    output.print("setpoint="); output.println(thc->getSetpoint(), 1);
    output.print("fast_v="); output.println(thc->getFastVoltage(), 1);
    output.print("slow_v="); output.println(thc->getSlowVoltage(), 1);
    output.print("pid_out="); output.println(thc->getPidOutput(), 0);
    output.print("speed="); output.println(speed->getFilteredSpeed(), 0);
    output.print("z_pos="); output.println(thc->getMotorPosition());
    output.print("thc_active="); output.println(isRegulating(thc) ? "yes" : "no");
    output.print("anti_dive="); output.println(thc->isAntiDiveHolding() ? "hold" : thc->isAntiDiveActive() ? "yes" : "no");
    output.print("anti_dive_return_required="); output.println(thc->isAntiDiveReturnRequired() ? "yes" : "no");
    output.print("adc_valid="); output.println(thc->isAdcVoltageValid() ? "yes" : "no");
    output.print("watchdog_ready="); output.println(thc->isWatchdogReady() ? "yes" : "no");
    output.print("z_owned="); output.println(thc->isZOwnershipReady() ? "yes" : "no");
    output.print("slow_filter_ready="); output.println(thc->isSlowFilterConverged() ? "yes" : "no");
    const LcdDiagnostics lcd = display->getDiagnostics();
    output.print("lcd_ready="); output.println(lcd.ready ? "yes" : "no");
    output.print("lcd_nacks="); output.println(lcd.nacks);
    output.print("lcd_timeouts="); output.println(lcd.timeouts);
    output.print("lcd_resyncs="); output.println(lcd.resyncs);
    output.print("lcd_periodic_refreshes="); output.println(lcd.periodicRefreshes);
    output.print("serial_dropped_lines="); output.println(output.droppedLines());
    if (!isRegulating(thc)) {
        output.print("thc_inactive_reason="); output.println(currentStateLabel(thc, speed));
    }
    output.discardIfIncomplete(start);
}
