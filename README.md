# Smart THC

Website: [https://smartthc.net/](https://smartthc.net/)

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="./SmartTHC_LOGO_PNG.png">
  <source media="(prefers-color-scheme: light)" srcset="./SmartTHC_LOGO_LIGHT_PNG.png">
  <img alt="Smart THC Logo" src="./SmartTHC_LOGO_PNG.png" width="600">
</picture>

**Smart THC** is an open-source Arduino-based Torch Height Controller (THC) for CNC plasma cutting machines. It dynamically adjusts torch height based on plasma arc voltage using PID control, delivering clean and accurate cuts. Features a user-friendly LCD interface, real-time parameter tuning via rotary encoder, and robust protection mechanisms.

Licensed under the [GNU General Public License v3 (GPL v3)](#license).

## Features

- **PID height control** targets a 1 ms sample interval (`PID_INTERVAL_US`, 1 kHz) and calculates I and D from the elapsed time between measurements.
- **Brief voltage spikes** pause PID motion at the current Z step. This works during the first 2 s of THC activation, when the anti-dive lift is still inhibited. A sustained rise can still trigger the normal lift once armed.
- **Anti-dive Z lift** retracts by up to `ANTI_DIVE_LIFT_MM` (default 3 mm) on a sustained voltage rise. If the voltage stays high after the lift times out, Z holds. A gate closure immediately relinquishes Z. Reacquiring it over the same void resumes the hold without issuing another lift.
- **THC_OFF re-stabilization** (300 ms delay) — prevents torch dive on small oblong holes
- **Motion-gated THC activation** — THC starts only after confirmed XY cut motion, with a configurable post-motion delay to avoid pierce-phase triggering
- **Plasma-gated voltage filter** — the anti-dive slow reference is frozen and re-seeded on plasma transitions, keeping it clean through extinction transients and arc-over-void events
- **Configurable Z polarity** — `Z_DIR_INVERT` build flag flips the DIR output at the pin level so the firmware's "positive = up" contract holds regardless of driver wiring (affects both PID and lift in one shot)
- **Watchdog Timer (WDT)** — auto-reboot on EMI-induced hangs in plasma environment (5.5 s timeout with a 3 s boot DFU window so flashing isn't blocked; robust against the common Uno R4 FSP-enum pitfall)
- **8-screen LCD menu** with rotary encoder navigation, cooperative I²C transfers, automatic recovery from bus errors and a serial command for LCD resynchronization
- **Real-time monitoring** — arc voltage, torch speed, and system status on 16x2 LCD
- **Dual voltage filtering.** PID input, every `PID_INTERVAL_US` (1 kHz): a 15-sample rolling window (`FAST_AVERAGE_SIZE`) with the 2 lowest and 2 highest samples discarded (`FAST_AVERAGE_TRIM`); the other 11 are averaged, then smoothed by an EMA (`INPUT_ALPHA` = 0.95, `y = INPUT_ALPHA * x + (1 - INPUT_ALPHA) * y_prev`). Anti-dive reference: a 10-sample rolling average (`SLOW_AVERAGE_SIZE`) copied into a 200-sample buffer (`N_SLOW`) every `SLOW_SAMPLE_INTERVAL_MS` (10 ms, 100 Hz), then an EMA (`ALPHA_SLOW` = 0.8).
- **Speed monitoring** via X/Y step pulse interrupts with threshold-based activation
- **Persistent settings** use two separately erasable records with checksums. Writes are deferred until the arc is off. Cut speed is stored in mm/min in both builds.
- **Metric / Imperial support** (compile-time configurable)
- **Structured serial logging** at 115200 baud — compact `key=value` status lines plus edge-triggered event lines on every state transition, designed to be grep/awk friendly and directly plottable
- **Case-insensitive serial commands** with explicit "unknown command" feedback — `help`, `Help`, `HELP` all work; typos echo back with a usage hint instead of silently dropping

## Architecture

Modular design — each subsystem is a separate class, orchestrated by `main.cpp`:

| Module | Role |
|---|---|
| **THCController** | PID control, voltage ADC reading, anti-dive protection, stepper motor commands |
| **DisplayManager** | 16x2 I2C LCD with 8 screens, selective redraw, blinking anti-dive message |
| **EncoderManager** | KY-040 rotary encoder with state machine debouncing |
| **SpeedMonitor** | Torch speed from X/Y step interrupts, hysteresis-based motion detection, and cut-start confirmation for THC gating |
| **EEPROMManager** | Persistent storage of 7 parameters with deferred writes and validation |
| **SerialCommand** | Debug serial interface, status logging, `RESET_EEPROM` command |
| **Config.h** | All pin definitions, timing intervals, defaults — zero magic numbers |

## Hardware Requirements

- **Arduino Uno R4 Minima** (or WiFi variant)
- **16x2 LCD** with I2C interface (default address: 0x27)
- **Stepper motor + driver** (e.g., A4988) for Z-axis torch movement
- **KY-040 rotary encoder** for menu navigation
- **Plasma arc voltage input** via voltage divider on A0
- **X/Y step signals** from CNC controller (interrupt pins 2, 3)
- **THC inputs** on D10 (enable when LOW) and D11 (permit when HIGH). D12 provides an optional active-LOW arc contact when built with `ARC_OK_PIN=1`.

## Installation

1. **Clone the repository**:
   ```bash
   git clone https://github.com/guiguijke/SmartTHC.git
   ```

2. **Open in VS Code** with the [PlatformIO extension](https://platformio.org/install/ide?install=vscode). PlatformIO will auto-detect `platformio.ini` and install dependencies.

3. **Build and upload**:
   ```bash
   # Build (metric units, default)
   pio run -e uno_r4_minima

   # Build with imperial units
   pio run -e uno_r4_minima_imperial

   # Upload to board
   pio run -e uno_r4_minima -t upload

   # Serial monitor (baud/echo/EOL are pre-configured in platformio.ini)
   pio device monitor
   ```

4. **Configure** pin assignments and mechanical constants in `src/Config.h` and `platformio.ini` build flags.

## Configuration

All firmware constants are centralized in `src/Config.h`. Hardware-dependent values are exposed as `platformio.ini` build flags so you can adjust them without forking the source.

### Build-flag overrides (`platformio.ini`)

| Flag | Default | Description |
|---|---|---|
| `STEPS_PER_MM_X` | 200.0 | X axis steps/mm (matches your CNC controller) |
| `STEPS_PER_MM_Y` | 200.0 | Y axis steps/mm |
| `STEPS_PER_MM_Z` | 50.0 | Direct 1.8° motor, half-stepping and 8 mm lead. The same drive at 1/8 step requires 200 steps/mm. Verify against measured travel. |
| `ANTI_DIVE_LIFT_MM` | 3.0 | Emergency Z retract height (mm) when anti-dive triggers |
| `Z_DIR_INVERT` | 0 | Set to `1` if your Z stepper turns the wrong way on bench test — fixes PID and lift polarity together |
| `DEFAULT_VOLTAGEDIVIDER` | 81.7 | Ratio of arc voltage to voltage at A0. Match the physical divider and keep the ADC input within the board's rated range. |
| `ARC_OK_PIN` | 0 | Derive arc presence from calibrated voltage above 50 V. Set to 1 to use the active-LOW contact on D12. A full-scale ADC reading inhibits both modes. |
| `USE_IMPERIAL` | 0 | Switch to imperial units (IPM, inches) at compile time |

Three additional motor-envelope flags (`STEPPER_MAX_SPEED`, `STEPPER_ACCELERATION`, `MAX_CUT_SPEED`) are available in `platformio.ini` but **commented out by default** and gated behind a hard warning. They are tightly coupled to the PID gains — changing them invalidates your tuning. See the "DANGER ZONE" block in `platformio.ini` for details.

### In-firmware constants (`src/Config.h`)

| Parameter | Default | Description |
|---|---|---|
| `PID_INTERVAL_US` | 1000 µs | PID loop period (1 kHz). The fast voltage filter runs on this tick. |
| `STABILIZATION_DELAY` | 750 ms | Plasma stabilization before PID activates |
| `THC_ON_RESTAB_DELAY` | 300 ms | Re-stabilization after THC_OFF → THC_ON |
| `CUT_MOTION_CONFIRM_DELAY` | 200 ms | Continuous XY motion validation before cut is considered started |
| `THC_AFTER_CUT_START_DELAY` | 500 ms | Minimum elapsed motion time from the first qualifying speed window before THC can activate |
| `CUT_SPEED_HYSTERESIS_RATIO` | 0.1 | Speed threshold hysteresis ratio to avoid ON/OFF chatter |
| `DEFAULT_SETPOINT` | 110 V | Target arc voltage |
| `DEFAULT_KP / KI / KD` | 30 / 7.5 / 2.0 | PID coefficients (encoder-tunable up to `KP_MAX=1500`, `KI_MAX=50`, `KD_MAX=100`) |
| `FAST_AVERAGE_SIZE` / `FAST_AVERAGE_TRIM` | 15 / 2 | PID-input window: discard the 2 lowest and 2 highest samples, average the remaining 11 |
| `INPUT_ALPHA` | 0.95 | EMA weight on the new trimmed fast sample (`y = INPUT_ALPHA * x + (1 - INPUT_ALPHA) * y_prev`) |
| `SLOW_AVERAGE_SIZE` / `SLOW_SAMPLE_INTERVAL_MS` | 10 / 10 ms | Rolling average ahead of the anti-dive reference, pushed into the slow buffer at 100 Hz |
| `N_SLOW` / `ALPHA_SLOW` | 200 / 0.8 | Anti-dive reference length and slow EMA |
| `ANTI_DIVE_THRESHOLD_MIN` / `ANTI_DIVE_THRESHOLD_RATIO` | 5 V / 5 % | Activation when fast voltage exceeds the slow reference by `max(5 V, 5 % of setpoint)`, held for `ANTI_DIVE_CONFIRM_MS` (100 ms) |
| `SPIKE_HOLD_RETURN_MS` | 30 ms | Resume PID with cleared history after the spike condition stays clear for this long |
| `RETURN_THRESHOLD` | 3 V | Anti-dive release when fast voltage is at or below the slow voltage captured at activation, plus 3 V |
| `MAX_ANTI_DIVE_DURATION` | 1000 ms | Maximum time allowed for lift motion. A persistent voltage rise keeps PID descent inhibited. |
| `ANTI_DIVE_RETURN_CONFIRM_MS` / `ANTI_DIVE_ARC_OFF_CONFIRM_MS` | 30 ms / 300 ms | Clear the descent inhibit after a sustained return below the captured voltage limit or a confirmed end of the cut. In voltage-only mode a saturated ADC cannot establish that the arc is off. |
| `Z_RELAY_SETTLE_MS` | 20 ms | Z relay settling allowance. Verify contact timing on the installed relay module. |
| `ANTI_DIVE_LIFT_SPEED / _ACCEL` | 5000 / 20000 | Emergency lift motion envelope (faster than PID) |
| `STEPPER_DEADZONE` | 1 V | PID dead zone |

**THC timing model** combines plasma stabilization, THC_OFF re-stabilization, confirmed XY motion, and a fixed post-motion delay before PID engagement.

## Bench testing & first-cut checklist

The anti-dive lift trusts that positive Z steps move the torch **up**. Before any cut on real material, verify this on the bench:

1. Disconnect the plasma source. Use low-voltage simulated inputs. Enable with D10 LOW and permit THC with D11 HIGH. The default build derives arc presence from A0. For a build with `ARC_OK_PIN=1`, also assert D12 LOW.
2. With the default divisor (81.7) and correction factor (1.00), feed A0 about 1.35 V relative to board ground to simulate 110 V. Start with X/Y motion stopped. Confirm the THC leaves Z with the CNC, including when the speed threshold is set to zero.
3. Feed D2 with 5 kHz of X step pulses. At the default 200 steps/mm this represents 1500 mm/min, above the default enable threshold of 1040 mm/min. Send `STATUS` and wait for `THC_ACTIVE`. Use small changes within the anti-dive threshold to verify that low voltage commands upward correction and high voltage commands downward correction. The PID now uses measured elapsed time. Revalidate saved gains and the response to a small input change before permitting larger corrections.
4. With `DEBUG` enabled, briefly raise the simulated voltage from 110 V to 120 V for 50 ms, then restore 110 V. Test during the first 2 s of continuous THC activation and again after that interval. Check for `SPIKE_HOLD start` and `SPIKE_HOLD end` with the same Z step count, no lift and no STEP pulses during the hold.
5. After 2 s of continuous THC activation at the setpoint, raise the simulated voltage from 110 V to 130 V and hold it. Verify the first lift step is upward and compare measured travel with `ANTI_DIVE_LIFT_MM`. After the 1 s lift deadline, verify `ANTI_DIVE_HOLD` and no descending STEP train. Bring voltage back to the original reference to release.
6. Repeat and deassert D11 during the lift. Observe D6 (STEP), D9/D13 (relay commands) and the driver-side signals. Confirm no further THC steps after the firmware sees the inhibit and that the contacts have settled before the first step on reacquisition. Repeat with D10 disabled.
7. Run a simulated cut with the LCD unavailable. Check the STEP train and monitor the peak loop and PID intervals with `DEBUG`. Restore the LCD connection and verify the full image returns. If the panel loses its contents while the backpack continues to acknowledge writes, the one-minute periodic resynchronization restores the page. A two-second encoder-button hold or `LCD_RESET` requests immediate recovery. A short press continues to change screens.
8. With the plasma disconnected and Z inhibited by D10 HIGH, run 5 kHz pulses on D2 and D3 together for at least 100 s. At 200 steps/mm on each axis, expect about 2121 mm/min after the first full speed sample. This crosses a wrap of the 48 MHz CPU cycle counter used for X/Y debounce. Check that speed stays steady and that no `# loop` report shows `max_us` or `max_pid_gap_us` near 4294967296. Those values indicate a backward timestamp.

If any direction is wrong, set `-D Z_DIR_INVERT=1` in `platformio.ini`, rebuild, re-flash. Both PID and lift will correct in one shot.

A polarity-inverted anti-dive doesn't just fail to help — it actively drives the torch **into** the cut piece. Don't skip this check.

## Serial logging

Serial output is gated by the `DEBUG` command (toggle). Two kinds of lines are emitted:

- **Periodic status** (one line per `LOG_INTERVAL`):
  ```
  t=162412 st=THC_ACTIVE v=121.2/120.9 tgt=122.0 out=+0 spd=590 z=+1 ad=off
  ```
  `t` = ms since boot · `st` = state label · `v` = fast/slow voltage · `tgt` = setpoint ·
  `out` = PID output in steps/s · `spd` = torch speed · `z` = Z step position ·
  `ad` = anti-dive flag.

- **Edge-triggered events** on every real state transition:
  ```
  EV: t=159926 plasma stabilized (v=137.3V)
  EV: t=162104 THC_SIG asserted
  EV: t=162404 THC re-stab delay DONE
  EV: t=162404 THC active (v=120.7 tgt=122.0)
  EV: t=176705 THC inactive reason=THC_SIG_LOW
  EV: t=180908 anti-dive TRIGGERED fast=128.5 slow=118.2 drop=+10.3V
  ```

`SPIKE_HOLD` begins when the filtered fast voltage exceeds both the setpoint and the slow reference plus the anti-dive threshold. At a 140 V setpoint the threshold is 7 V above the reference. The controller stops at the step reached on detection. It freezes the slow reference once converged and keeps the relays until a gate closes. The lift still requires 2 s of continuous authorization, a converged reference and 100 ms of excess voltage after arming. `DEBUG` logs both hold edges even between status lines. An end event can also indicate a transition to a lift or loss of authorization.

Use `STATUS` for the inhibit reason. `WDT_FAULT` and `ADC_INVALID` inhibit Z. `WAIT_RELAY` covers the interval between a grant request and settled ownership. `ANTI_DIVE_HOLD` indicates that the lift deadline elapsed while voltage was still high. In debug mode, loop statistics include `max_us` and `max_pid_gap_us` over each ten-second window.

Send commands terminated by LF or CRLF. Commands are case-insensitive.

| Command | Action |
|---|---|
| `STATUS` | Read a snapshot including LCD readiness, NACKs, timeouts, Z ownership and whether anti-dive still requires a voltage return. |
| `DEBUG` | Toggle periodic and event logs. Output is buffered and complete lines can be dropped if the host stops reading. |
| `LCD_RESET` | Resynchronize the LCD and repaint the current screen in the background. |
| `RESET_EEPROM` | Reset all seven settings when idle with a working watchdog, a valid ADC reading and the arc off. During a cut or a fault, the command returns a refusal and keeps the settings. |
| `HELP` | List commands. |

### Settings on upgrade

The v2.5.2-and-later legacy EEPROM format (marker 0xAB at address 40) has no unit marker for cut speed. Boards still on the overlapping v2.5.1-or-earlier layout start from firmware defaults. On first upgrade, a nonzero legacy speed takes the default for the current build. Zero remains zero. Re-enter the actual cutting speed before the bench test. Valid setpoint, voltage correction, threshold ratio and PID gains are migrated. Subsequent metric/imperial changes convert the stored speed through mm/min. Keep the controller powered after ending the cut to allow the deferred save.

The calibration screen shows the uncorrected voltage (`B`) and a live preview with the edited factor (`A`). Leaving the screen queues the factor until the arc is off, the ADC is valid and the anti-dive latch has cleared. The current cut continues with its original calibration.

### Regression tests

Build `uno_r4_minima` first so PlatformIO installs AccelStepper. Run `python test/run_host.py` from the repository root with a C++17 host compiler (GCC, Clang or MSVC). The suites use simulated inputs, clocks, LCD bus and flash. Board-level timing, relay contacts, electromagnetic interference and motor travel require the bench procedure above.

## Dependencies

PlatformIO installs [AccelStepper](https://www.airspayce.com/mikem/arduino/AccelStepper/). The Uno R4 Arduino core provides GPIO, EEPROM emulation, USB serial and WDT.

## Premium Documentation

Hardware setup, tuning, and CNC integration are covered in the [premium documentation](https://shop.aplasma.fr/b/zClKk).

## License

Smart THC is licensed under the [GNU General Public License v3 (GPL v3)](LICENSE). You are free to use, modify, and distribute the code, provided all derivative works are also licensed under GPL v3.

## Contact

Questions or feedback? Open an issue on [GitHub Issues](https://github.com/guiguijke/SmartTHC/issues) or join the [Discord](https://discord.gg/Z9JJdjPDb4) server.

---

**Acknowledgments**: Thanks to the authors of `LiquidCrystal_I2C`, `AccelStepper`, and `ArduPID` for their excellent libraries.
