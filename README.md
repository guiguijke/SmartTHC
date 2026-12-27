# Smart THC

Website: [https://smartthc.net/](https://smartthc.net/)

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="./SmartTHC_LOGO_PNG.png">
  <source media="(prefers-color-scheme: light)" srcset="./SmartTHC_LOGO_LIGHT_PNG.png">
  <img alt="Smart THC Logo" src="./SmartTHC_LOGO_PNG.png" width="600">
</picture>

**Smart THC** is an open-source Arduino-based Torch Height Controller (THC) for CNC plasma cutting machines. It dynamically adjusts torch height based on plasma arc voltage using PID control, delivering clean and accurate cuts. Features a user-friendly LCD interface, real-time parameter tuning via rotary encoder, and robust protection mechanisms.

Licensed under the [GNU General Public License v3 (GPL v3)](#license).

**Operator guide** · [Check Z direction](#quick-z-direction-check) · [First-cut checklist](#full-control-checks-before-cutting) · [Serial commands](#serial-logging) · [Recover the LCD](#recover-a-frozen-lcd) · [Save or reset settings](#adjust-and-save-settings)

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
| **SerialCommand** | Serial commands, Z direction test, status snapshots and debug logs |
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

Prebuilt metric and imperial images for the **Uno R4 Minima** are available on the [GitHub releases page](https://github.com/guiguijke/SmartTHC/releases). Check the hardware defaults and SHA-256 values in the release notes. If your wiring, divider or steps per mm differ, build from source with the matching settings.

1. **Clone the repository**:
   ```bash
   git clone https://github.com/guiguijke/SmartTHC.git
   ```

2. **Open in VS Code** with the [PlatformIO extension](https://platformio.org/install/ide?install=vscode). PlatformIO will auto-detect `platformio.ini` and install dependencies.

3. **Configure the machine before uploading.** Check the pins in `src/Config.h` and the [build flags](#build-flag-overrides-platformioini) in `platformio.ini`. Match the voltage divider, Z drive and steps per mm to the hardware.

4. **Build and upload** from the project directory with the plasma disconnected and the CNC idle. For imperial units, use `uno_r4_minima_imperial` in both commands.
   ```bash
   pio run -e uno_r4_minima
   pio run -e uno_r4_minima -t upload
   ```

5. Run the [quick Z direction check](#quick-z-direction-check), then the [full bench checks](#full-control-checks-before-cutting) before cutting.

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

### Quick Z direction check

Firmware 2.9.0 adds `TEST_Z_UP` to check which way the torch moves. No arc simulator or X/Y pulse generator is needed.

1. **Disconnect the plasma source and keep the CNC idle.** SmartTHC cannot detect CNC Z commands. Check the drive calibration and leave ample clearance **above and below** the torch. Reversed wiring can move it down. Keep the machine stop within reach.
2. **Connect over USB.** Run `pio device monitor` from the project directory, or select the board's port in a serial monitor at **115200 baud** with LF or CRLF. Wait through the 3 s startup delay. Send `STATUS` to check the installed version (`firmware_version=2.9.0` for this release). Send `HELP` and check that it lists `TEST_Z_UP`.
3. **Prepare the inputs.** Keep A0 at zero, D10 (ENABLE) LOW and D11 (THC_OFF) HIGH. With `ARC_OK_PIN=1`, keep D12 HIGH for arc absent. Leave X/Y still for at least one second. Mark or measure the starting height.
4. **Send `TEST_Z_UP` once** as a complete line, with no arguments. Watch the torch. It should rise **5 mm** at up to 2 mm/s, then stay there. To cancel, release ENABLE (D10 HIGH), set D11 LOW or send `STOP`. The serial command only cancels this test. Use the machine's emergency stop for an emergency.

With debug logging off, a completed test produces these two replies.

```text
TEST_Z_UP ACCEPTED +5 mm
TEST_Z_UP DONE
```

**Check the actual motion.** `DONE` confirms that SmartTHC issued the steps. There is no position feedback or automatic return. Both builds command 5 mm (250 pulses at 50 steps/mm). Each new accepted test adds another move.

- **Downward travel** — toggle `Z_DIR_INVERT` between 0 and 1 in `platformio.ini`. This changes direction for the test, PID and anti-dive together.
- **Incorrect distance** — compare `STEPS_PER_MM_Z` with the driver's microstepping, motor and screw lead. For example, a direct 1.8° motor on an 8 mm lead screw needs 50 steps/mm at half step and 200 at 1/8 step.
- **After a change** — [rebuild and upload](#installation), check clearance again and repeat the test. Leave the PID gains unchanged for this check.

**Before resuming CNC operation**, disable the THC with D10 HIGH and confirm `z_owned=no` in `STATUS`. Restore the CNC's Z reference using your machine's homing or touch-off procedure, including after a partial move. The CNC does not count SmartTHC's test steps.

#### If the test does not finish

`REFUSED` means the request did not start. `ABORTED` means the test ended early and the torch may have moved. For example, sending `STOP` during the test gives `TEST_Z_UP ABORTED STOP`. If a reply is missing, check the torch and send `STATUS` before considering another move.

| Reason | What to check |
|---|---|
| `ENABLE` / `THC_OFF` | D10 must be LOW. D11 must stay HIGH through the 300 ms re-enable delay. |
| `ARC` / `ADC` | Check A0 and the optional D12 input. Wait for `adc_valid=yes` with the simulated voltage at zero. |
| `XY_MOTION` | Even one X/Y edge inhibits the test. Stop pulses on D2 and D3 and check for noise. |
| `BUSY` | Check `state`, `z_owned` and `anti_dive_return_required`. A second request is never queued. |
| `STALE` | A gap of 2 s or more before LF expired the line. Use send-on-enter mode. |
| `TX_BUSY` | Let the monitor drain the output. Turn off `DEBUG` if enabled. |
| `WDT` / `TIMEOUT` | Check `watchdog_ready` and timing logs. The test stops after 5 s if incomplete. Investigate before retrying. |
| `POSITION` | The requested move would overflow the internal step counter. Stop and investigate `z_pos` before further motion. |

### Full control checks before cutting

Keep the plasma disconnected throughout these checks. Use low-voltage simulated inputs and allow room for Z travel. **Stop if a direction is wrong.** An inverted anti-dive lift can drive the torch into the workpiece.

#### Regulation and inhibits

- [ ] **Stationary machine.** Set D10 LOW and D11 HIGH. The default build derives arc presence from A0. With `ARC_OK_PIN=1`, also assert D12 LOW for this simulation. At the default divider ratio of 81.7 and correction factor of 1.00, about 1.35 V on A0 relative to board ground represents 110 V. With X/Y stopped, confirm `z_owned=no` even with the speed threshold at zero. Restore the operating threshold.
- [ ] **Motion gate.** Feed D2 with 5 kHz of X step pulses. At 200 steps/mm this represents 1500 mm/min, above the default enable threshold of 1040 mm/min. Send `STATUS` and wait for `state=THC_ACTIVE`.
- [ ] **PID direction.** Make small changes beyond the 1 V dead zone but below the anti-dive threshold. Voltage below the setpoint should move Z up, voltage above should move it down. The PID uses measured elapsed time. Verify the response with your saved gains before permitting larger corrections.

#### Spikes and anti-dive

- [ ] **Brief spike.** Enable `DEBUG`. Raise simulated voltage from 110 V to 120 V for 50 ms, then restore 110 V. Test during the first 2 s of continuous THC activation and again afterward. Look for `SPIKE_HOLD start` and `SPIKE_HOLD end` with the same Z step count. Verify no STEP pulses or lift during the hold.
- [ ] **Sustained rise.** After 2 s of continuous THC activation at the setpoint, raise the simulated voltage from 110 V to 130 V and hold it. Verify the first lift step is upward and compare travel with `ANTI_DIVE_LIFT_MM`. After the 1 s lift deadline, expect `ANTI_DIVE_HOLD` and no descending STEP train. Restore the original voltage to release the hold.
- [ ] **Relay handover.** Repeat the lift and set D11 LOW during motion. Observe D6 (STEP), D9/D13 (relay commands) and driver-side signals. Confirm no further THC steps after the firmware sees the inhibit. On reacquisition, verify the contacts settle before the first step. Repeat with D10 HIGH.

#### Display and timing

- [ ] **LCD unavailable.** Simulate a cut with the LCD unavailable. Check the STEP train and peak loop and PID intervals using `DEBUG`. Restore the LCD connection and verify the full image returns. Test [manual LCD recovery](#recover-a-frozen-lcd).
- [ ] **X/Y timing.** Inhibit Z with D10 HIGH. Feed 5 kHz pulses to D2 and D3 together for at least 100 s to cross a wrap of the 48 MHz debounce counter. At 200 steps/mm on each axis, expect about 2121 mm/min after the first full speed sample. Verify steady speed and check that no `# loop` report shows `max_us` or `max_pid_gap_us` near 4294967296. Those values indicate a backward timestamp.

## Serial logging

Open `pio device monitor` over USB. To select a port explicitly, use `pio device monitor --port COM3 --baud 115200` with your board's port. Commands are case-insensitive and end with LF or CRLF. Replies work with debug logging off.

| Command | Action |
|---|---|
| `HELP` | List available commands. |
| `STATUS` | Read the firmware version, current state, voltages, speed, Z ownership and LCD diagnostics. |
| `DEBUG` | Toggle periodic readings, events and timing reports. |
| `LCD_RESET` | Resynchronize the LCD and repaint the current screen in the background. |
| `TEST_Z_UP` | [Check Z direction](#quick-z-direction-check) with the plasma disconnected and CNC idle. |
| `STOP` | Cancel only the active Z bench test. Leaves CNC and cutting control unaffected. |
| `RESET_EEPROM` | [Restore all seven settings](#adjust-and-save-settings) to firmware defaults when idle. |

### Diagnose Z motion

1. Send `STATUS`. Check `firmware_version`, then read `state` for the first unmet condition or current mode. `z_owned=yes` means the firmware has allowed time for the relays to settle. During `Z_TEST`, ownership can be granted while `thc_active=no`.
2. Compare the state with the expected machine inputs.

| State | Interpretation |
|---|---|
| `WDT_FAULT` / `ADC_INVALID` | Watchdog unavailable or voltage reading invalid. Z is inhibited. |
| `Z_TEST` | The Z direction check is in progress. Send `STOP` to cancel the test. |
| `PLASMA_OFF` / `WAIT_STAB` / `ARC_LOST` | Check the arc signal and `fast_v`. Allow 750 ms for stabilization. `PLASMA_OFF` is expected at idle. |
| `THC_SIG_OFF` / `ENABLE_OFF` / `WAIT_RESTAB` | Check D11, D10 and the re-enable delay. |
| `WAIT_SPEED` / `WAIT_MOTION` | Compare `speed` with the configured threshold. Sustained X/Y motion is required. |
| `WAIT_RELAY` / `THC_ACTIVE` | Relay handover in progress or regulation active. |
| `SPIKE_HOLD` | A voltage spike paused motion. Check the fast and slow voltages in the event log. |
| `ANTI_DIVE` / `ANTI_DIVE_HOLD` | Lift requested or Z held while waiting for voltage recovery. Check `anti_dive_return_required`. |

For intermittent issues, send `DEBUG` once, capture the event and send `DEBUG` again to stop logging. Expect a snapshot every 150 ms, event lines between samples and a `# loop` report every 10 s.

```text
EV: t=162404 THC active (v=120.7 tgt=122.0)
t=162412 st=THC_ACTIVE v=121.2/120.9 tgt=122.0 out=+0 spd=1500 z=+1 ad=off
EV: t=176705 THC inactive reason=THC_SIG_OFF
```

Read `t` in milliseconds since boot, `st` as the state, `v` as fast/slow voltage and `tgt` as the setpoint. `out` is PID output in steps/s, `spd` is X/Y speed, `z` is the commanded Z step count and `ad` shows anti-dive status. Compare `max_us` and `max_pid_gap_us` across ten-second windows. If `serial_dropped_lines` increases in `STATUS`, the monitor may have missed complete lines.

`SPIKE_HOLD` begins when fast voltage exceeds both the setpoint and the slow reference plus the anti-dive threshold (7 V at a 140 V setpoint). The controller holds Z, freezes the slow reference once converged and keeps the relays until a gate closes. The lift still requires 2 s of continuous authorization, a converged reference and 100 ms of excess voltage after arming. A hold end event can also signal a lift or loss of authorization.

### Recover a frozen LCD

1. Send `STATUS` and record `lcd_ready`, `lcd_nacks`, `lcd_timeouts` and `lcd_resyncs`.
2. Hold the encoder button for 2 s or send `LCD_RESET`. Both actions redraw the current page in the background. Only the serial command replies with `LCD resync requested`.
3. Confirm that the display updates again and compare a second `STATUS` with the first. Rising NACK or timeout counts indicate I²C communication errors. Even if the adapter keeps acknowledging writes, the firmware refreshes the panel every minute. `lcd_periodic_refreshes` counts these refreshes.

### Adjust and save settings

Short-press the encoder to advance one screen. Turn it to change the displayed value. Starting from the main screen, the seven settings are `Set V`, `V Corr`, `CutSpd`, `Spd Ths`, `PID Kp`, `PID Ki` and `PID Kd`. Record your working values before changing them.

- **Voltage calibration.** On `V Corr`, `B` shows the uncorrected voltage and `A` previews the edited factor. Short-press to leave the screen and queue the change. The current cut keeps its original calibration. Look for `Voltage calibration applied` when idle.
- **Saving.** Other adjustments take effect immediately. The firmware saves automatically with the arc off, a valid ADC reading, anti-dive recovery cleared and no Z test running. Write attempts are spaced at least 1 s apart. Leave power on for a few seconds under these conditions, then verify the values on the next startup.
- **Factory settings.** With the machine idle and the watchdog ready, send `RESET_EEPROM` only if you intend to replace all seven values, including your PID gains. Expect `Defaults applied; EEPROM save pending`. Allow time for the save and recheck the operating settings before cutting. A refused reset keeps the existing values.

### Settings on upgrade

The v2.5.2-and-later legacy EEPROM format (marker 0xAB at address 40) has no unit marker for cut speed. Boards still on the overlapping v2.5.1-or-earlier layout start from firmware defaults. On first upgrade, a nonzero legacy speed takes the default for the current build. Zero remains zero. Re-enter the actual cutting speed before the bench test. Valid setpoint, voltage correction, threshold ratio and PID gains are migrated. Subsequent metric/imperial changes convert the stored speed through mm/min.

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
