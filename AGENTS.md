# SmartTHC — Agent Guide

This document is written for AI coding agents. It assumes no prior knowledge of the project. All comments, documentation, and identifiers in the codebase are in English.

---

## Project overview

SmartTHC is an open-source **Torch Height Controller (THC)** for CNC plasma cutting machines. It runs on an **Arduino Uno R4 Minima** (Renesas RA4M1 / ARM Cortex-M4) and uses a PID loop on the plasma arc voltage to command a Z-axis stepper motor, keeping the torch at the correct height during a cut.

Key features:

- 1 kHz PID control loop
- Dual voltage filtering: fast EMA (PID input) + slow 200-sample average (anti-dive reference)
- Explicit anti-dive Z-lift when arc voltage spikes (e.g. crossing a void or a previously cut path)
- Motion-gated THC activation to avoid triggering during the pierce phase
- THC_OFF re-stabilization delay
- Watchdog Timer (WDT) for EMI-induced hang recovery
- 16x2 I2C LCD menu with KY-040 rotary encoder
- Persistent EEPROM parameter storage with deferred writes
- Compile-time metric/imperial unit selection
- Structured `key=value` serial logging and case-insensitive commands

License: **GNU General Public License v3 (GPL v3)**. Any modifications or derivative works must remain under GPL v3.

---

## Technology stack

- **Build system:** PlatformIO Core / PlatformIO IDE for VS Code
- **Target platform:** `renesas-ra` (Arduino Uno R4 Minima)
- **Framework:** Arduino (Arduino Renesas UNO core, `framework-arduinorenesas-uno`)
- **Language:** C++ (Arduino), compiled as `gnu++17` / `gnu11`
- **MCU:** Renesas RA4M1 (ARM Cortex-M4 @ 48 MHz, hardware FPU)
- **External libraries (managed by PlatformIO):**
  - `waspinator/AccelStepper @ ^1.64`
- **System libraries used:** `EEPROM`, `WDT` (Arduino Uno R4 WDT library)

---

## Repository layout

```text
.
├── platformio.ini          # Build environments, monitor settings, build flags
├── README.md               # Human-facing project documentation
├── CHANGELOG.md            # Release history
├── AGENTS.md               # This file: guidance for AI coding agents
├── LICENSE                 # GPL v3 license
├── include/                # Intentionally unused (generic PlatformIO template README)
├── lib/                    # Intentionally unused (generic PlatformIO template README)
├── src/                    # All application source
│   ├── Config.h            # Pins, constants, defaults, parameter limits
│   ├── main.cpp            # Setup, main loop, orchestration
│   ├── THCController.h/cpp # Voltage reading, filtering, PID, anti-dive, motor control
│   ├── DisplayManager.h/cpp# 16x2 I2C LCD menu and status icons
│   ├── EncoderManager.h/cpp# KY-040 rotary encoder + button debounce
│   ├── SpeedMonitor.h/cpp  # X/Y step-pulse interrupts, speed, motion-gate logic
│   ├── EEPROMManager.h/cpp # Parameter persistence with deferred writes
│   └── SerialCommand.h/cpp # Serial CLI, status logging, event stream
└── test/
    ├── run_host.py         # C++17 host regression runner
    ├── host/               # Hardware simulations and regression suites
    ├── README              # Test instructions
    └── main copy.cpp       # Legacy monolithic version (reference snapshot, not a test)
```

`test/main copy.cpp` is a pre-refactor, single-file snapshot. It is **not** an automated unit test and is **not** built by PlatformIO test commands. Do not modify it unintentionally.

---

## Build and test commands

> Note: `pio` (PlatformIO Core) is required. If it is not installed, follow the [PlatformIO installation guide](https://platformio.org/install).

### Build

```bash
# Default environment — metric units
pio run -e uno_r4_minima

# Imperial units (IPM)
pio run -e uno_r4_minima_imperial

# Raspberry Pi cross-compilation environments (custom toolchain path)
pio run -e uno_r4_minima_RPi
pio run -e uno_r4_minima_RPi_imperial
```

The default environment is `uno_r4_minima` (see `default_envs` in `platformio.ini`).

### Upload / flash

```bash
# Flash the default build to a connected Arduino Uno R4 Minima
pio run -e uno_r4_minima -t upload
```

The Uno R4 Minima uses a **DFU bootloader**. `setup()` intentionally waits **3 seconds** before arming the watchdog so the host has a stable window to complete the 1200-baud touch + `dfu-util` transfer. See `CHANGELOG.md` and `src/main.cpp` for details.

### Serial monitor

```bash
# Default port (auto-detect)
pio device monitor

# Explicit port example (Windows)
pio device monitor --port COM3 --baud 115200
```

Serial settings are already configured in `platformio.ini`:

- Baud: `115200`
- Filter: `send_on_enter`
- End-of-line: `LF`
- Echo: `yes`

### Testing

Run `python test/run_host.py` after building the default target to install AccelStepper. See `test/README` for the host environments and the project README for the physical bench procedure.

---

## Configuration

### Hardware constants (build flags in `platformio.ini`)

These are exposed as `-D` build flags so they can be changed without editing source code:

| Flag | Default | Description |
|------|---------|-------------|
| `STEPS_PER_MM_X` | `200.0` | X-axis steps per mm |
| `STEPS_PER_MM_Y` | `200.0` | Y-axis steps per mm |
| `STEPS_PER_MM_Z` | `50.0` | Z-axis steps per mm (half-step, 1.8° motor, direct 8 mm lead; 1/8 step requires 200 steps/mm) |
| `ANTI_DIVE_LIFT_MM` | `3.0` | Emergency Z retract height when anti-dive triggers |
| `Z_DIR_INVERT` | `0` | Set to `1` to invert the DIR pin if the Z stepper moves the wrong way on bench test |
| `DEFAULT_VOLTAGEDIVIDER` | `81.7` | Plasma voltage attenuation ratio applied to the ADC reading |
| `USE_IMPERIAL` | `0` | `1` = imperial units (IPM/inches) |

There are also three commented-out, **safety-critical** overrides in `platformio.ini`:

- `STEPPER_MAX_SPEED`
- `STEPPER_ACCELERATION`
- `MAX_CUT_SPEED`

Do not uncomment them unless you are prepared to re-tune the PID gains from scratch. They are tightly coupled to `KP / KI / KD`.

### Firmware constants (`src/Config.h`)

- Pin assignments for the Uno R4 Minima
- Timing intervals (PID at 1 kHz, display at 250 ms, speed at 50 ms, serial log at 150 ms)
- Default PID coefficients (`Kp=30.0`, `Ki=7.5`, `Kd=2.0`)
- Anti-dive thresholds and motion-gate delays
- Parameter limits (`SETPOINT_MIN/MAX`, `KP_MAX`, etc.)

Avoid magic numbers outside `Config.h`. Any `#define` constants are `UPPER_CASE`; runtime constants are usually `camelCase` or `UPPER_CASE` where they are global fixed values.

---

## Architecture and module divisions

The firmware is **modular object-oriented C++** orchestrated by `src/main.cpp`.

### Main loop order (`src/main.cpp`)

1. Refresh the watchdog.
2. Update the rotary encoder and detect button clicks.
3. Handle screen transitions (8-screen menu).
4. Apply parameter adjustments from encoder deltas.
5. Update the speed monitor.
6. Run the THC/PID update at 1 kHz.
7. Pump the stepper motor (`runMotor()`).
8. Render the desired LCD contents every 250 ms and service one bus phase per loop.
9. Process serial commands and log status.
10. Flush deferred EEPROM writes when the voltage measurement is valid and the arc is off.
11. Track loop execution time and emit stats every 10 s.

### Modules

| Module | File(s) | Responsibility |
|--------|---------|----------------|
| `THCController` | `src/THCController.h/cpp` | ADC voltage reading, dual filtering, PID compute, anti-dive detection, Z stepper commands, THC gating chain |
| `DisplayManager` | `src/DisplayManager.h/cpp` | 16x2 I2C LCD, 8-screen menu, status icons, blinking anti-dive message, selective redraw to reduce flicker |
| `EncoderManager` | `src/EncoderManager.h/cpp` | KY-040 rotary encoder decoding, button state-machine debounce, click lockout during rotation |
| `SpeedMonitor` | `src/SpeedMonitor.h/cpp` | X/Y step-pulse ISRs, torch speed calculation, hysteresis-based motion detection, cut-motion gate |
| `EEPROMManager` | `src/EEPROMManager.h/cpp` | Load/save 7 tunable parameters, validation, deferred writes (1 s batching) to reduce flash wear |
| `SerialCommand` | `src/SerialCommand.h/cpp` | 115200 serial CLI, bench test, diagnostics, LCD recovery and settings reset, structured `key=value` logging, edge-triggered event stream |
| `Config` | `src/Config.h` | All pin definitions, timing intervals, default PID coefficients, thresholds — no magic numbers elsewhere |

### THC gating chain

The serial `state` field identifies the first unmet condition or the active control mode. See `SerialCommand::currentStateLabel()` and the bench procedure in `README.md`. `WAIT_RELAY` covers the mechanical settling interval. `SPIKE_HOLD` freezes Z during a voltage spike. `ANTI_DIVE_HOLD` signals a held Z after a persistent voltage rise. In `Z_TEST`, the bench move can own the relays while PID control remains inactive.

---

## Code style guidelines

Follow the existing style. Do not introduce new conventions without a good reason.

- **Classes:** `PascalCase` (`THCController`, `DisplayManager`)
- **Methods and variables:** `camelCase` (`currentScreen`, `lastPidTime`)
- **Constants / macros:** `UPPER_CASE` (`PID_INTERVAL_US`, `SETPOINT_MIN`)
- **Comments and documentation:** English
- **Indentation:** 4 spaces
- **Braces:** K&R-style opening brace on the same line
- **No `delay()` in the main loop.** The only permitted blocking delay is the 3 s DFU boot window in `setup()`.
- Keep code **non-blocking** and **interrupt-safe**:
  - Use `noInterrupts()` / `interrupts()` around reads/writes to volatile ISR-shared counters.
  - Keep ISRs short (they only increment counters and timestamps).
- Centralize constants in `src/Config.h` or `platformio.ini` build flags.
- Prefer explicit state machines over implicit state flags.
- Memory-conscious patterns: circular buffers, cached LCD values, deferred EEPROM writes to minimize flash wear.

---

## Testing instructions

Run the host regression suites and verify the target hardware:

1. **Build all relevant environments:**
   ```bash
   pio run -e uno_r4_minima
   pio run -e uno_r4_minima_imperial
   ```
2. **Check compiler warnings.** The project should build cleanly. Resolve warnings rather than suppressing them without cause.
3. **Hardware-in-the-loop bench test** before any real cut:
   - Start with the [quick Z direction check](README.md#quick-z-direction-check). Disconnect the plasma source, keep the CNC idle and provide clearance in both directions. Use A0 at zero, D10 LOW, D11 HIGH and D12 HIGH if fitted. After startup, send `TEST_Z_UP` once. Verify 5 mm of upward travel and restore the CNC Z reference. Then proceed to the simulated cut below.
   - Tie `ENABLE` LOW and `THC_OFF` HIGH. If `ARC_OK_PIN=1`, assert D12 LOW. The standard build derives arc presence from A0.
   - Feed `STEP_X` / `STEP_Y` with a function generator or pulse source.
   - Use a low-voltage source on A0 and the configured divider ratio to simulate arc voltage with the plasma disconnected.
   - Send `STATUS` and `DEBUG` over serial; confirm `state=THC_ACTIVE` when all gates clear.
   - Verify Z direction: voltage **below** setpoint → Z moves **up**; voltage **above** setpoint → Z moves **down**.
   - Verify anti-dive: jump voltage high → Z lifts by `ANTI_DIVE_LIFT_MM`.
   - If any direction is wrong, change `-D Z_DIR_INVERT=1` in `platformio.ini` and re-flash.

Do **not** test on real material until bench polarity has been confirmed. An inverted anti-dive actively drives the torch into the workpiece.

---

## Deployment / flashing

1. Build the desired environment.
2. Connect the Uno R4 Minima via USB.
3. Run `pio run -e uno_r4_minima -t upload`.
4. Open `pio device monitor` to interact with the serial CLI.

### Serial commands

Commands are case-insensitive. Unknown commands echo back a hint.

| Command | Description |
|---------|-------------|
| `DEBUG` | Toggle periodic `key=value` status lines and edge-triggered `EV:` events |
| `STATUS` | Print an immediate `key=value` status snapshot |
| `LCD_RESET` | Reinitialize the display cooperatively and restore its current contents |
| `TEST_Z_UP` | Request one 5 mm upward bench move with plasma disconnected and CNC idle |
| `STOP` | Cancel only the active Z bench test |
| `RESET_EEPROM` | Restore tunable parameters to firmware defaults while idle |
| `HELP` | List commands |

---

## Safety considerations

This firmware controls a **plasma cutting machine** and a **high-current arc**. Treat every change as safety-critical.

- **Z polarity is the most dangerous configuration error.** A wrong sign causes the anti-dive lift to become a dive into the cut piece. Always verify on the bench first.
- **Do not change `STEPPER_MAX_SPEED`, `STEPPER_ACCELERATION`, or `MAX_CUT_SPEED`** without re-tuning PID from scratch. The defaults are coupled to the gains and are intentionally aggressive.
- **The WDT timeout is 5.5 s** (near the library maximum). A boot delay of 3 s precedes watchdog arming to allow re-flashing.
- **EEPROM writes are spaced by at least 1 s and deferred through the cut.** Keep power applied after the arc turns off to allow a pending change to persist.
- **Anti-dive uses an aggressive motion envelope** (`ANTI_DIVE_LIFT_SPEED=5000`, `ANTI_DIVE_LIFT_ACCEL=20000`). The lift height is configurable via `ANTI_DIVE_LIFT_MM`; do not reduce speed/accel without careful testing.
- All digital inputs related to plasma/THC gating use active levels documented in `Config.h`:
  - `PLASMA_PIN` LOW = arc OK
  - `ENABLE_PIN` LOW = THC enabled (pull-up input)
  - `THC_OFF_PIN` HIGH = THC allowed / signal active

---

## Updating premium documentation

When updating `Premium_Documentation/Premium Doc vX.Y.Z.html` to match a new firmware release:

1. **Keep the previous edition intact.** Copy it to a new file named after the target firmware version (e.g. `Premium Doc v2.4.0.html`) and perform all edits on the copy.
2. **Use the code as the source of truth.** Cross-check `CHANGELOG.md`, `README.md`, `src/Config.h`, and the relevant `src/*.cpp/.h` modules for accurate defaults, thresholds, timing, and behavior.
3. **Update version metadata everywhere.** Sync the `<title>`, sidebar version badge, hero subtitle/footer, and the "tracks firmware" footer line.
4. **Synchronize affected content sections.** Typical areas that change between releases are: Features, Anti-dive, Serial monitoring, LCD screens, Build-flag reference, Bench testing, and the Changelog table.
5. **Preserve structure and images.** Do not reorganize sections or replace image references unless explicitly requested. If the user mentions images are still "à dessin" / to be drawn, leave the `<img>` tags and captions as-is.
6. **Validate the result.** Run a quick well-formedness check on the new HTML file (balanced tags, no broken escapes) before considering the task done.

---

## Notes for AI agents

- `Config.h` is the single source of truth for pins, defaults, and limits. When asked to make a value tunable, prefer adding it there or exposing it as a `platformio.ini` build flag.
- `main.cpp` is thin. Business logic belongs in the appropriate module class.
- If modifying the THC gating chain, update both `THCController::updateTHCState()` and `SerialCommand::currentStateLabel()` so the serial diagnostics stay accurate.
- If adding a new serial command, follow the existing case-insensitive pattern and provide feedback for unknown commands.
- When touching EEPROM, always validate loaded values against the ranges in `Config.h` and use `EEPROMManager::scheduleSave*()` + `update()` for deferred writes.
- The `.vscode/` files are auto-generated by PlatformIO. Do not hand-edit `c_cpp_properties.json`; update `platformio.ini` instead.
