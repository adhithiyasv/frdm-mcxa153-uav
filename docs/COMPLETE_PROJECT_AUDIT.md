# Complete Project Audit

**Audit date:** 2026-12-13
**Repository:** `adhithiyasv/frdm-mcxa153-uav`

## 1. Executive summary

This repository contains a bare-metal C flight-controller implementation for the NXP FRDM-MCXA153 and a Python HIL platform that closes the control loop through a virtual 6-DoF quadcopter. The currently supported build mode is `FC_MODE=HIL`. The repository also contains a KiCad shield design package whose electrical and mechanical operation is not validated.

The project has substantial implemented and tested host/software functionality, plus retained live evidence for one flashed HIL image. It is not flight-ready. `FC_MODE=HARDWARE` is deliberately rejected by CMake because the physical sensor and actuator implementations and an independently validated hardware arming interlock do not exist.

## 2. Project overview

The MCU receives binary HIL packets for pilot setpoints, virtual IMU measurements, synchronization, and commands. It performs attitude estimation, attitude/rate PID control, altitude estimation and hold, Quad-X mixing, failsafe handling, startup checks, UART parsing, and motor-command reporting. A Python host:

1. creates deterministic virtual aircraft, motor, ESC, battery, power, sensor, and environment models;
2. sends virtual measurements and pilot setpoints to the MCU over UART;
3. receives motor telemetry and feeds commands into the virtual plant;
4. provides a 3D Web dashboard and touch controller; and
5. performs scripted live and replay-based acceptance checks.

The host binary protocol is CRC-protected and framed with `A5 5A`. It is not a secure or transport-authenticated aviation protocol.

## 3. Repository inventory

The audit counted 146 relevant project files outside `.git/`, `.venv/`, `debug/`, `build/`, `__pycache__/`, KiCad `.history/`, and package/binary build internals. Generated vendor packages and compiler objects were excluded. The relevant set includes:

| Area | Representative files |
|---|---|
| MCU firmware entry and control | `firmware/flight_controller/bringup/frdm_mcxa153_uav.c`, `flight_controller.c`, `imu_processing.c`, `pid.c`, `motor_mixer.c`, `failsafe.c` |
| Communication and hardware abstraction | `hil_protocol.c/.h`, `protocol.c/.h`, `sensor_hal_hil.c`, `actuator_hal_hil.c`, `uart.c`, `system_time.c` |
| HIL host | `hil_bridge.py`, `dashboard_server.py`, `hil_protocol.py`, `run_hil_acceptance.py`, `windows_timing.py` |
| Virtual plant | `simulation/*.py` |
| Browser UI | `dashboard/index.html`, `app.js`, `controller.html`, `controller.js`, CSS, vendored Three.js |
| Tests | `tests/test_*.py` |
| Validation evidence | Firmware and HIL reports, live CSV/JSON, replay and timing reports |
| Shield design | `hardware/shield/` KiCad project, BOM, reports, scripts, and documentation |

Excluded directories/artifacts:

- `.git/`: repository metadata.
- `.venv/`: local Python environment and third-party packages.
- `debug/` and build directories: generated firmware, maps, objects, CMake state, and compiler internals.
- `__pycache__/` and `*.pyc`: generated Python bytecode.
- KiCad `.history/`: local editor state.
- Vendored dependencies under `.venv/` and generated KiCad reports were not source-audited as project implementation. Vendored Three.js files were identified and are excluded from project-authored logic review.

No relevant source file was inaccessible. The canonical hardware package is `hardware/shield/`.

## 4. File-by-file audit summary

### Firmware

- `CMakeLists.txt` and `CMakePresets.json`: configure the MCUX SDK project and intentionally block `HARDWARE`.
- `frdm_mcxa153_uav.c`: main entry point, UART receive loop, text/binary protocol dispatch, telemetry formatting, startup, and status-LED integration.
- `flight_controller.c/.h`: central HIL and text-message state machine, sensor processing, arming, pilot setpoints, PID mixing, altitude hold, and failsafes.
- `imu_processing.c/.h`: complementary attitude estimation and calibration.
- `pid.c/.h`: bounded PID update and reset.
- `motor_mixer.c/.h`: Quad-X normalized-to-1000 mixer and input validation.
- `failsafe.c/.h`: arming and latched/unlatched failsafe state.
- `sensor_hal_hil.c/.h`: virtual-IMU frame decoding and axis scaling.
- `actuator_hal_hil.c/.h`: numerical HIL actuator gate and motor-command range validation.
- `hil_protocol.c/.h` and `protocol.c/.h`: binary and legacy/text framing/parsing.
- `uart.c/.h`: LPUART initialization, reads/writes, and diagnostics.
- `system_time.c/.h`: cycle-counter timing support.
- `hardware_init.c`, `peripherals.c`, `pin_mux.h`, `rgb_led_pins.c`, `led_pwm_sim.c/.h`: clock/peripheral setup and onboard status visualization.
- `app.h`, `mcux_include.json`, `prj.conf`, `reconfig.cmake`, `example.yml`: project/board configuration.
- `self_test.c/.h`: startup checks for memory, timing, UART, and LED-related readiness.

### HIL host and simulation

- `hil_bridge.py`: serial ownership, reconnect, virtual plant scheduler, binary exchange, dashboard integration, pilot timeout, and logging.
- `dashboard_server.py`: HTTP/WebSocket server, pilot validation, ownership, and 60 Hz update coalescing.
- `hil_protocol.py`: Python binary protocol encoder/decoder and frame validation.
- `run_hil_acceptance.py`: live serial acceptance stages and report generation.
- `windows_timing.py`: Windows high-resolution timing support.
- `simulation/*.py`: ESC, motor, propeller, battery, regulator, PDB, rigid-body, sensors, replay, and vehicle integration.
- `scripts/probe_live_hil.py`: live diagnostic probe.

### Tests and reports

Seven Python test modules cover protocol, simulation, bridge, dashboard, timing, acceptance helpers, and end-to-end mock behavior. Existing reports describe build, dynamics, live HIL, replay determinism, timing, protocol, and shield analysis.

## 5. Architecture and execution flow

```mermaid
flowchart LR
    UI[Browser dashboard/controller] -->|WebSocket pilot_cmd| DASH[dashboard_server.py]
    DASH --> BRIDGE[hil_bridge.py]
    PHY[Virtual quadcopter/sensors] --> BRIDGE
    BRIDGE <-->|CRC HIL frames over UART| MCU[MCU HIL firmware]
    MCU --> CTRL[Flight controller/PID/mixer/failsafe]
    CTRL --> MCU
    MCU -->|MOTOR_TELEMETRY| BRIDGE
    BRIDGE --> PHY
    PHY -->|virtual IMU/barometer| BRIDGE
```

The firmware main loop polls UART and invokes the controller tick. The HIL host has a separate scheduler for 2 ms physics and 10 ms sensor packets. Browser pilot setpoints are bounded and heartbeat/time-out controlled.

## 6. Feature matrix

| Feature | Status | Evidence / missing work |
|---|---|---|
| HIL binary protocol | **COMPLETE AND VERIFIED** | Encoding/decoding and live COM5 exchange pass unit and live evidence. |
| MCU attitude/rate/altitude control | **COMPLETE AND VERIFIED for scripted HIL** | Live 9/9 COM5 acceptance; physical tuning not done. |
| Virtual 6-DoF plant | **IMPLEMENTED, NOT FULLY VERIFIED physically** | Python unit/simulation tests and live scripted HIL evidence. |
| Pilot dashboard/controller | **IMPLEMENTED, NOT FULLY VERIFIED across target devices** | Unit-tested WebSocket/validation behavior; no broad browser-device validation in repository. |
| Startup self-test | **IMPLEMENTED** | Live greeting and recorded acceptance; C test coverage appears incomplete. |
| Replay/determinism tooling | **IMPLEMENTED, NOT FULLY VERIFIED on a clean environment** | Reports and replay tests exist. |
| RGB status visualizer | **COMPLETE AND VERIFIED as visual output** | Observed on live board; explicitly not propulsion output. |
| Physical sensor HAL | **NOT IMPLEMENTED** | CMake blocks hardware mode. |
| Physical ESC/PWM actuator HAL | **NOT IMPLEMENTED** | Numerical HIL HAL only; CMake blocks hardware mode. |
| Independent hardware arming interlock | **NOT IMPLEMENTED** | HIL arm state is firmware/software only. |
| Shield manufacturing/assembly/operation | **FABRICATION PACKAGE PREPARED; PHYSICAL VALIDATION PENDING** | Rev A Gerber archive is verified for prototype fabrication; the PCB has not been manufactured, assembled, or bench-validated. |

## 7. Confirmed bugs and technical weaknesses

1. **No physical actuator implementation:** the HIL `ACTUATOR_HAL_Apply` is the only actuator path and zeros outputs unless HIL software state is armed.
2. **No physical sensor implementation:** virtual sensor decoding is the only sensor HAL implementation.
3. **The live acceptance record is not hard-realtime evidence:** 316 MCU deadline-miss counter samples were recorded.
4. **No independent hardware interlock:** the current arming logic is not an independent fail-safe physical inhibit.
5. **Test suite is host-heavy:** Mock MCU tests verify host behavior and protocol plumbing, not compiled firmware control execution. Live HIL evidence is needed and is retained for the tested ELF.
6. **Timing and serial environment assumptions:** live timing depends on Windows serial scheduling and USB/board behavior; HIL measurements are not deterministically portable.
7. **Build verification constraint:** this audit reran the existing build but could not reconfigure because `ARMGCC_DIR` was not set and the MCUX build Python environment lacked `yaml`.
8. **Documentation-retained build claims:** old reports claim a clean build and live COM5 pass; those results are retained evidence for a specific ELF, not evidence that the current unbuilt worktree remains identical. Their SHA-256 can be used to verify the exact artifact.

## 8. Security assessment

- No credentials or private keys were found in the authored source.
- UART and WebSocket traffic is unauthenticated and the protocol has no transport encryption.
- Pilot messages are strictly shape/range checked by the dashboard and HIL protocol decoders.
- Web exposure binds to loopback for the dashboard by default.
- Firmware protocol parsing has bounded line/frame limits and CRC validation.
- Production use would require authenticated, isolated transport, independent hardware interlocks, and fail-safe physical safeguards.

## 9. Testing and validation

### Executed

| Command | Result |
|---|---|
| `python -m unittest discover -s tests -q` | PASS, 79 tests in 9.613 seconds |
| `cmake --build debug --target frdm_mcxa153_uav` | BLOCKED on missing `ARMGCC_DIR`; MCUX Python environment also reported missing `yaml` during CMake regeneration |

### Retained evidence

- Live COM5 acceptance: 9/9 stages, 477 telemetry samples, recorded in `hil_acceptance_com5_live.csv` and JSON summary.
- Retained ELF SHA-256: `56D025F06E59615BDCABEED2F7897BFFD30302C482DE424FD9863FFB4BD9AA4D`.
- Clean build report and live HIL report support the same historical ELF.
- The live run did not enable physical actuators or validate an aircraft.

### 316 deadline-miss forensics

In the retained 477-row live CSV, the MCU deadline-miss counter increased exactly
316 times and remained unchanged for 3455 consecutive sample transitions.
The stage counts were 26 in altitude hold, 65 across positive roll and recovery,
100 across forward pitch and recovery, 25 in the disturbance stage, and 100 in
disturbance recovery. Host monotonic spacing between individual miss increments
had median 15.313 ms, p95 44.815 ms, and maximum 220.617 ms.

The result does not identify one MCU instruction block as the sole root cause.
It separates 896.266 us mean / 997 us maximum measured `update_hil_motors`
compute time from host RTT and HIL transport/polling latency; the 14.037 ms mean
host RTT and 316 deadline misses therefore prevent a hard real-time claim.

## 10. README discrepancies

The root README is substantially accurate and already states that the project is HIL-only and not flight-ready. Minor audit-era caveats are now linked through this report. The 79-test claim is supported by the executed suite. Reported live evidence is identified as historical/evidence-specific rather than a general guarantee.

## 11. Development roadmap

### P0

- Define and implement an independent hardware arming/ESTOP inhibit.
- Implement and validate physical sensor HAL behind the MCU HAL.
- Implement and validate physical ESC PWM and startup/limit behavior.
- Add a hardware-mode build and test gates that cannot be bypassed by code/configuration alone.

### P1

- Perform physical bench calibration and thrust/sensor characterization.
- Improve MCU timing design to remove observed deadline misses.
- Add MCU unit/build automation and CI reproducibility.

### P2

- Add source-level automated protocol/failsafe tests for compiled firmware.
- Improve serial reconnection, dashboard state, and degraded-mode UX.
- Add cross-device browser validation and a stronger hardware test matrix.
- Run and record schematic ERC, then independently review the verified Gerber package and fabrication constraints before ordering. The current GUI DRC is verified; J1–J4 schematic parity is aligned.

### P3

- Improve documentation navigation and report links.
- Automate evidence archival and ELF SHA/test-result provenance.
- Expand optional simulation model fidelity only after core hardware safety is complete.

## 12. Final maturity assessment

**Prototype HIL stage.** Strengths include a complete virtual plant, a meaningful binary protocol, robust host test coverage, and specific live MCU evidence. Weaknesses are the absence of physical drivers/actuation, lack of an independent interlock, timing misses, and shield hardware not being bench-validated. The project is suitable for continued firmware/HIL research and evaluation, but unsafe for physical flight or an unqualified bench motor test.
