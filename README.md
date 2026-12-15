# FRDM-MCXA153 UAV

This repository builds a bare-metal flight-controller prototype for the NXP FRDM-MCXA153. The MCU runs the attitude, rate, altitude, mixer, arming, and failsafe code; a Python host supplies a 6-DoF virtual aircraft and binary UART telemetry. The Rev A shield routes the intended sensor, receiver, battery-monitoring, and actuator interfaces, but it is not an assembled flight-hardware design.

![Isometric KiCad render of the Rev A shield](hardware/shield/images/3dsideview.png)

The render shows the PCB design, not an assembled board.

## Verified state

| Area | Verified result | Current boundary |
|---|---|---|
| Firmware | `FC_MODE=HIL` runs on FRDM-MCXA153; calibration, attitude/rate control, altitude hold, Quad-X mixing, arming gates, and failsafes pass | No physical sensor or ESC HALs |
| Host validation | 91/91 Python tests pass; canonical COM5 acceptance passes 13/13 stages over 490 telemetry samples | Virtual aircraft, sensors, and ESCs only |
| HIL image | Arm GNU GCC 14.2.1, zero warnings; `m_text` 67,456/130,560 B, `m_data` 7,832/24,576 B, stack `0x1000` | ELF SHA-256 `76F59CAD7A56617457567456D9BFBDAFC28A8CCD05751D5A4AC380FF7D41F513` |
| Rev A shield | Two-layer KiCad design; 0 ERC errors and 0 DRC errors | Assembly, electrical tests, and independent actuator inhibit remain open |

The MCXA153 supports up to 96 MHz. This image intentionally boots on `BOARD_BootClockFRO12M()` at the on-chip 12 MHz oscillator; the live capture estimates 12.061 MHz from the MCU clock. The firmware does not change the MCU clock tree.

The canonical capture reports `update_hil_motors()` at 889.016 us mean and 996.0 us maximum. The UART-paced control period measures 15.114 ms mean and 24.486 ms maximum, with 337 of 478 periods above 15 ms. Clock-sync uncertainty is +/-3.824 ms. These numbers describe the HIL path; they do not establish hard real-time flight performance.

## Why the UART loop is slower than controller compute

One control exchange sends:

| Frame | Size |
|---|---:|
| `PILOT_SETPOINT` | 22 B |
| `VIRTUAL_IMU` | 41 B |
| `MOTOR_TELEMETRY` response | 55 B |
| **Total** | **118 B** |

At 115200 baud with 8 data bits, no parity, and one stop bit, each byte occupies 10 bit times. The 118-byte exchange therefore requires about 10.24 ms on the wire before host scheduling, USB/UART buffering, MCU processing, and telemetry transmission are counted. That explains the roughly 15.1 ms observed loop period despite a roughly 892 us `update_hil_motors()` compute interval.

## Architecture

```text
Browser controller -> dashboard_server.py -> hil_bridge.py -> binary UART -> MCU
Browser observer   <- dashboard_server.py <- hil_bridge.py <- binary UART <- MCU

Virtual plant and sensors -> hil_bridge.py
MCU motor telemetry       -> hil_bridge.py -> virtual ESC model
```

The host advances the virtual plant at 500 Hz, sends virtual IMU samples at 100 Hz, and sends pilot setpoints at 50 Hz. These are configured targets, not scheduling guarantees. The MCU owns the estimator, PID loops, altitude controller, mixer, and safety decisions.

## Repository layout

| Path | Purpose |
|---|---|
| `firmware/flight_controller/bringup/` | MCU firmware, binary protocol, host bridge, acceptance runner, and simulation |
| `firmware/flight_controller/bringup/tests/` | Python protocol, harness, bridge, dashboard, and simulation tests |
| `hardware/shield/` | Rev A KiCad project, fabrication files, reports, pin map, and bring-up notes |
| `hardware/shield/reports/` | KiCad ERC/DRC reports and board inventory |
| `docs/` | Hardware safety policy and project-level design constraints |
| `scripts/` | Firmware build and documentation validation |
| `.github/workflows/ci.yml` | Host tests and documentation-link validation |

## Firmware mode gate

`CMakeLists.txt` accepts only `FC_MODE=HIL`. Selecting `FC_MODE=HARDWARE` stops configuration with an explicit error because physical sensor drivers, actuator PWM, and an independently validated arming interlock are not implemented. The HIL build uses numerical motor outputs; it does not drive ESC PWM.

## Rev A shield

| 3D top render | Routed board |
|---|---|
| ![Top KiCad render](hardware/shield/images/3dtopview.png) | ![Routed Rev A PCB](hardware/shield/images/pcb.png) |

The shield has no onboard 3.3 V regulator, propulsion-power distribution, or independent PWM inhibit. The J14 arm switch is a GPIO request, not an actuator inhibit. The [pin map](hardware/shield/PINOUT.md) records header aliases and interface intent; the [shield guide](hardware/shield/README.md) summarizes the verified design state.

**Fabrication files:** [schematic PDF](hardware/shield/schematic.pdf) · [BOM](hardware/shield/BOM.csv) · [Gerbers and drills](hardware/shield/gerber.zip). KiCad reports 0 ERC errors and 0 DRC errors. Warnings remain, and no assembled-board test replaces the required electrical and actuator checks.

## Build, test, and run

Run host tests from the bring-up directory:

```powershell
Set-Location firmware\flight_controller\bringup
.\.venv\Scripts\python.exe -m unittest discover -s tests -q
```

Configure and build the HIL firmware with the MCUXpresso SDK and Arm GNU toolchain:

```powershell
$env:MCUX_SDK_ROOT = '<path-to-MCUXpresso-SDK>'
$env:ARMGCC_DIR = '<path-to-Arm-GNU-toolchain>'
Set-Location firmware\flight_controller\bringup
cmake --fresh --preset debug -DFC_MODE=HIL
cmake --build debug --target frdm_mcxa153_uav
```

Run one serial client at a time:

```powershell
python hil_bridge.py --port COM5 --baud 115200
python run_hil_acceptance.py --port COM5 --baud 115200
```

The acceptance runner writes the [live summary](firmware/flight_controller/bringup/hil_acceptance_com5_live_summary.json) and [correlated CSV](firmware/flight_controller/bringup/hil_acceptance_com5_live.csv). The [binary protocol](firmware/flight_controller/bringup/protocol.md) defines the wire format.

## Phase 2 roadmap

1. Validate physical IMU and barometer drivers, then add sensor self-tests and calibration evidence.
2. Assign and validate FlexPWM channels, ESC signaling, and a fail-safe actuator inhibit.
3. Add independent ESTOP hardware, power monitoring, and bench-current/voltage measurements.
4. Replace packet-triggered HIL control with a bounded real-time scheduler only after timing and fault-injection tests pass.
5. Verify assembled shield behavior, connector pin mux, receiver UART, and battery measurement under real supply conditions.

## Further reading

- [Firmware and HIL bring-up](firmware/flight_controller/bringup/README.md)
- [Binary UART protocol](firmware/flight_controller/bringup/protocol.md)
- [Shield details](hardware/shield/README.md)
- [Pin map](hardware/shield/PINOUT.md)
- [Hardware safety gate](docs/HARDWARE_SAFETY_GATE.md)
- [Flight dynamics validation](firmware/flight_controller/bringup/FLIGHT_DYNAMICS_VALIDATION.md)
- [Replay determinism report](firmware/flight_controller/bringup/REPLAY_DETERMINISM_REPORT.md)

Licensed under [Apache-2.0](LICENSE).
