# FRDM-MCXA153 UAV

Bare-metal Arm Cortex-M33 flight-controller firmware for the NXP FRDM-MCXA153, with a Python hardware-in-the-loop (HIL) simulator, a browser-based 3D observer, and a touch controller.

[![MCU: NXP FRDM-MCXA153 (Cortex-M33)](https://img.shields.io/badge/MCU-NXP%20FRDM--MCXA153%20%28Cortex--M33%29-00599C)](https://www.nxp.com/FRDM-MCXA153)
[![Firmware: Bare-Metal C](https://img.shields.io/badge/Firmware-Bare--Metal%20C-00599C)](https://github.com/adhithiyasv/frdm-mcxa153-uav)
[![HIL: 9/9 COM5 checks](https://img.shields.io/badge/HIL-9%2F9%20COM5%20checks-2ea44f)](firmware/flight_controller/bringup/HIL_VALIDATION_REPORT.md)
[![Tests: 79 passing](https://img.shields.io/badge/Tests-79%20passing-2ea44f)](firmware/flight_controller/bringup/README.md)
[![Mode: HIL only](https://img.shields.io/badge/Mode-HIL%20only-blue)](firmware/flight_controller/bringup/CMakeLists.txt)
[![License: Apache-2.0](https://img.shields.io/badge/License-Apache--2.0-blue.svg)](LICENSE)

> **Safety and scope:** The verified path is MCU-to-host virtual-plant HIL. Physical sensor drivers and actuator outputs are not verified; `FC_MODE=HARDWARE` is intentionally rejected by CMake. This project is not flight-ready.

## Project status

| Area | Current status |
|---|---|
| Bare-metal C control core | Attitude/rate PID, altitude hold, Quad-X mixer, failsafes, and startup self-test implemented |
| MCU-to-host HIL | 2026-12-11 live COM5 acceptance passed 9/9 checks across 477 telemetry samples; virtual sensors and scripted pilot setpoints were used |
| Host tools | Python 6-DoF virtual plant, binary UART bridge, replay tooling, 3D dashboard, and touch controller |
| Onboard RGB FlexPWM visualizer | Verified as a visual status indicator; it is not a motor output |
| Shield PCB | Routed two-layer development shield and documentation included; electrical and mechanical operation unverified |
| Physical aircraft integration | Physical IMU/barometer drivers, ESC PWM, independent hardware arming interlock, and flight validation are not implemented |

## System overview

```mermaid
flowchart LR
    Pilot["Browser / mobile touch controller"] -->|"WebSocket pilot_cmd"| Host["Python HIL bridge<br/>6-DoF virtual plant + sensors"]
    Host <-->|"Binary UART, 115200 baud<br/>SYNC / VIRTUAL_IMU / PILOT_SETPOINT / MOTOR_TELEMETRY"| MCU["FRDM-MCXA153<br/>Bare-metal C flight controller"]
    MCU --> LED["Onboard FlexPWM RGB visualizer"]
    Host -->|"telemetry / simulation_state"| View["Three.js 3D observer"]
```

In HIL mode, the host supplies scripted or browser-originated pilot setpoints and simulated IMU/barometer samples. The MCU runs the numerical controller and returns motor telemetry to the virtual plant. Physical actuator outputs remain disabled in the reported acceptance.

### Onboard RGB visualizer

The onboard RGB LED visualizes controller state and numerical commands only; it is not an ESC or motor output.

| State / command | LED indication |
|---|---|
| Disarmed | Blue |
| Armed / throttle | Green, with a visible floor and throttle-dependent brightness |
| Left roll differential | Green shifts toward blue as differential increases |
| Right roll differential | Green; brightness responds to throttle and right differential |
| ESTOP / failsafe | Red |

### Latest reported live HIL result

The retained evidence is for `frdm_mcxa153_uav.elf` (SHA-256 `56D025F06E59615BDCABEED2F7897BFFD30302C482DE424FD9863FFB4BD9AA4D`), tested on COM5 at 115200 baud.

| Measurement | Result |
|---|---:|
| Acceptance stages / MCU telemetry samples | 9/9 PASS / 477 |
| Best clock-sync RTT / uncertainty | 7.56 ms / 3.78 ms |
| Host RTT, mean / p99 | 14.04 ms / 14.56 ms |
| MCU ingress packet age, mean | 7.02 ms |
| MCU control duration, mean / maximum | 896 us / 997 us |
| Hover final mean altitude / target | 0.274 m / 0.300 m |
| Disturbance peak / final mean absolute roll | 2.12° / 0.44° |
| `SENSOR_STALE` failsafe | Disarmed; all four motor commands zero |

These are scripted HIL measurements, not physical-flight criteria. MCU control duration measures `update_hil_motors` only; packet age is estimated from host serial-exchange midpoints. The run recorded 316 deadline misses and does not establish a hard real-time guarantee. See the [HIL report](firmware/flight_controller/bringup/HIL_VALIDATION_REPORT.md), [CSV capture](firmware/flight_controller/bringup/hil_acceptance_com5_live.csv), and [JSON summary](firmware/flight_controller/bringup/hil_acceptance_com5_live_summary.json).

## Shield hardware

The [KiCad shield project](hardware/shield/README.md) describes a routed two-copper-layer, 1.6 mm interface board with 38 footprints. It connects the FRDM host to external SPI IMU and I²C barometer modules, four ESC logic-signal connectors, an ELRS receiver UART, battery-voltage sensing, an arming-request switch, and a transistor-switched auxiliary load. The sensor ICs, UBEC, receiver, ESCs, motors, and buzzer are external.

This shield does not provide a voltage regulator, propulsion power distribution, or an independent actuator inhibit. The switch is only a GPIO arming request. The supplied schematic reports 0 ERC errors and 152 warnings; KiCad PCB checks report 0 DRC errors, 0 unconnected items, and 102 warnings, with four additional header footprint-field mismatches in schematic comparison. Those results do not establish design correctness, fabrication readiness, or hardware operation.

Before assembly, resolve the D2 part/footprint mismatch, validate host and module pinouts and connector mating, review USB/UBEC power interactions, and set supported battery limits. The nominal battery divider is 100 kΩ/20 kΩ (`V_ADC = V_BAT / 6`); a nominal 3.3 V ADC reference implies 19.8 V full scale, not a safe input rating. Keep motors disconnected and propellers removed during bench tests. Do not remove the `FC_MODE=HARDWARE` safety gate.

- [Shield README and file guide](hardware/shield/README.md)
- [Detailed PCB analysis](hardware/shield/docs/PCB_ANALYSIS_REPORT.md)
- [Component functions](hardware/shield/docs/component_functions.md)
- [Connector pinout](hardware/shield/PINOUT.md)
- [BOM](hardware/shield/BOM.csv) (proposed parts; verify before purchase)
- [Bring-up checklist](hardware/shield/BRINGUP_CHECKLIST.md) and [bench validation plan](hardware/shield/docs/BENCH_VALIDATION_PLAN.md)
- [DRC/ERC reports and generated inventory](hardware/shield/reports/)

### Shield component roles

The board contains 38 footprint references. The full per-component explanations, values, interactions, and caveats are in [component functions](hardware/shield/docs/component_functions.md).

| Reference(s) | Role |
|---|---|
| C1 | Battery-sense ADC low-pass and charge reservoir |
| C2-C3 | SYS-5V bulk and high-frequency bypass |
| C4-C5 | LDO-3V3 bypass near external sensor interfaces |
| D1 | Series reverse-polarity protection on the external 5 V input |
| D2 | Battery ADC-node clamp toward LDO-3V3; part/package mismatch to resolve |
| D3 | SYS-5V power indicator LED |
| D4 | Flyback path for an inductive J16 load |
| H1-H4 | Non-electrical M3 mounting holes |
| J1-J4 | FRDM host signal, power, ground, and ADC interfaces |
| J5 | External SPI IMU breakout socket |
| J6 | External I²C barometer breakout socket |
| J7-J10 | Four ESC logic-signal connectors; no propulsion-power path |
| J11 | ELRS receiver power and UART2 interface |
| J12 | External regulated 5 V UBEC input |
| J13 | Battery-voltage measurement input, not a propulsion-power input |
| J14 | GPIO arming-request switch; not an independent actuator inhibit |
| J15 | Auxiliary I²C expansion connector shared with J6 |
| J16 | SYS-5V switched auxiliary-load connector |
| Q1 | NPN low-side switch for the J16 load |
| R1-R2 | I²C SDA/SCL pull-ups |
| R3-R4 | 1/6 nominal battery-voltage divider |
| R5 | Arming-request GPIO pull-down |
| R6 | D3 current-limiting resistor |
| R7-R8 | Q1 base current limit and pull-down |

## Repository contents

```text
.
├── README.md
├── LICENSE
├── .gitignore
├── firmware/
│   └── flight_controller/bringup/
│       ├── *.c, *.h                   # Firmware, HALs, control, protocol, and peripherals
│       ├── dashboard/                 # Three.js observer and touch controller
│       │   └── vendor/                # Vendored Three.js assets and license
│       ├── simulation/                # ESC, motor, propeller, power, sensor, and vehicle models
│       ├── tests/                     # Python unit and integration tests
│       ├── scripts/                   # Live HIL diagnostic utilities
│       ├── CMakeLists.txt             # HIL-only build gate
│       ├── run_hil_acceptance.py      # Live acceptance runner
│       ├── hil_bridge.py              # Serial bridge, virtual plant, and dashboard host
│       └── *REPORT.md / protocol.md   # Build, HIL, timing, dynamics, replay, and protocol docs
└── hardware/
    └── shield/                        # Canonical documented board, schematic, BOM, images, reports, scripts
```

`hardware/shield/` is the canonical design package included in this repository. Local KiCad editor state, lock files, backups, build outputs, and Python caches are excluded by `.gitignore`.

## Build and run (PowerShell)

Commands assume the repository root as the current directory.

### 1. Install host dependencies

```powershell
Set-Location firmware\flight_controller\bringup
py -3.12 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
```

### 2. Configure and build HIL firmware

Install the MCUXpresso SDK, Arm GNU toolchain, CMake, and Ninja, then set the SDK/toolchain environment paths:

```powershell
$env:MCUX_SDK_ROOT = '<MCUX_SDK_ROOT>'
$env:ARMGCC_DIR = '<ARMGCC_DIR>'
$env:MCUX_VENV_PATH = '<MCUX_VENV_PATH>'
cmake --fresh --preset debug -DFC_MODE=HIL
if ($LASTEXITCODE -ne 0) { throw 'CMake configure failed.' }
cmake --build debug --target frdm_mcxa153_uav
if ($LASTEXITCODE -ne 0) { throw 'Firmware build failed.' }
```

The documented clean build used GNU Arm Embedded 14.2.1, CMake 3.30.0, and Ninja 1.13.2, with zero C compiler warnings. See the [firmware build report](firmware/flight_controller/bringup/FIRMWARE_BUILD_REPORT.md). `FC_MODE=HARDWARE` intentionally fails configuration until physical sensor drivers, actuator PWM, and an independently validated arming interlock exist.

### 3. Flash the HIL image (optional)

Keep propulsion disconnected. With LinkServer installed and the probe serial known:

```powershell
$env:PROBE_SERIAL = '<PROBE_SERIAL>'
$linkServer = (Get-Command LinkServer.exe -ErrorAction Stop).Source
& $linkServer flash -p $env:PROBE_SERIAL MCXA153:FRDM-MCXA153 load '.\debug\frdm_mcxa153_uav.elf'
& $linkServer flash -p $env:PROBE_SERIAL MCXA153:FRDM-MCXA153 verify '.\debug\frdm_mcxa153_uav.elf'
```

### 4. Run the bridge and dashboard

With the HIL firmware on the board and its serial port identified (the retained run used COM5):

```powershell
python hil_bridge.py --port COM5 --baud 115200
```

Open `http://127.0.0.1:8766/` for the 3D observer or `http://127.0.0.1:8766/controller` for the touch controller. Use the actual serial port on your system.

### 5. Run live acceptance and unit tests

Keep all physical actuator outputs disabled. Acceptance run files should be written under the ignored `debug\` directory so retained evidence is not overwritten:

```powershell
python run_hil_acceptance.py --port COM5 --baud 115200 `
  --log debug\hil_acceptance_run.csv `
  --summary debug\hil_acceptance_run_summary.json
python -m unittest discover -s tests -q
```

The documented Python suite result is 79 passing tests. Repeat acceptance after firmware or host changes; a passing virtual HIL run is not physical hardware validation.

## Engineering reports

- [Firmware bring-up guide](firmware/flight_controller/bringup/README.md)
- [HIL validation](firmware/flight_controller/bringup/HIL_VALIDATION_REPORT.md)
- [Firmware build](firmware/flight_controller/bringup/FIRMWARE_BUILD_REPORT.md)
- [Flight dynamics validation](firmware/flight_controller/bringup/FLIGHT_DYNAMICS_VALIDATION.md)
- [Timing analysis](firmware/flight_controller/bringup/TIMING_ANALYSIS.md)
- [Replay determinism](firmware/flight_controller/bringup/REPLAY_DETERMINISM_REPORT.md)
- [Binary HIL protocol](firmware/flight_controller/bringup/protocol.md)

## License

Licensed under [Apache-2.0](LICENSE).
