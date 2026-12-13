# FRDM-MCXA153 UAV

Bare-metal Arm Cortex-M33 flight-controller firmware for the NXP FRDM-MCXA153, paired with a Python hardware-in-the-loop (HIL) plant and browser visualization tools.

[![MCU: NXP FRDM-MCXA153](https://img.shields.io/badge/MCU-NXP%20FRDM--MCXA153-00599C)](https://www.nxp.com/FRDM-MCXA153)
[![Firmware: Bare-Metal C](https://img.shields.io/badge/Firmware-Bare--Metal%20C-00599C)](firmware/flight_controller/bringup/)
[![Tests: 79 passing](https://img.shields.io/badge/Tests-79%20passing-2ea44f)](firmware/flight_controller/bringup/tests/)
[![Mode: HIL only](https://img.shields.io/badge/Mode-HIL%20only-blue)](firmware/flight_controller/bringup/CMakeLists.txt)
[![License: Apache-2.0](https://img.shields.io/badge/License-Apache--2.0-blue.svg)](LICENSE)

> **Safety scope:** The supported firmware path is MCU-to-host virtual-plant HIL. Physical sensors, ESC/PWM outputs, independent hardware arming, and flight are not implemented or validated; `FC_MODE=HARDWARE` is intentionally rejected by CMake.

## Project Status & Verification Snapshot

| Area | Evidence-backed status |
|---|---|
| Firmware mode | `FC_MODE=HIL`; `FC_MODE=HARDWARE` remains hard-blocked |
| Host test suite | **79 tests passed** in 9.488 seconds on 2026-12-13 |
| Retained live MCU evidence | COM5 at 115200 baud: **9/9 acceptance stages, 477 telemetry samples** |
| Retained ELF provenance | SHA-256 `56D025F06E59615BDCABEED2F7897BFFD30302C482DE424FD9863FFB4BD9AA4D` |
| Onboard RGB visualizer | Observed as Blue disarmed, Green armed, and Red ESTOP; visual status only, not propulsion actuation |
| Shield PCB | 2-layer, 1.6 mm design; 38 footprints, 197 track segments, 5 vias, 91.44 × 54.61 mm outline; flat prototype Gerber package included |
| Shield verification | KiCad 10 GUI DRC verified 2026-12-13: 0 errors, 0 unconnected pads, 0 footprint errors at 0.25 mm minimum clearance; physical fabrication and bench validation remain pending |
| Physical aircraft | Not implemented or validated |

The live COM5 run used scripted pilot setpoints and simulated onboard sensors; it is historical evidence for the retained ELF, not evidence that a later source or build is identical.

## Shield PCB preview

| KiCad 3D Render (Isometric) | KiCad 3D Render (Top) | 2-Layer Routed Layout |
|---|---|---|
| ![Shield 3D Isometric Render](hardware/shield/images/3dsideview.png) | ![Shield 3D Top Render](hardware/shield/images/3dtopview.png) | ![Shield 2-Layer Routed PCB](hardware/shield/images/pcb.png) |

*Illustrative KiCad renders, not assembled-board photographs. The three PNGs were refreshed on 2026-12-13 after the Dec 13 PCB routing update; no SVG or placement image is retained in the current package.*

## System architecture

```mermaid
flowchart LR
    Pilot["Browser touch controller"] -->|WebSocket pilot_cmd| Host["Python HIL bridge<br/>6-DoF virtual plant"]
    Host <-->|CRC binary UART frames| MCU["FRDM-MCXA153<br/>bare-metal C controller"]
    MCU -->|"attitude / motor telemetry"| Host
    Host --> Observer["Three.js observer"]
    MCU --> LED["RGB status visualizer"]
```

The Python host generates virtual IMU/barometer samples and runs the fixed-step 6-DoF plant. The MCU performs calibration, complementary attitude estimation, attitude/rate PID control, altitude hold, Quad-X mixing, and failsafes.

## Retained live HIL benchmark

| Measurement | Retained COM5 result |
|---|---:|
| Acceptance / telemetry samples | 9/9 / 477 |
| Best clock-sync RTT / uncertainty | 7.56 ms / 3.78 ms |
| Host RTT, mean / p99 | 14.04 ms / 14.56 ms |
| MCU packet ingress age, mean | 7.02 ms |
| MCU control duration, mean / maximum | 896 us / 997 us |
| Hover final mean altitude / target | 0.274 m / 0.300 m |
| Disturbance peak / final mean absolute roll | 2.12° / 0.44° |
| `SENSOR_STALE` failsafe | Disarmed; motor telemetry `[0,0,0,0]` |

The 316 retained MCU deadline-miss counter increases are HIL transport/polling and control-scheduler evidence, not proof of hard real-time behavior; see [TIMING_ANALYSIS.md](firmware/flight_controller/bringup/TIMING_ANALYSIS.md) for the separation of host/USB jitter, UART work, and sub-millisecond measured MCU control compute.

## Shield PCB

- Two-copper-layer, 1.6 mm KiCad board with 38 footprints.
- The flat `gerber.zip` contains all 9 required layers, 145 PTH drill hits, and four 3.2 mm NPTH mounting holes; it is prepared for Rev A prototype fabrication.
- Interfaces external SPI IMU and I²C barometer modules, four ESC logic-signal connectors, ELRS UART, battery sensing, an arming-request switch, and a switched auxiliary load.
- The board has no onboard regulator or propulsion-power distribution and provides no independent actuator inhibit.
- The current board's KiCad 10 GUI DRC result is 0 errors, 0 unconnected pads, and 0 footprint errors. The retained CLI JSON reports predate the Dec 13 routing update; a current schematic ERC result is not available.
- The Gerber package is prepared, but physical fabrication, assembly, and bench operation have not been completed.

**Links:** [Shield package](hardware/shield/README.md) · [Gerber archive](hardware/shield/gerber.zip) · [BOM](hardware/shield/BOM.csv) · [Connector pinout](hardware/shield/PINOUT.md) · [Component functions](hardware/shield/docs/component_functions.md) · [Historical DRC/ERC reports](hardware/shield/reports/)

## Engineering roadmap

1. Run and record schematic ERC on the synced shield source, and independently review the verified Gerber package and fabrication constraints before ordering.
2. Implement an independent hardware arming/ESTOP inhibit and prove fail-safe startup, reset, brownout, UART-loss, and watchdog behavior.
3. Implement physical SPI IMU, I²C barometer, and ESC PWM HALs behind the existing abstraction boundaries.
4. Replace or supplement main-loop polling with fixed-rate hardware-timer scheduling and DMA-backed peripheral transfers.
5. Complete rail, sensor, PWM, thrust-stand, and airframe characterization with propellers removed from initial tests.

## Repository contents

```text
.
├── README.md
├── LICENSE
├── .gitignore
├── .github/
│   └── workflows/ci.yml
├── docs/
│   ├── COMPLETE_PROJECT_AUDIT.md
│   ├── REPOSITORY_INVENTORY.md
│   └── HARDWARE_SAFETY_GATE.md
├── scripts/
│   ├── build_firmware.ps1
│   └── check_docs.py
├── firmware/
│   └── flight_controller/bringup/
│       ├── *.c, *.h
│       ├── dashboard/
│       ├── simulation/
│       ├── tests/
│       ├── scripts/
│       ├── CMakeLists.txt
│       ├── hil_bridge.py
│       └── run_hil_acceptance.py
└── hardware/
    └── shield/
        ├── *.kicad_sch, *.kicad_pcb, *.kicad_pro, *.kicad_dru
        ├── BOM.csv
        ├── gerber.zip
        ├── PINOUT.md
        ├── docs/
        ├── images/
        ├── reports/
        └── scripts/
```

## Build and test

From the repository root:

```powershell
Set-Location firmware\flight_controller\bringup
py -3.12 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python -m unittest discover -s tests -q
```

For the HIL firmware, install the MCUXpresso SDK and Arm GNU toolchain, then set the SDK and toolchain paths:

```powershell
$env:MCUX_SDK_ROOT = '<MCUX_SDK_ROOT>'
$env:ARMGCC_DIR = '<ARMGCC_DIR>'
cmake --fresh --preset debug -DFC_MODE=HIL
cmake --build debug --target frdm_mcxa153_uav
```

The repository also provides `scripts/build_firmware.ps1`, which checks prerequisites and prints the ELF SHA-256. Run this wrapper from the repository root, not from `firmware\flight_controller\bringup`:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\build_firmware.ps1 -Clean
```

To run the bridge with a connected HIL board:

```powershell
python hil_bridge.py --port COM5 --baud 115200
```

Open `http://127.0.0.1:8766/` for the 3D observer or `http://127.0.0.1:8766/controller` for the touch controller.

## Engineering documentation

- [Complete project audit](docs/COMPLETE_PROJECT_AUDIT.md)
- [Repository inventory](docs/REPOSITORY_INVENTORY.md)
- [Hardware safety gate](docs/HARDWARE_SAFETY_GATE.md)
- [HIL validation](firmware/flight_controller/bringup/HIL_VALIDATION_REPORT.md)
- [Firmware build report](firmware/flight_controller/bringup/FIRMWARE_BUILD_REPORT.md)
- [Timing analysis](firmware/flight_controller/bringup/TIMING_ANALYSIS.md)
- [Flight dynamics validation](firmware/flight_controller/bringup/FLIGHT_DYNAMICS_VALIDATION.md)
- [Replay determinism](firmware/flight_controller/bringup/REPLAY_DETERMINISM_REPORT.md)
- [Binary HIL protocol](firmware/flight_controller/bringup/protocol.md)

## License

Licensed under [Apache-2.0](LICENSE).
