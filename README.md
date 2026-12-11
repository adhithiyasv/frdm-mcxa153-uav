# FRDM-MCXA153 UAV

Bare-metal Arm Cortex-M33 flight-controller firmware for the NXP FRDM-MCXA153.  
Paired with a 6-DoF Python HIL simulation, live 3D web observer, and mobile touch controller.

[![MCU: NXP FRDM-MCXA153 (Cortex-M33)](https://img.shields.io/badge/MCU-NXP%20FRDM--MCXA153%20%28Cortex--M33%29-00599C)](https://www.nxp.com/FRDM-MCXA153)
[![Firmware: Bare-Metal C](https://img.shields.io/badge/Firmware-Bare--Metal%20C-00599C)](https://github.com/adhithiyasv/frdm-mcxa153-uav)
[![HIL Status: 9/9 Live COM5 PASS](https://img.shields.io/badge/HIL%20Status-9%2F9%20Live%20COM5%20PASS-2ea44f)](firmware/flight_controller/bringup/HIL_VALIDATION_REPORT.md)
[![Tests: 79/79 Passing](https://img.shields.io/badge/Tests-79%2F79%20Passing-2ea44f)](firmware/flight_controller/bringup/README.md)
[![Mode: FC_MODE=HIL (Safety-Gated)](https://img.shields.io/badge/Mode-FC__MODE%3DHIL%20%28Safety--Gated%29-blue)](firmware/flight_controller/bringup/CMakeLists.txt)
[![License: Apache-2.0](https://img.shields.io/badge/License-Apache--2.0-blue.svg)](https://www.apache.org/licenses/LICENSE-2.0)

> **Scope:** live MCU-to-host-virtual-plant HIL is verified; physical sensors and actuators are not.
> `FC_MODE=HARDWARE` is blocked by a CMake safety gate. This project is not flight-ready.

## Project progress

| Workstream | Verified today | Next milestone |
|---|---|---|
| Bare-metal C flight-controller core: attitude/rate PID, altitude hold, Quad-X mixer, failsafes, startup self-test | **Complete & verified — 0 compiler warnings** | Continue bench-level regression |
| CRC-16 binary HIL UART protocol, clock sync, and 6-DoF virtual quadcopter plant | **Complete & verified — 9/9 COM5 stages, 79/79 unit tests** | Repeat acceptance after changes |
| Three.js real-time 3D observer (`/`) and mobile touch controller (`/controller`) | **Complete & verified** | Extend operator workflows |
| Onboard FlexPWM RGB motor-control visualizer | **Complete & verified on FRDM-MCXA153** | Keep visual indication separate from actuation |
| Custom 4-layer flight-controller PCB and mechanical airframe CAD | Not started | **Planned — Phase 2** |
| Physical IMU/barometer drivers, ESC PWM, and hardware arming interlock (`FC_MODE=HARDWARE`) | Not implemented | **Intentionally blocked in CMake — safety gate** |

## Closed-loop bench architecture

```mermaid
flowchart LR
    Pilot["Mobile / Browser<br/>/controller"] -->|"WebSocket: pilot_cmd"| Host["Python HIL Bridge<br/>6-DoF Physics + Virtual Sensors"]
    Host <-->|"Binary UART · 115200 baud<br/>SYNC · VIRTUAL_IMU<br/>PILOT_SETPOINT · MOTOR_TELEMETRY"| FC["FRDM-MCXA153<br/>Bare-Metal C Flight Controller"]
    FC --> LED["Onboard FlexPWM<br/>RGB LED Visualizer"]
    Host -->|"WebSocket telemetry / simulation_state"| Observer["Three.js 3D Observer<br/>/"]
```

The host supplies scripted pilot setpoints and simulated onboard IMU/barometer
samples. Physical actuator outputs remain disabled in the reported acceptance.

## Live HIL benchmarks — COM5

Values below are from the committed live acceptance summary and CSV evidence.

| Benchmark | Measured result |
|---|---:|
| Acceptance stages / telemetry samples | **9/9 PASS / 477 samples** |
| Best SYNC RTT / uncertainty | **7.56 ms / 3.78 ms** |
| Host RTT, mean / p99 | **14.04 ms / 14.56 ms** |
| MCU ingress packet age, mean | **7.02 ms** |
| MCU control compute, mean / maximum | **896 us / 997 us** |
| Hover final mean altitude / target | **0.274 m / 0.30 m** |
| Roll disturbance peak / final mean absolute roll | **2.12° / 0.44°** |
| `SENSOR_STALE` failsafe | **Disarmed; all motor commands zero** |
| Verified firmware image | `frdm_mcxa153_uav.elf` |
| Firmware SHA-256 | `56D025F06E59615BDCABEED2F7897BFFD30302C482DE424FD9863FFB4BD9AA4D` |

**Evidence scope:** scripted HIL with virtual sensors on live COM5; physical
actuator outputs disabled. MCU control duration measures `update_hil_motors`
only, not UART parsing or telemetry transmission. These results are not
physical-flight acceptance criteria.

## Onboard RGB FlexPWM visualizer

The LED is an onboard state/command visualizer, **not** a motor output.

| Flight-controller state / command | LED indication |
|---|---|
| Disarmed | Blue |
| Armed / throttle | Green, with a 20% visible floor and throttle-dependent brightness |
| Left roll differential | Green shifts toward Blue as differential increases |
| Right roll differential | Green; brightness responds to throttle and right differential |
| ESTOP / failsafe | Red |

## Repository layout

```text
.
├── .gitattributes
├── .gitignore
├── README.md
└── firmware/
    └── flight_controller/
        └── bringup/
            ├── dashboard/       # Three.js observer and touch controller
            ├── simulation/      # 6-DoF vehicle, sensor, motor, and ESC models
            ├── tests/           # Python unit and integration tests
            ├── scripts/         # Board/probe utilities
            ├── *.c, *.h         # Bare-metal firmware and HIL protocol
            ├── hil_bridge.py    # Live serial bridge and dashboard host
            └── run_hil_acceptance.py
```

### Engineering reports

- [Bring-up guide](firmware/flight_controller/bringup/README.md)
- [HIL validation report](firmware/flight_controller/bringup/HIL_VALIDATION_REPORT.md)
- [Firmware build report](firmware/flight_controller/bringup/FIRMWARE_BUILD_REPORT.md)
- [Flight dynamics validation](firmware/flight_controller/bringup/FLIGHT_DYNAMICS_VALIDATION.md)
- [Timing analysis](firmware/flight_controller/bringup/TIMING_ANALYSIS.md)
- [Replay determinism report](firmware/flight_controller/bringup/REPLAY_DETERMINISM_REPORT.md)
- [Binary HIL protocol](firmware/flight_controller/bringup/protocol.md)

## Quick start (PowerShell)

Commands below assume repository-root as the working directory. Replace the
angle-bracketed toolchain placeholders with paths on your machine.

### 1. Install Python dependencies

```powershell
Set-Location firmware\flight_controller\bringup
py -3.12 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
```

### 2. Configure and build `FC_MODE=HIL`

```powershell
$env:MCUX_SDK_ROOT = '<MCUX_SDK_ROOT>'
$env:ARMGCC_DIR = '<ARMGCC_DIR>'
$env:PYTHON_EXE = '<PYTHON_EXE>'
$env:MCUX_VENV_PATH = Split-Path -Parent $env:PYTHON_EXE
cmake --fresh --preset debug -DFC_MODE=HIL
if ($LASTEXITCODE -ne 0) { throw 'CMake configure failed.' }
cmake --build debug --target frdm_mcxa153_uav
if ($LASTEXITCODE -ne 0) { throw 'Firmware build failed.' }
```

`FC_MODE=HARDWARE` intentionally fails configuration until physical sensor
drivers, ESC/PWM output, and an independent hardware arming interlock are
implemented and validated.

### 3. Flash with LinkServer

Connect the board with propulsion disconnected, set the probe serial, and make
sure `LinkServer.exe` is available on `PATH`:

```powershell
$env:PROBE_SERIAL = '<PROBE_SERIAL>'
$linkServer = (Get-Command LinkServer.exe -ErrorAction Stop).Source
& $linkServer flash -p $env:PROBE_SERIAL MCXA153:FRDM-MCXA153 load '.\debug\frdm_mcxa153_uav.elf'
& $linkServer flash -p $env:PROBE_SERIAL MCXA153:FRDM-MCXA153 verify '.\debug\frdm_mcxa153_uav.elf'
```

### 4. Run the live bridge and dashboard

With the board on its serial port (the verified bench used `COM5`):

```powershell
python hil_bridge.py --port COM5 --baud 115200
```

Open `http://127.0.0.1:8766/` for the 3D observer or
`http://127.0.0.1:8766/controller` for the touch controller. Bridge CSV logs
are local generated files; do not overwrite the retained acceptance evidence.

### 5. Run live acceptance

Keep physical actuators disabled. The run writes its generated outputs under
the ignored `debug/` directory:

```powershell
python run_hil_acceptance.py --port COM5 --baud 115200 `
  --log debug\hil_acceptance_run.csv `
  --summary debug\hil_acceptance_run_summary.json
```

### 6. Run the Python unit suite

```powershell
python -m unittest discover -s tests -q
```

The verified suite result is **79/79 passing**.

## License

Licensed under **Apache-2.0**.
