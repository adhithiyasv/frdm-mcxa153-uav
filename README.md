# FRDM-MCXA153 UAV

Bare-metal C flight-control firmware runs on the NXP FRDM-MCXA153 (Cortex-M33, no hardware FPU). A Python host runs the 6-DoF HIL plant and dashboard; a custom two-layer Rev A shield provides external sensor, receiver, ESC-signal, and power-monitor interfaces.

## Status

| Phase 1: implemented and checked | Phase 2: not yet validated |
|---|---|
| 82/82 Python unit and mock-HIL tests pass. Live MCU HIL on COM5 passed 9/9 stages over 477 telemetry samples. | Physical IMU and barometer drivers, ELRS receiver integration, ESC PWM, an independent actuator inhibit/ESTOP, board assembly, and bench validation remain outstanding. |
| Rev A shield fabrication package submitted. KiCad 10 CLI ERC/DRC results are in the [shield README](hardware/shield/README.md). | The shield is an expansion PCB, not an assembled standalone controller. HIL results do not establish physical flight performance. |

`FC_MODE=HARDWARE` remains blocked in CMake. Current firmware runs in HIL mode; no physical motor outputs are implemented.

## System paths

```text
[Touch controller] --pilot_cmd--> [dashboard_server.py] --pilot input--> [hil_bridge.py]
[Three.js observer] <--telemetry/state-- [dashboard_server.py] <--telemetry/state-- [hil_bridge.py]

[FRDM-MCXA153 MCU] --MOTOR_TELEMETRY / binary UART--> [hil_bridge.py]
[FRDM-MCXA153 MCU] <--VIRTUAL_IMU + PILOT_SETPOINT / binary UART-- [hil_bridge.py]

[hil_bridge.py] --numerical motor commands--> [Virtual ESCs + 6-DoF plant]
[hil_bridge.py] <--virtual sensor samples---- [Virtual ESCs + 6-DoF plant]
```

```text
                         FRDM-MCXA153 / MCU
       +------------------------------------------------------+
       | SPI1 intent <--> J5 external ICM-42688-P breakout    |
       | I2C0       <--> J6 BMP388 / J15 auxiliary I2C        |
       | UART2      <--> J11 ELRS receiver                    |
       | ADC        <---- J4-2 <---- J13 battery divider      |
       | GPIO       <---- J2-2 <---- J14 arm request          |
       | GPIO       ----> J1-6 ----> Q1 ----> J16 buzzer      |
       | PWM intent ----> J7-J10 ESC signal pins only          |
       +--------------------------+---------------------------+
                                  |
                      J1-J4 FRDM headers / shield

       J12 regulated 5 V UBEC --> D1 --> shield SYS-5V
       FRDM 3.3 V rail ---------> shield sensor interfaces
```

The host advances the virtual plant at a configured 500 Hz, sends virtual sensor samples at 100 Hz, and sends pilot setpoints at 50 Hz. The MCU runs its HIL control update on accepted sensor packets after calibration; its deadline counter increments when a control period exceeds 15 ms. These are configured rates and a measurement threshold, not timing guarantees. Shield net names show intended routing; they do not prove MCU mux configuration.

## Current measurements

| Live COM5 HIL result, 2026-12-14 | Value |
|---|---:|
| Acceptance stages / telemetry samples | 9/9 / 477 |
| Hover mean altitude / target | 0.264895 m / 0.300 m |
| Disturbance roll peak / final mean absolute roll | 2.109963° / 0.371650° |
| Mean host round-trip time | 14.082125 ms |
| Mean MCU control duration | 892.193 µs |
| `SENSOR_STALE` response | Disarmed; `[0, 0, 0, 0]` |
| Deadline counter / mean control period | 346 / 15,157 µs |

The control-duration figure covers `update_hil_motors`, not UART parsing or telemetry transmission. The 346 deadline counts and 15.157 ms mean period do not establish hard real-time operation. The browser controller and observer were separately exercised on COM5 for arming, virtual flight, orbit camera, and immediate ESTOP cutoff.

| HIL build resource | Used / available |
|---|---:|
| `m_text` Flash | 66,272 / 130,560 B (50.76%) |
| `m_data` RAM | 5,184 / 24,576 B (21.09%) |

Built with Arm GNU GCC 14.2.1 and zero compiler warnings. The ELF hash is recorded once in the [firmware bring-up page](firmware/flight_controller/bringup/README.md).

## Build, test, and run

Host dependencies and tests need no board. From the repository root:

```powershell
Set-Location (git rev-parse --show-toplevel)
Set-Location firmware\flight_controller\bringup
py -3.12 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python -m unittest discover -s tests -q
```

For the HIL build, set the SDK, Arm GNU toolchain, and MCUX Python environment paths. Run the CMake preset from `firmware\flight_controller\bringup`:

```powershell
Set-Location (git rev-parse --show-toplevel)
$env:MCUX_SDK_ROOT = '<path-to-MCUXpresso-SDK>'
$env:ARMGCC_DIR = '<path-to-Arm-GNU-toolchain>'
$env:PYTHON_EXE = '<path-to-MCUX-Python>\python.exe'
$env:MCUX_VENV_PATH = Split-Path -Parent $env:PYTHON_EXE
Set-Location firmware\flight_controller\bringup
cmake --fresh --preset debug -DFC_MODE=HIL
cmake --build debug --target frdm_mcxa153_uav
```

The root wrapper performs the same configure/build and prints the ELF SHA-256. From the repository root, with the same environment variables set:

```powershell
Set-Location (git rev-parse --show-toplevel)
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\build_firmware.ps1 -Clean
```

The repository does not specify a verified flashing command or debug-probe configuration. Flash `firmware\flight_controller\bringup\debug\frdm_mcxa153_uav.elf` with your configured FRDM-MCXA153 debug setup, then check for the firmware greeting. Live HIL commands below require the board on COM5 at 115200 baud; run the bridge and acceptance runner separately because both use the serial port.

```powershell
Set-Location (git rev-parse --show-toplevel)
Set-Location firmware\flight_controller\bringup
python hil_bridge.py --port COM5 --baud 115200
```

```powershell
Set-Location (git rev-parse --show-toplevel)
Set-Location firmware\flight_controller\bringup
python run_hil_acceptance.py --port COM5 --baud 115200
```

The bridge serves the [Three.js observer](http://127.0.0.1:8766/) and [touch controller](http://127.0.0.1:8766/controller).

## Design and evidence

- [Firmware and HIL bring-up](firmware/flight_controller/bringup/README.md) · [binary protocol](firmware/flight_controller/bringup/protocol.md)
- [Shield overview](hardware/shield/README.md) · [full pin map](hardware/shield/PINOUT.md) · [component functions](hardware/shield/docs/component_functions.md) · [bench checklist](hardware/shield/BRINGUP_CHECKLIST.md)
- [Hardware safety gate](docs/HARDWARE_SAFETY_GATE.md) · [virtual-plant experiments](firmware/flight_controller/bringup/FLIGHT_DYNAMICS_VALIDATION.md) · [replay determinism](firmware/flight_controller/bringup/REPLAY_DETERMINISM_REPORT.md)
- Shield files: [schematic PDF](hardware/shield/schematic.pdf) · [BOM](hardware/shield/BOM.csv) · [Gerber ZIP](hardware/shield/gerber.zip)
- Live run: [COM5 summary](firmware/flight_controller/bringup/hil_acceptance_com5_live_summary.json) · [CSV log](firmware/flight_controller/bringup/hil_acceptance_com5_live.csv)

Licensed under [Apache-2.0](LICENSE).
