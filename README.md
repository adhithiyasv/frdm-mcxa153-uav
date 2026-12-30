# FRDM-MCXA153 UAV

This repository contains:

- bare-metal C firmware for an FRDM-MCXA153 HIL flight controller;
- a Python 6-DoF vehicle/sensor/ESC simulator and UART bridge;
- a browser dashboard and touch controller; and
- a KiCad shield design for sensors, receiver, battery sensing, and actuator headers.

The shield is not assembled or electrically validated. The MCU does not run real IMU, barometer, ADC, or ESC drivers. The current firmware mode is HIL only.

## Current status

- `FC_MODE=HIL` is configured by default and `FC_MODE=HARDWARE` is rejected by CMake.
- The 108 Python unit tests pass locally.
- The historical COM5 capture passed 13/13 stages over 490 samples. It used simulated onboard IMU/barometer data and did not enable physical actuator outputs.
- The shield project has ERC 97 warnings and DRC 68 warnings. Neither report has unconnected DRC items or schematic-parity issues.
- No board assembly, sensor test, ESC test, independent inhibit test, or physical-flight test is recorded as passing.

Do not remove the hardware build guard or connect propulsion until [Hardware safety gate](docs/HARDWARE_SAFETY_GATE.md) exit criteria are met.

## Repository map

- `firmware/flight_controller/bringup/`: MCU firmware, HIL protocol, host bridge, dashboard, simulation, and tests.
- `hardware/shield/`: active KiCad project, BOM, pin map, fabrication files, renders, and reports.
- `scripts/`: firmware build and documentation checks.

## Build firmware

Set the SDK and toolchain paths, then run from `firmware/flight_controller/bringup/`:

```powershell
$env:MCUX_SDK_ROOT = '<MCUXpresso SDK path>'
$env:ARMGCC_DIR = '<Arm GNU toolchain path>'
cmake --fresh --preset debug -DFC_MODE=HIL
cmake --build debug --target frdm_mcxa153_uav
```

CMake presets require CMake 3.27 or later. Manual CMake configuration requires 3.22 or later.

The VS Code launch configuration in `firmware/flight_controller/bringup/.vscode/launch.json` uses LinkServer for debugging. No standalone flash command is documented in the repository.

## Test

Run host tests from `firmware/flight_controller/bringup/`:

```powershell
python -m pip install -r requirements.txt
python -m unittest discover -s tests -q
```

Run the documentation check from the repository root:

```powershell
python scripts/check_docs.py
```

## Run HIL

Run one serial client at a time:

```powershell
cd firmware\flight_controller\bringup
python hil_bridge.py --port COM5 --baud 115200
```

Use `run_hil_acceptance.py --port COM5 --baud 115200` for the acceptance runner. HIL motor telemetry is software output and must not be interpreted as ESC PWM.

## Details

- [Firmware and HIL](firmware/flight_controller/bringup/README.md)
- [Wire protocol](firmware/flight_controller/bringup/protocol.md)
- [Shield design](hardware/shield/README.md)
- [Connector pinout](hardware/shield/PINOUT.md)
- [Hardware safety gate](docs/HARDWARE_SAFETY_GATE.md)

Licensed under [Apache-2.0](LICENSE).
