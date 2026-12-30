# FRDM-MCXA153 UAV

I’m building a quadcopter flight controller around the NXP FRDM-MCXA153 to understand the whole system: firmware, simulation, and hardware.

Right now, the project runs in **hardware-in-the-loop (HIL)** mode. Bare-metal C firmware runs on the MCU, while a Python 6-DoF simulator supplies the aircraft and sensor data over UART. A browser dashboard and touch controller let me observe and interact with the simulation. I’ve also designed a KiCad expansion shield for sensors, a receiver, battery sensing, and actuator connections.

**The shield has not been assembled or electrically validated. The project has not flown.**

## Shield design (REV-A)

| Side view | Top view |
|---|---|
| ![3D side view of the FRDM-MCXA153 shield](hardware/shield/images/3dsideview.png) | ![3D top view of the FRDM-MCXA153 shield](hardware/shield/images/3dtopview.png) |

![PCB layout of the FRDM-MCXA153 shield](hardware/shield/images/pcb.png)

These are design renders, not photographs of an assembled or tested board. See the [shield documentation](hardware/shield/README.md) and [connector pinout](hardware/shield/PINOUT.md) for more detail.

## Current status

- `FC_MODE=HIL` is the default. CMake rejects `FC_MODE=HARDWARE`.
- All **108 Python unit tests** pass locally.
- A historical COM5 capture passed **13/13 HIL acceptance stages** over 490 samples. It used simulated IMU and barometer data and did not enable physical actuator outputs.
- The shield currently reports **97 ERC warnings and 68 DRC warnings**. Neither report contains unconnected DRC items or schematic-parity issues.
- Board assembly, physical sensor and ESC tests, an independent inhibit test, and flight testing have **not** been recorded as passing.

The MCU does not yet run real IMU, barometer, ADC, or ESC drivers. Complete the exit criteria in the [hardware safety gate](docs/HARDWARE_SAFETY_GATE.md) before enabling a hardware build or connecting propulsion.

## Repository map

| Path | What you’ll find |
|---|---|
| `firmware/flight_controller/bringup/` | MCU firmware, HIL protocol, UART bridge, simulation, dashboard, and tests |
| `hardware/shield/` | KiCad project, BOM, pin map, fabrication files, renders, and reports |
| `scripts/` | Firmware build and documentation checks |

## Build the firmware

Set the MCUXpresso SDK and Arm GNU toolchain paths, then run these commands from `firmware/flight_controller/bringup/`:

```powershell
$env:MCUX_SDK_ROOT = '<MCUXpresso SDK path>'
$env:ARMGCC_DIR = '<Arm GNU toolchain path>'
cmake --fresh --preset debug -DFC_MODE=HIL
cmake --build debug --target frdm_mcxa153_uav
```

CMake presets require CMake 3.27 or later. Manual CMake configuration requires CMake 3.22 or later.

The VS Code launch configuration in `firmware/flight_controller/bringup/.vscode/launch.json` uses LinkServer for debugging. The repository does not document a standalone flash command.

## Run the tests

From `firmware/flight_controller/bringup/`:

```powershell
python -m pip install -r requirements.txt
python -m unittest discover -s tests -q
```

Run the documentation check from the repository root:

```powershell
python scripts/check_docs.py
```

## Run HIL

With the HIL firmware running on the board, start the bridge from `firmware/flight_controller/bringup/`:

```powershell
python hil_bridge.py --port COM5 --baud 115200
```

To run the acceptance sequence instead:

```powershell
python run_hil_acceptance.py --port COM5 --baud 115200
```

Replace `COM5` with your board’s serial port, and use only one serial client at a time. HIL motor telemetry contains software commands; it is **not ESC PWM**.

## Documentation

- [Firmware and HIL guide](firmware/flight_controller/bringup/README.md)
- [Wire protocol](firmware/flight_controller/bringup/protocol.md)
- [Shield design](hardware/shield/README.md)
- [Connector pinout](hardware/shield/PINOUT.md)
- [Hardware safety gate](docs/HARDWARE_SAFETY_GATE.md)

Licensed under [Apache-2.0](LICENSE).
