# FRDM-MCXA153 UAV

An open-source quadcopter controller in bare-metal C for the NXP FRDM-MCXA153 (Arm Cortex-M33, no hardware FPU). A Python host closes the loop with a 6-DoF virtual aircraft; a Three.js observer and browser touch controller provide live interaction. A custom two-layer Rev A shield routes the external interfaces for the next stage of hardware development.

![Isometric KiCad render of the FRDM-MCXA153 Rev A expansion shield](hardware/shield/images/3dsideview.png)

*Rev A KiCad render. The fabrication package has been submitted; this is not a photograph of an assembled board.*

## Project state

| Area | Verified or available | Next hardware step |
|---|---|---|
| Flight controller | `FC_MODE=HIL` on FRDM-MCXA153; calibration, attitude/rate control, altitude hold, Quad-X mixing, failsafes, and numerical motor commands | Physical sensor and ESC PWM HALs; timer-driven scheduling |
| HIL and UI | 82/82 Python tests; 9/9 live COM5 acceptance stages on the MCU over 477 telemetry samples. Observer and touch controls exercised live. | Bench characterization with real sensors and actuators |
| Rev A shield | Routed two-layer, 1.6 mm design; prototype fabrication package submitted; KiCad CLI reports 0 ERC errors and 0 DRC errors | Assembly, electrical tests, and an independent actuator inhibit |

`FC_MODE=HARDWARE` is intentionally rejected in [CMake](firmware/flight_controller/bringup/CMakeLists.txt). The current firmware sends motor values to *virtual* ESCs; it has no validated physical sensor drivers or ESC outputs. The shield arm switch is a GPIO request, not an independent ESTOP circuit.

## Measured on the MCU

The [retained COM5 acceptance run](firmware/flight_controller/bringup/hil_acceptance_com5_live_summary.json) used scripted pilot inputs and virtual IMU/barometer samples over 115200-baud binary UART. Flight-control computation ran on FRDM-MCXA153 silicon; the aircraft, ESCs, and sensors were virtual.

| Live HIL measurement | Result |
|---|---:|
| Acceptance stages / MCU telemetry samples | **9/9 / 477** |
| Hover mean altitude / target | 0.265 m / 0.300 m |
| Disturbance roll, peak → final mean absolute | 2.11° → 0.37° |
| Mean host round-trip time | 14.08 ms |
| Mean MCU control compute | 892 µs |
| `SENSOR_STALE` response | Disarmed; motor values `[0, 0, 0, 0]` |
| Deadline-miss counter / mean control period | 346 / 15.157 ms |

Control compute measures `update_hil_motors`; it excludes UART parsing and telemetry transmission. The deadline counter and observed period characterize this USB/UART HIL path, not a hard real-time or flight guarantee. [Sample-by-sample CSV](firmware/flight_controller/bringup/hil_acceptance_com5_live.csv) · [wire protocol](firmware/flight_controller/bringup/protocol.md).

The clean HIL build used Arm GNU GCC 14.2.1 with zero compiler warnings: `m_text` **66,272 / 130,560 B** (50.76% Flash) and `m_data` **5,184 / 24,576 B** (21.09% RAM). The ELF SHA-256 is recorded in the [firmware bring-up guide](firmware/flight_controller/bringup/README.md).

## Architecture

```text
Touch controller --pilot_cmd--> dashboard_server.py --pilot--> hil_bridge.py
Three.js observer <--state---- dashboard_server.py <--state-- hil_bridge.py

[Virtual ESCs + 6-DoF plant] <--> [hil_bridge.py] <== binary UART ==> [FRDM-MCXA153]
      sensors --> bridge                VIRTUAL_IMU / PILOT_SETPOINT --> MCU
      motor values <-- bridge          MOTOR_TELEMETRY <-- MCU
```

The host advances the virtual plant at a configured **500 Hz**, sends virtual sensor packets at **100 Hz**, and sends pilot packets at **50 Hz**. Accepted sensor packets trigger MCU HIL control updates after calibration. These are configured rates, not measured scheduling guarantees. The MCU owns the complementary attitude estimator, attitude/rate PID, altitude controller, mixer, and disarm decisions. The [firmware guide](firmware/flight_controller/bringup/README.md) records gains, timeouts, and timing limits.

## Rev A expansion shield

| 3D top render | Routed two-layer board |
|---|---|
| ![Top KiCad render showing shield connector and component placement](hardware/shield/images/3dtopview.png) | ![KiCad board view showing the routed Rev A PCB](hardware/shield/images/pcb.png) |

*Design views, not assembled-board photographs. The 3D renders show placement; the routed view shows PCB artwork.*

| Shield interface | Routed connection |
|---|---|
| IMU | J5: external ICM-42688-P breakout, SPI1 intent and interrupt |
| Pressure / expansion | J6: external BMP388; J15: auxiliary I2C0, sharing 3.3 V SDA/SCL and pull-ups |
| Actuators / receiver | J7–J10: four ESC signal + ground connectors, centre pins NC; J11: UART2 ExpressLRS receiver interface |
| Power / monitoring | J12: regulated 5 V UBEC through series 1N5819 to `SYS-5V`; J13: 4S battery *measurement* input through a 100 kΩ / 20 kΩ divider and BAT85 clamp |
| Controls / indication | J14: P3-15 arm-request GPIO; J16: 5 V buzzer output via PN2222A and 1N4148 flyback diode |

The divider's ideal transfer is `V_ADC = V_BAT / 6` (2.8 V at a fully charged 16.8 V 4S pack). The shield has **no onboard 3.3 V regulator, propulsion-power distribution, or independent PWM inhibit**. It draws 3.3 V from the FRDM board; the series 5 V diode does not itself prove USB isolation. PCB net labels do not establish MCU pin mux or breakout compatibility. See the [full pin map](hardware/shield/PINOUT.md), [electrical details](hardware/shield/README.md), and [bench checklist](hardware/shield/BRINGUP_CHECKLIST.md).

**Fabrication files:** [schematic PDF](hardware/shield/schematic.pdf) · [BOM](hardware/shield/BOM.csv) · [Gerbers and drills](hardware/shield/gerber.zip). The KiCad 10 CLI reports record **0 ERC errors / 97 warnings**, **0 DRC errors / 68 warnings**, **0 unconnected items**, and **0 schematic parity issues**. These checks do not replace physical assembly and electrical testing.

## Build, test, and run

Each PowerShell block starts from anywhere inside the repository. Host tests do not need a board:

```powershell
Set-Location (git rev-parse --show-toplevel)
Set-Location firmware\flight_controller\bringup
py -3.12 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python -m unittest discover -s tests -q
```

For the HIL firmware, install the MCUXpresso SDK and Arm GNU toolchain, then supply their paths and the MCUX Python environment:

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

The repository-root [build wrapper](scripts/build_firmware.ps1) checks prerequisites and prints the ELF hash:

```powershell
Set-Location (git rev-parse --show-toplevel)
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\build_firmware.ps1 -Clean
```

Flash `firmware\flight_controller\bringup\debug\frdm_mcxa153_uav.elf` using your configured FRDM-MCXA153 debug setup. The repository does not yet specify a verified flashing command. With the flashed board connected, run **one** serial client at a time on the appropriate COM port (COM5 in the retained run):

```powershell
Set-Location (git rev-parse --show-toplevel)
Set-Location firmware\flight_controller\bringup
python hil_bridge.py --port COM5 --baud 115200
```

The bridge serves the [3D observer](http://127.0.0.1:8766/) and [touch controller](http://127.0.0.1:8766/controller). To repeat scripted live acceptance, stop the bridge and run:

```powershell
Set-Location (git rev-parse --show-toplevel)
Set-Location firmware\flight_controller\bringup
python run_hil_acceptance.py --port COM5 --baud 115200
```

## Further reading

- [Firmware and HIL bring-up](firmware/flight_controller/bringup/README.md) · [binary UART protocol](firmware/flight_controller/bringup/protocol.md)
- [Shield details](hardware/shield/README.md) · [pinout](hardware/shield/PINOUT.md) · [component functions](hardware/shield/docs/component_functions.md) · [bring-up checklist](hardware/shield/BRINGUP_CHECKLIST.md)
- [Hardware safety gate](docs/HARDWARE_SAFETY_GATE.md) · [virtual-plant experiments](firmware/flight_controller/bringup/FLIGHT_DYNAMICS_VALIDATION.md) · [replay determinism](firmware/flight_controller/bringup/REPLAY_DETERMINISM_REPORT.md)

Licensed under [Apache-2.0](LICENSE).
