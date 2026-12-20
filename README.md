# FRDM-MCXA153 UAV

A bare-metal flight controller prototype for the NXP FRDM-MCXA153. The MCU runs attitude, rate and altitude control, the mixer, arming and failsafes. A Python script on the PC stands in for the aircraft: it simulates a 6-DoF vehicle and talks to the board over UART using a binary protocol.

I've also designed a Rev A shield that routes out the sensors, receiver, battery monitor and motor outputs I plan to use. It's a PCB design only. I haven't assembled one, so nothing here has been flown or run against real sensors or ESCs.

![Isometric KiCad render of the Rev A shield](hardware/shield/images/3dsideview.png)

*KiCad render of the design, not a photo of a built board.*

## Where things stand

**Historical validation:** the checked-in `v0.1.0` evidence records HIL firmware on the FRDM-MCXA153, 91 passing Python tests, and a COM5 acceptance run of 13/13 stages over 490 telemetry samples. These results predate the current worktree changes and are retained as historical evidence; they do not validate the current source.

**What doesn't exist yet:** drivers for the real IMU, barometer and ESCs. The shield has no assembled-board testing, no electrical tests, and no independent actuator inhibit. HIL motor outputs are just numbers; nothing drives ESC PWM.

**Historical build details (`v0.1.0`):** Arm GNU GCC 14.2.1, zero warnings. Flash use is 67,456 of 130,560 B (`m_text`), RAM is 7,832 of 24,576 B (`m_data`), stack is `0x1000`. ELF SHA-256: `76F59CAD7A56617457567456D9BFBDAFC28A8CCD05751D5A4AC380FF7D41F513`.

**Shield:** two-layer KiCad design with 0 ERC errors and 0 DRC errors (warnings remain).

### Clock speed

The MCXA153 can run at up to 96 MHz, but this build boots from the on-chip 12 MHz oscillator (`BOARD_BootClockFRO12M()`) and never touches the clock tree. The live capture measures about 12.061 MHz.

### Timing

From the canonical historical capture:

- `update_hil_motors()` takes 889 µs on average and 996 µs at worst.
- The control period is 15.114 ms on average and 24.486 ms at worst. 337 of 478 periods came in over 15 ms.
- Clock-sync uncertainty is ±3.824 ms.

These are numbers for the HIL path. They don't say anything about hard real-time flight performance.

## Why the loop is slower than the compute

The UART is the bottleneck, not the controller. One control exchange is:

| Frame | Size |
|---|---:|
| `PILOT_SETPOINT` | 22 B |
| `VIRTUAL_IMU` | 41 B |
| `MOTOR_TELEMETRY` response | 55 B |
| **Total** | **118 B** |

At 115200 baud, 8N1, every byte takes 10 bit times, so 118 bytes is about 10.24 ms on the wire. That's before you add host scheduling, USB/UART buffering, MCU processing and the telemetry reply. It accounts for most of the ~15 ms loop even though the controller itself only needs about 0.9 ms.

## Architecture

```text
Browser controller -> dashboard_server.py -> hil_bridge.py -> binary UART -> MCU
Browser observer   <- dashboard_server.py <- hil_bridge.py <- binary UART <- MCU

Virtual plant and sensors -> hil_bridge.py
MCU motor telemetry       -> hil_bridge.py -> virtual ESC model
```

The host steps the virtual plant at 500 Hz, sends virtual IMU samples at 100 Hz and pilot setpoints at 50 Hz. Those are targets, not guarantees. The MCU owns the estimator, PID loops, altitude controller, mixer and all safety decisions.

## Repository layout

| Path | What's in it |
|---|---|
| `firmware/flight_controller/bringup/` | MCU firmware, binary protocol, host bridge, acceptance runner, simulation |
| `firmware/flight_controller/bringup/tests/` | Python tests for the protocol, harness, bridge, dashboard and simulation |
| `hardware/shield/` | Rev A KiCad project, fab files, reports, pin map, bring-up notes |
| `hardware/shield/reports/` | KiCad ERC/DRC reports and board inventory |
| `docs/` | Hardware safety policy and design constraints |
| `scripts/` | Firmware build and docs validation |
| `.github/workflows/ci.yml` | Host tests and doc-link checks |

## Firmware mode

`CMakeLists.txt` only accepts `FC_MODE=HIL`. If you set `FC_MODE=HARDWARE`, configuration stops with an error, because there are no physical sensor drivers, no actuator PWM and no independently validated arming interlock yet.

## Rev A shield

| 3D top render | Routed board |
|---|---|
| ![Top KiCad render](hardware/shield/images/3dtopview.png) | ![Routed Rev A PCB](hardware/shield/images/pcb.png) |

The shield has no onboard 3.3 V regulator, no propulsion power distribution and no independent PWM inhibit. The J14 arm switch is just a GPIO request, not a hardware inhibit. The [pin map](hardware/shield/PINOUT.md) lists header aliases and what each interface is meant for, and the [shield guide](hardware/shield/README.md) covers the rest.

**Fab files:** [schematic PDF](hardware/shield/schematic.pdf) · [BOM](hardware/shield/BOM.csv) · [Gerbers and drills](hardware/shield/gerber.zip)

KiCad reports 0 ERC and 0 DRC errors, but warnings remain. None of this replaces testing an assembled board.

## Build, test, run

Host tests, from the bring-up directory:

```powershell
Set-Location firmware\flight_controller\bringup
python -m pip install -r requirements.txt
python -m unittest discover -s tests -q
```

HIL firmware, using the MCUXpresso SDK and Arm GNU toolchain (or run `scripts\build_firmware.ps1 -Clean` from the repo root):

CMake 3.27 or newer is required for the included configure-preset schema. The `CMakeLists.txt` manual-configure minimum remains 3.22.

```powershell
$env:MCUX_SDK_ROOT = '<path-to-MCUXpresso-SDK>'
$env:ARMGCC_DIR = '<path-to-Arm-GNU-toolchain>'
Set-Location firmware\flight_controller\bringup
cmake --fresh --preset debug -DFC_MODE=HIL
cmake --build debug --target frdm_mcxa153_uav
```

Only run one serial client at a time:

```powershell
python hil_bridge.py --port COM5 --baud 115200
python run_hil_acceptance.py --port COM5 --baud 115200
```

`hil_bridge.py` serves the 3D viewer at `http://127.0.0.1:8766/` and the touch controller at `http://127.0.0.1:8766/controller`. My latest COM5 run is checked in as [hil_acceptance_com5_live_summary.json](firmware/flight_controller/bringup/hil_acceptance_com5_live_summary.json) and [hil_acceptance_com5_live.csv](firmware/flight_controller/bringup/hil_acceptance_com5_live.csv). The wire format is in [protocol.md](firmware/flight_controller/bringup/protocol.md).

## Next steps

1. Get the real IMU and barometer drivers working, with self-tests and calibration data to back them up.
2. Assign FlexPWM channels, sort out ESC signaling, and add a fail-safe actuator inhibit.
3. Add a hardware ESTOP, power monitoring, and measure current and voltage on the bench.
4. Replace the packet-triggered HIL loop with a real-time scheduler, but only after timing and fault-injection tests pass.
5. Check the assembled shield: connector pin mux, receiver UART, and battery measurement under real supply conditions.

## More docs

- [Firmware and HIL bring-up](firmware/flight_controller/bringup/README.md)
- [Binary UART protocol](firmware/flight_controller/bringup/protocol.md)
- [Shield details](hardware/shield/README.md)
- [Pin map](hardware/shield/PINOUT.md)
- [Hardware safety gate](docs/HARDWARE_SAFETY_GATE.md)
- [Flight dynamics validation](firmware/flight_controller/bringup/FLIGHT_DYNAMICS_VALIDATION.md)
- [Replay determinism report](firmware/flight_controller/bringup/REPLAY_DETERMINISM_REPORT.md)

Licensed under [Apache-2.0](LICENSE).
