# Firmware and HIL bring-up

The FRDM-MCXA153 runs the controller in `FC_MODE=HIL`. The Python host supplies virtual sensor data, runs the 6-DoF plant, and exchanges binary UART frames with the MCU. Hardware mode stays rejected until physical sensor and ESC HALs and an independently validated actuator inhibit/ESTOP exist.

## Code map

| File | Role |
|---|---|
| `frdm_mcxa153_uav.c` | Startup, UART polling, binary/ASCII dispatch, telemetry, and status LED |
| `flight_controller.c` | Sensor-to-control pipeline, arming, altitude hold, failsafes, and motor commands |
| `imu_processing.c` | Ten-sample stationary calibration and complementary roll/pitch estimation |
| `pid.c`, `motor_mixer.c` | Bounded PID loops and normalized Quad-X mixing |
| `sensor_hal_hil.c`, `actuator_hal_hil.c` | Virtual IMU conversion and numerical command gate; no physical sensor/PWM driver |
| `hil_protocol.c`, `hil_protocol.py` | Version-1 binary frame encode/decode |
| `hil_bridge.py` | Serial bridge, 6-DoF plant, pilot forwarding, logging, and replay |
| `dashboard_server.py` | HTTP/WebSocket observer and pilot controller |
| `simulation/` | Virtual sensors, rigid-body, ESC, motor, propeller, and replay models |

## Control path

The IMU calibration accepts ten consecutive samples with gyro magnitude below 0.15 rad/s and acceleration magnitude between 7.0 and 12.5 m/s²; a moving sample restarts the count. The estimator integrates gyro rates in rad/s, applies accelerometer correction to roll/pitch only within 0.75–1.25 g, and uses a 0.5 s complementary-filter time constant. Yaw is gyro-integrated without an absolute reference.

Roll and pitch setpoints and estimates are in degrees. The attitude P loops use `Kp=0.08` and produce desired rates clamped to ±3 rad/s. The rate loops compare gyro rates in rad/s: roll/pitch PID `(0.35, 0.08, 0.002)`, yaw PID `(0.30, 0.05, 0)`. These are HIL settings, not flight-tuned gains.

The first valid pressure sample establishes a reference. Relative altitude is `-8434.5 * ln(pressure / reference)` metres; estimated vertical velocity is low-pass filtered with a 0.20 s time constant. HIL altitude hold uses `0.110 + 0.045 * altitude_error_m - 0.050 * vertical_velocity_m_s`, clamped to `[0, 0.70]`. Direct throttle is normalized to `[0, 1]`. The Quad-X mixer adds/subtracts up to 250 normalized command counts per axis around `throttle * 1000`, clamps each motor to `[0, 1000]`, and outputs zero while disarmed.

The live MCU HIL update runs on an accepted `VIRTUAL_IMU` packet after calibration. Host physics is configured for 500 Hz, virtual sensor transmission for 100 Hz, and pilot transmission for 50 Hz. Those are scheduler targets, not achieved real-time rates.

## Arming, freshness, and outputs

| Gate or timeout | Owner | Behavior |
|---|---|---|
| HIL sensor age > 150 ms | MCU | Disarm and zero numerical motor commands with `SENSOR_STALE` |
| HIL pilot age > 300 ms while armed | MCU | Disarm and zero numerical motor commands with `SENSOR_STALE` |
| Web controller command age >= 250 ms | `hil_bridge.py` | Clear pilot control, disarm the virtual vehicle, send MCU `DISARM`, and require a new arm request |
| MCU telemetry age > 500 ms | `hil_bridge.py` | Treat UART telemetry as stale and block arming |
| Control period > 15 ms | MCU counter | Increment a diagnostic deadline-miss counter; it does not schedule the control loop |

MCU arming requires completed IMU calibration, fresh sensor data, a recent pilot setpoint, and no latched failsafe. The host additionally requires a pilot owner, connected UART, fresh MCU telemetry/sensors/setpoint, and throttle at or below 5%. ESTOP disarms and latches; MCU `RESET` clears the latch only with calibration, fresh sensor data, and a pilot setpoint no older than 300 ms. Reset leaves the controller disarmed; a new arm request is needed. A stale sensor always zeros the HIL motor values.

The RGB LED is a visual status/motor-command display, not an ESC output. Its motor visualization uses FlexPWM0 modules 0 and 1; the shield's proposed ESC signals also use FlexPWM resources, so channel ownership must be resolved before any physical PWM implementation.

## Current build and COM5 evidence

The 2026-12-14 HIL ELF SHA-256 is `199DF9697372B238FF93961C00000DDA6F0B9978F41400D1C9D5434E7770D9E8`. The build used Arm GNU GCC 14.2.1 with zero compiler warnings: `m_text` is 66,272/130,560 B (50.76% Flash) and `m_data` is 5,184/24,576 B (21.09% RAM).

The Python suite passed **82/82**. The retained COM5 run at 115200 baud passed **9/9 stages over 477 samples**, using scripted pilot setpoints and virtual onboard sensors with physical actuator outputs disabled. From [the summary JSON](hil_acceptance_com5_live_summary.json): mean hover altitude was 0.264895 m against a 0.300 m target; disturbance roll peaked at 2.109963° and recovered to 0.371650° final mean absolute roll; mean host RTT was 14.082125 ms; mean MCU control duration was 892.193 µs. `SENSOR_STALE` disarmed with `[0, 0, 0, 0]`.

The deadline counter reached 346 and mean MCU control period was 15,157 µs. The 892.193 µs duration measures `update_hil_motors`; it excludes UART parsing and telemetry transmission. These measurements do not establish hard real-time behavior. The [CSV log](hil_acceptance_com5_live.csv) retains the sample-by-sample run.

## Build and run

Install the MCUXpresso SDK, Arm GNU toolchain, and MCUX Python environment. Set `MCUX_SDK_ROOT`, `ARMGCC_DIR`, `PYTHON_EXE`, and `MCUX_VENV_PATH`, then run from this directory:

```powershell
cmake --fresh --preset debug -DFC_MODE=HIL
cmake --build debug --target frdm_mcxa153_uav
```

From the repository root, the equivalent wrapper is:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\build_firmware.ps1 -Clean
```

For host-only tests, from this directory:

```powershell
python -m pip install -r requirements.txt
python -m unittest discover -s tests -q
```

After flashing with the locally configured FRDM-MCXA153 debug setup, run the live bridge or acceptance runner from this directory:

```powershell
python hil_bridge.py --port COM5 --baud 115200
python run_hil_acceptance.py --port COM5 --baud 115200
```

The bridge and acceptance runner both need the board on COM5 and must not run against the same port at the same time. See [protocol.md](protocol.md) for wire details and [the root README](../../../README.md) for dashboard URLs and the missing repository flash procedure.
