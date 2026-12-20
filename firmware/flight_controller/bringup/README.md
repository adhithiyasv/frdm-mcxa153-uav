# Firmware and HIL bring-up

The FRDM-MCXA153 firmware receives virtual sensor frames over UART and returns motor commands to the Python host. In `FC_MODE=HIL`, the MCU runs estimation, control, mixing, arming, and failsafe handling; it does not drive physical ESC PWM.

`FC_MODE=HARDWARE` is blocked at CMake configuration. Physical sensor drivers, actuator PWM, and an independently validated arming interlock are not implemented. See the [hardware safety gate](../../../docs/HARDWARE_SAFETY_GATE.md) before considering hardware mode.

## Code map

| File | Role |
|---|---|
| `frdm_mcxa153_uav.c` | Startup, UART polling, binary/text dispatch, telemetry, and status LED |
| `flight_controller.c` | Sensor pipeline, arming, altitude hold, failsafes, and motor commands |
| `imu_processing.c` | Stationary calibration and complementary roll/pitch estimation |
| `pid.c`, `motor_mixer.c` | PID loops and normalized Quad-X mixing |
| `sensor_hal_hil.c`, `actuator_hal_hil.c` | Virtual sensor conversion and numerical command gate |
| `hil_protocol.c`, `hil_protocol.py` | Version-1 binary frame encode/decode and host mock |
| `hil_bridge.py` | Serial bridge, 6-DoF plant, pilot forwarding, logging, and replay |
| `dashboard_server.py` | HTTP/WebSocket observer and touch controller |
| `simulation/` | Virtual sensors, rigid-body dynamics, ESC, motor, propeller, and replay models |

## Control path

Calibration takes ten consecutive stationary samples. Gyro magnitude must stay below 0.15 rad/s and acceleration magnitude between 7.0 and 12.5 m/s². Any moving sample resets the count.

The estimator calculates roll and pitch from the accelerometer, then applies gravity correction only when acceleration magnitude is between 0.95 g and 1.05 g. Its complementary-filter time constant is 0.5 s. Gyro body rates are converted to 3-2-1 Euler rates; samples near the pitch singularity are rejected. Yaw is integrated from the gyro and has no absolute reference.

The attitude P loops use `Kp=0.06` and clamp requested rates to +/-3 rad/s. Roll/pitch rate PID gains are `(0.12, 0, 0.006)`; yaw gains are `(1.50, 0.05, 0)`. Rate-loop output is clamped to `[-1, 1]`. These are HIL tuning values, not flight-qualified gains.

The first pressure sample establishes the altitude reference. Relative altitude is `-8434.5 * ln(pressure / reference)` metres. Vertical velocity uses a 0.20 s low-pass filter. HIL altitude hold uses `0.395 + 0.045 * altitude_error_m - 0.050 * vertical_velocity_m_s`, clamped to `[0, 0.70]`. The Quad-X mixer adds or subtracts up to 250 command counts per axis around throttle, clamps each motor to `[0, 1000]`, and zeros all outputs while disarmed.

An accepted `VIRTUAL_IMU` packet triggers the MCU control update. The host targets a 500 Hz physics step, 100 Hz sensor transmission, and 30 Hz pilot transmission. These are scheduling targets, not real-time guarantees.

## Arming and reset behavior

Binary `HIL_PACKET_COMMAND` ARM requires:

- IMU calibration is complete.
- A valid sensor packet no older than 150 ms.
- A pilot setpoint no older than 300 ms.
- Requested throttle no greater than 5%.
- The ESTOP latch is clear.

The legacy ASCII `COMMAND,ARM` path is available only before binary HIL mode starts. `SYNC` selects the binary session; ASCII commands are then rejected. This text path is for compatibility and does not replace the binary safety gate.

`HIL_PACKET_SYNC` disarms and clears sensor, pilot, and command freshness and sequence history; sensor validity; the pressure reference; and motor commands. It preserves calibration and an existing ESTOP latch. While the latch is set, the failsafe reason remains `EMERGENCY_STOP`; otherwise it becomes `NOT_ARMED`. The telemetry `FAILSAFE_LATCHED` flag is `0x10`. Binary RESET clears the latch only when calibration and fresh sensor and pilot data are present. RESET does not arm.

| Gate or timeout | Owner | Behavior |
|---|---|---|
| Sensor age > 150 ms | MCU | Disarm and zero motor commands with `SENSOR_STALE` |
| Pilot age > 300 ms while armed | MCU | Disarm and zero motor commands with `SENSOR_STALE` |
| Web command age >= 250 ms | `hil_bridge.py` | Clear pilot control, disarm the virtual vehicle, send DISARM |
| MCU telemetry age > 500 ms | `hil_bridge.py` | Mark the UART link stale and block arming |
| Control period > 15 ms | MCU diagnostic | Increment the deadline-miss counter; it does not schedule control |

## Scheduling and output ownership

HIL control is event-driven by accepted virtual-IMU packets; it does not use a periodic control scheduler. The control period therefore follows packet arrival timing.

`led_pwm_sim.c` uses `FLEXPWM0` modules `0` and `1` to visualize motor commands. Module `1` uses submodule 1, which overlaps the proposed shield ESC pins. The RGB visualization and proposed ESC PWM cannot share those resources without changing pin or channel ownership.

The RGB LED displays status and motor commands; it is not an ESC output and does not provide an independent actuator inhibit.

## Current build and live evidence

The historical `v0.1.0` HIL ELF was built with Arm GNU GCC 14.2.1 and zero warnings. `m_text` is **67,456/130,560 B** (51.67% Flash), `m_data` is **7,832/24,576 B** (31.87% RAM), and the linker stack is **`0x1000`**. ELF SHA-256: `76F59CAD7A56617457567456D9BFBDAFC28A8CCD05751D5A4AC380FF7D41F513`.

The MCXA153 supports up to 96 MHz. This image boots on `BOARD_BootClockFRO12M()` at the on-chip 12 MHz oscillator; the canonical capture estimates **12.061 MHz**. The MCU clock tree is unchanged.

The historical Python suite passed **91/91**. The canonical [COM5 acceptance summary](hil_acceptance_com5_live_summary.json) passed **13/13** stages over **490** samples and retains the [correlated CSV](hil_acceptance_com5_live.csv). These are prior-run artifacts, not results from the current worktree.

The current worktree was rebuilt with Arm GNU GCC 14.2.1. Its Python suite passed **108 tests**; the delayed-loop results are offline simulation, not COM5 acceptance. Current firmware SHA-256: `52961D8FD39BA0DFEFC147E719AA0F5FFA762C52F9FBEDF8BD73B210ACA32264`. See [FLIGHT_DYNAMICS_VALIDATION.md](FLIGHT_DYNAMICS_VALIDATION.md) for the modeled stability results and their limitations. No COM5 acceptance was run for this build.

A previous timing capture measured `update_hil_motors()` at **889.016 us mean / 996.0 us max**. Its UART-paced period was **15.114 ms mean / 24.486 ms max**, with **337/478** periods above 15 ms. Clock-sync uncertainty was **+/-3.824 ms**. These measurements are from that capture; the deadline counter is diagnostic and does not establish hard real-time flight behavior.

## 13-stage acceptance predicates

| Stage | Pass predicate |
|---|---|
| `startup_self_test` | Fresh post-self-test greeting is observed |
| `clock_sync` | Five SYNC exchanges produce a usable MCU clock estimate |
| `neutral_calibration` | Twelve stationary samples calibrate the MCU |
| `truncated_frame_recovery` | Recovery telemetry is disarmed with `[0,0,0,0]` motors |
| `direct_high_throttle_arm_rejected` | Fresh sensor state is present; 0.60 throttle ARM is rejected and follow-up telemetry stays disarmed |
| `arm` | A fresh, <=5% throttle ARM succeeds |
| `sync_motor_zero` | Armed control first produces nonzero commands; SYNC disarms and zeros them |
| `rearm_prime_after_sync` | Post-SYNC priming remains disarmed with zero commands |
| `hover_stability` | Armed throughout; altitude error <=0.15 m, vertical speed <=0.25 m/s, tilt <=5 deg |
| `roll_pitch_response` | Positive roll and negative pitch appear in their respective phases, with axis-specific differential motor commands and no disturbance mixed into either step |
| `disturbance_rejection` | Injected torque produces >0.05 deg roll and recovery converges below the disturbance peak |
| `pilot_timeout_failsafe` | Armed entry transitions to `SENSOR_STALE`, disarmed, zero motors |
| `final_disarm` | Final DISARM produces disarmed, zero-motor telemetry |

## Host CLI defaults

| Program | Default port / baud | Other defaults | Console caveat |
|---|---|---|---|
| `run_hil_acceptance.py` | `COM5` / `115200` | Log `frdm_mcxa153_uav_hil_acceptance.csv`; summary `frdm_mcxa153_uav_hil_acceptance_summary.json` | Missing port writes `NOT_RUN`; existing output paths raise before overwrite |
| `hil_bridge.py` | `COM5` / `115200` | HTTP `127.0.0.1:8766`, WebSocket `127.0.0.1:8765`, MCU timeout 500 ms | `--mock-mcu` avoids a serial port; live runs require one client at a time |

The acceptance runner prints the summary and correlated CSV paths when it exits. It returns nonzero for incomplete, failed, or blocked runs. The bridge logs startup, link, and stale-telemetry state to the console.

## Troubleshooting

| Symptom | Check |
|---|---|
| `NOT_RUN` summary | Confirm COM5 appears in the OS and no other process owns it |
| Fresh greeting not observed | Reset the board, wait for `Hello from MCXA153!`, and rerun with no bridge connected |
| ARM rejected | Confirm calibration, sensor/pilot freshness, and <=5% throttle for binary HIL ARM |
| Missing telemetry after a frame | Check the 115200 baud setting, frame CRC, and that only one serial client owns the port |
| `SENSOR_STALE` | Confirm virtual sensor packets arrive every 150 ms or less and pilot packets arrive every 300 ms while armed |
| Unexpected motor output | Confirm the controller is armed and inspect the 42-byte telemetry flags and command fields |

## Build and run

Run these commands from `firmware/flight_controller/bringup` after installing the MCUXpresso SDK, Arm GNU toolchain, and Python requirements.

CMake 3.27 or newer is required for the included configure presets; manual configuration retains the 3.22 minimum.

```powershell
cmake --fresh --preset debug -DFC_MODE=HIL
cmake --build debug --target frdm_mcxa153_uav
python -m unittest discover -s tests -q
python tests/native/run_native_c_tests.py  # Linux host compiler with ASan/UBSan
python hil_bridge.py --port COM5 --baud 115200
python run_hil_acceptance.py --port COM5 --baud 115200
```

The native test runner compiles the firmware self-tests and HIL HAL with a host C compiler and address/undefined-behavior sanitizers. CI runs it on Ubuntu.

The bridge and acceptance runner cannot share a serial port. See [protocol.md](protocol.md) for the wire format and the [root README](../../../README.md) for project-level context.
