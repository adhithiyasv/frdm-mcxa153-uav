# Firmware and HIL bring-up

The FRDM-MCXA153 runs `FC_MODE=HIL`. The Python host supplies virtual sensors and plant state, while the MCU performs estimation, control, mixing, arming, and failsafe handling. The HIL image emits numerical motor commands; it does not drive physical ESC PWM.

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

Calibration requires ten consecutive stationary samples. The gyro magnitude must remain below 0.15 rad/s and acceleration magnitude must stay between 7.0 and 12.5 m/s²; a moving sample resets the count. The estimator applies accelerometer correction to roll/pitch only inside 0.75-1.25 g and uses a 0.5 s complementary-filter time constant. Yaw comes from gyro integration without an absolute reference.

The attitude P loops use `Kp=0.08` and clamp requested rates to +/-3 rad/s. Roll/pitch rate PID uses `(0.35, 0.08, 0.002)`; yaw uses `(0.30, 0.05, 0)`. These are HIL tuning values, not flight-qualified gains.

The first pressure sample establishes the altitude reference. Relative altitude uses `-8434.5 * ln(pressure / reference)` metres. Vertical velocity uses a 0.20 s low-pass filter. HIL altitude hold computes `0.110 + 0.045 * altitude_error_m - 0.050 * vertical_velocity_m_s`, clamped to `[0, 0.70]`. The mixer adds or subtracts up to 250 command counts per axis around throttle, clamps each motor to `[0, 1000]`, and zeros all outputs while disarmed.

The MCU runs control after an accepted `VIRTUAL_IMU` packet. The host configures physics at 500 Hz, sensor transmission at 100 Hz, and pilot transmission at 50 Hz. Those values are targets, not measured real-time guarantees.

## Arming and reset behavior

Binary `HIL_PACKET_COMMAND` ARM enforces all of the following:

- IMU calibration is complete.
- A sensor packet is valid and no older than 150 ms.
- A pilot setpoint exists and is no older than 300 ms.
- Requested throttle is no greater than 5%.
- The ESTOP latch is clear.

The legacy ASCII `COMMAND,ARM` path remains reachable without the binary-HIL throttle and pilot-freshness checks. It is a compatibility path, not a substitute for the binary safety gate.

`HIL_PACKET_SYNC` disarms and sets the reason to `NOT_ARMED`. It clears sensor/pilot/command freshness and sequence history, clears sensor validity and the pressure reference, and zeros motor commands. It preserves calibration and an existing ESTOP latch. The telemetry `FAILSAFE_LATCHED` flag is `0x10`. Binary RESET clears that latch only when calibration and fresh sensor/pilot data are present; RESET does not arm.

| Gate or timeout | Owner | Behavior |
|---|---|---|
| Sensor age > 150 ms | MCU | Disarm and zero motor commands with `SENSOR_STALE` |
| Pilot age > 300 ms while armed | MCU | Disarm and zero motor commands with `SENSOR_STALE` |
| Web command age >= 250 ms | `hil_bridge.py` | Clear pilot control, disarm the virtual vehicle, send DISARM |
| MCU telemetry age > 500 ms | `hil_bridge.py` | Mark the UART link stale and block arming |
| Control period > 15 ms | MCU diagnostic | Increment the deadline-miss counter; it does not schedule control |

## Scheduling and output ownership

`peripherals.c` contains SysTick initialization scaffolding, but HIL control does not use it. An accepted virtual-IMU packet triggers the controller, so the packet arrival rate drives control in this mode.

`led_pwm_sim.c` uses `FLEXPWM0` modules `0` and `1` to visualize motor commands. Module `1` uses submodule 1, which overlaps the proposed shield ESC pins. The RGB visualization and proposed ESC PWM cannot share those resources without a deliberate pin/channel ownership change.

The RGB LED is a status/motor visualization, not an ESC output. It provides no independent actuator inhibit.

## Current build and live evidence

The current HIL ELF was built with Arm GNU GCC 14.2.1 and zero warnings. `m_text` is **67,456/130,560 B** (51.67% Flash), `m_data` is **7,832/24,576 B** (31.87% RAM), and the linker stack is **`0x1000`**. ELF SHA-256: `76F59CAD7A56617457567456D9BFBDAFC28A8CCD05751D5A4AC380FF7D41F513`.

The MCXA153 supports up to 96 MHz. This image intentionally boots on `BOARD_BootClockFRO12M()` at the on-chip 12 MHz oscillator; the canonical capture estimates **12.061 MHz**. The MCU clock tree is unchanged.

The Python suite passes **91/91**. The canonical [COM5 acceptance summary](hil_acceptance_com5_live_summary.json) passes **13/13** stages over **490** samples and retains the [correlated CSV](hil_acceptance_com5_live.csv).

`update_hil_motors()` consumes **889.016 us mean / 996.0 us max**. The UART-paced period is **15.114 ms mean / 24.486 ms max**, with **337/478** periods above 15 ms. Clock-sync uncertainty is **+/-3.824 ms**. The deadline counter is diagnostic; it does not claim hard real-time flight behavior.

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
| `roll_pitch_response` | Differential motor commands appear and all response phases remain armed |
| `disturbance_rejection` | Injected torque produces >0.05 deg roll and recovery converges below the disturbance peak |
| `pilot_timeout_failsafe` | Armed entry transitions to `SENSOR_STALE`, disarmed, zero motors |
| `final_disarm` | Final DISARM produces disarmed, zero-motor telemetry |

## Host CLI defaults

| Program | Default port / baud | Other defaults | Console caveat |
|---|---|---|---|
| `run_hil_acceptance.py` | `COM5` / `115200` | Log `frdm_mcxa153_uav_hil_acceptance.csv`; summary `frdm_mcxa153_uav_hil_acceptance_summary.json` | Missing port writes `NOT_RUN`; existing output paths raise before overwrite |
| `hil_bridge.py` | `COM5` / `115200` | HTTP `127.0.0.1:8766`, WebSocket `127.0.0.1:8765`, MCU timeout 500 ms | `--mock-mcu` avoids a serial port; live runs require one client at a time |

The acceptance runner prints the summary path and correlated CSV path at completion. It exits nonzero for incomplete, failed, or blocked runs. The bridge logs startup, link, and stale-telemetry state to the console.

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

Install the MCUXpresso SDK, Arm GNU toolchain, and Python requirements, then run:

```powershell
cmake --fresh --preset debug -DFC_MODE=HIL
cmake --build debug --target frdm_mcxa153_uav
python -m unittest discover -s tests -q
python hil_bridge.py --port COM5 --baud 115200
python run_hil_acceptance.py --port COM5 --baud 115200
```

The bridge and acceptance runner cannot share the same serial port. See [protocol.md](protocol.md) for the wire format and the [root README](../../../README.md) for project-level context.
