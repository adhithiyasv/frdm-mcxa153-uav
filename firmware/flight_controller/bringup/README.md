# Firmware and HIL

The FRDM-MCXA153 firmware receives simulated sensor data over UART and returns motor commands to the Python host. It contains estimation, PID control, mixer, arming, and failsafe logic. It does not drive physical sensors or ESC PWM.

`FC_MODE=HARDWARE` is rejected at CMake configure time until real sensor drivers, actuator PWM, and an independent arming inhibit exist.

## Modules

| File | Role |
|---|---|
| `frdm_mcxa153_uav.c` | Startup, UART polling, text/binary dispatch, and telemetry |
| `flight_controller.c` | Sensor state, arming, control, altitude hold, and failsafes |
| `imu_processing.c` | Stationary calibration and complementary roll/pitch estimation |
| `pid.c`, `motor_mixer.c` | PID loops and normalized Quad-X mixing |
| `sensor_hal_hil.c`, `actuator_hal_hil.c` | HIL sensor conversion and numerical motor gate |
| `hil_protocol.c`, `hil_protocol.py` | Binary HIL frame encoding and decoding |
| `hil_bridge.py` | Serial bridge, 6-DoF plant, and replay support |
| `dashboard_server.py` | HTTP dashboard and WebSocket pilot control |
| `simulation/` | Vehicle, motor, ESC, propeller, sensor, power, and replay models |

## Control path

Binary `SYNC` selects HIL mode. Accepted virtual-IMU frames update estimator state and trigger control when the controller is calibrated and armed.

Calibration uses 10 stationary samples. Gyro magnitude must remain below `0.15 rad/s`, and acceleration magnitude must remain between `7.0` and `12.5 m/s²`.

Roll/pitch estimation uses accelerometer angles with gravity correction when specific-force magnitude is within 5 percent of gravity. The complementary-filter time constant is `0.5 s`. Yaw is integrated from gyro and has no absolute reference.

Attitude gain is `Kp=0.06`. Roll/pitch rate gains are `(0.12, 0, 0.006)`. Yaw gains are `(1.50, 0.05, 0)`. These are HIL tuning values, not flight-qualified gains.

The first pressure sample establishes the altitude reference:

`altitude = -8434.5 * ln(pressure / reference_pressure)`

HIL altitude hold uses `0.395 + 0.045 * altitude_error - 0.050 * vertical_velocity`, clamped to `0-0.70`. The mixer clamps motor commands to `0-1000` and zeros them while disarmed.

## Arming and failsafe

Binary ARM requires:

- completed IMU calibration;
- a sensor packet no older than 150 ms;
- a pilot setpoint no older than 300 ms;
- throttle no greater than 5 percent; and
- no active ESTOP latch.

Sensor or pilot timeout while armed causes `SENSOR_STALE`, disarm, and zero motor commands. ESTOP latches. Binary RESET clears the latch only with calibration and fresh sensor/pilot data.

The legacy text `COMMAND,ARM` path is available only before binary `SYNC`; it does not apply the binary-HIL throttle and pilot-freshness checks.

HIL control is event-driven. It is not a periodic RTOS scheduler.

## Current test evidence

The local Python unittest suite passed 108 tests on 2026-12-29. The suite covers protocol, bridge, dashboard, end-to-end simulation, replay, and offline timing behavior.

Offline delayed-loop runs on 2026-12-20 used 20 ms update/20 ms delay and 25 ms update/30 ms delay. They remained stable in the virtual model and produced no powered-tick saturation. They are controller-equation tests, not COM5 acceptance or flight evidence.

The replay determinism report from 2026-11-11 passed for a software fixture. It does not replay live MCU decisions or captured flight.

The historical COM5 summary is separate evidence: 13/13 stages passed over 490 samples. It used simulated onboard IMU/barometer data, did not enable physical actuator outputs, and does not validate the current worktree.

## Build and run

```powershell
Set-Location firmware\flight_controller\bringup
cmake --fresh --preset debug -DFC_MODE=HIL
cmake --build debug --target frdm_mcxa153_uav
python -m pip install -r requirements.txt
python -m unittest discover -s tests -q
python hil_bridge.py --port COM5 --baud 115200
```

Run only one serial client per MCU port. See [protocol.md](protocol.md) and [hardware safety gate](../../../docs/HARDWARE_SAFETY_GATE.md).
