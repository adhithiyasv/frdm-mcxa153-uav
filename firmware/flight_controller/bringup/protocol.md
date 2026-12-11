# Binary HIL Protocol

The live host/MCU path uses the binary framing implemented in `hil_protocol.c` and `hil_protocol.py`.

## Framing

Frames use the HIL sync marker, packet type, sequence, timestamp, payload, and CRC-16/CCITT-FALSE integrity field. The bridge and probe exchange frames over COM5 at 115200 baud.

## Packet families

- `SYNC` - host/MCU clock synchronization
- `PILOT_SETPOINT` - web/mobile throttle, roll, pitch, yaw, arm, ESTOP, and altitude-hold fields
- `VIRTUAL_IMU` - scripted virtual accelerometer, gyro, and barometric sensor samples
- `MOTOR_TELEMETRY` - motor commands plus MCU timing, sensor, and failsafe status
- `COMMAND` - arm, disarm, ESTOP, reset, and altitude-hold controls

## Web controller

The `/controller` page sends `pilot_cmd` WebSocket messages. `dashboard_server.py` validates and forwards them to `hil_bridge.py`, which encodes `PILOT_SETPOINT` frames for the MCU. `pilot_result`, `telemetry`, and `simulation_state` publish status and model evidence back to the dashboard.

## Safety

The HIL bridge maintains MCU timeout, ESTOP, arming, and stale-sensor disarm behavior. `SENSOR_STALE` cuts virtual motor outputs and remains latched until a fresh valid sensor state is established.

## Compatibility note

`protocol.c` and `protocol.h` remain in the firmware source tree as a legacy ASCII compatibility implementation. The verified live HIL startup and `/controller` pilot path use `hil_protocol.c` only.

## Verification

The post-cleanup Python suite passes **79 tests**. The 2026-12-11 COM5 live HIL evidence is preserved in `hil_acceptance_com5_live.csv` and `hil_acceptance_com5_live_summary.json`.
