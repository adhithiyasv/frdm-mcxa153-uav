# HIL serial and dashboard protocol

The verified Python-to-MCU HIL path is binary over LPUART0 at 115200 baud. On this firmware, LPUART0 uses P0_2/P0_3 and the board's USB virtual COM connection. The shield's UART2 on P1_4/P1_5 is a separate intended ELRS receiver interface; no ELRS decoder is implemented.

## Binary frame, version 1

All multibyte fields are little-endian. The fixed header is 11 bytes; payloads are at most 48 bytes and the CRC trailer is 2 bytes, so a frame is at most 61 bytes.

| Offset | Size | Field |
|---:|---:|---|
| 0 | 2 | Sync bytes `A5 5A` |
| 2 | 1 | Version, currently `1` |
| 3 | 1 | Packet type |
| 4 | 2 | Sequence number (`uint16`) |
| 6 | 4 | Timestamp in milliseconds (`uint32`) |
| 10 | 1 | Payload length (`uint8`) |
| 11 | 0–48 | Packet payload |
| End-2 | 2 | CRC-16/CCITT-FALSE, stored little-endian |

CRC parameters are polynomial `0x1021`, initial value `0xFFFF`, MSB-first, no reflection, and no final XOR. It covers version through the last payload byte; the sync bytes and CRC field are excluded. The minimum empty-payload frame is 13 bytes.

## Packet types and payloads

| Type | Name | Payload |
|---:|---|---|
| `0x01` | `SYNC` | Empty. Starts/resets an HIL session; the MCU disarms, clears per-session sequence/freshness and pressure-reference state, and responds with telemetry. |
| `0x02` | `PILOT_SETPOINT` | 9 bytes: `int16 roll_cdeg`, `int16 pitch_cdeg`, `int16 yaw_rate_mrad_s`, `uint16 throttle_or_altitude`, `uint8 flags`. Flag bit 0 selects altitude hold. Otherwise the `uint16` is throttle in thousandths (0–1000); in altitude hold it is target centimetres (0–2000). |
| `0x03` | `VIRTUAL_IMU` | 28 bytes: seven signed `int32` values: acceleration XYZ in milli-m/s², gyro XYZ in 10⁻⁵ rad/s, then pressure in Pa. |
| `0x04` | `COMMAND` | One byte: `0` disarm, `1` arm, `2` ESTOP, `3` reset. |
| `0x81` | `MOTOR_TELEMETRY` | Current MCU payload is 42 bytes; field layout below. The Python decoder also accepts older 21-, 25-, and 26-byte telemetry layouts. |

`PILOT_SETPOINT` accepts roll/pitch within ±60°, yaw rate within ±5 rad/s, known flag bits only, throttle 0–1000, or altitude 0–2000 cm. Each `VIRTUAL_IMU` acceleration axis is limited to ±156 m/s² and each gyro axis to ±35 rad/s; pressure is limited to 10,000–120,000 Pa. MCU sensor timestamps must advance; a gap over 1,000 ms is treated as stale and disarms. The MCU separately checks wrap-safe, strictly newer 16-bit sequence numbers for sensor, pilot, and command streams. `SYNC` resets these sequence checks.

The current 42-byte telemetry payload is:

| Offset | Size | Field |
|---:|---:|---|
| 0 | 8 | Four `uint16` motor commands, 0–1000 |
| 8 | 1 | Flags: armed `0x01`, calibrated `0x02`, altitude hold `0x04`, sensor valid `0x08`, failsafe latched `0x10` |
| 9 | 6 | Roll, pitch, yaw `int16` centidegrees |
| 15 | 6 | Gyro XYZ `int16` millirad/s |
| 21 | 2 | Relative altitude `int16` centimetres |
| 23 | 2 | Vertical velocity `int16` centimetres/s |
| 25 | 1 | Failsafe reason: 0 OK, 1 sensor stale, 2 invalid input, 3 ESTOP, 4 not armed |
| 26 | 4 | MCU receive cycle count (`uint32`) |
| 30 | 4 | Reported MCU clock in Hz (`uint32`) |
| 34 | 2 | Control period in microseconds (`uint16`) |
| 36 | 2 | Control duration in microseconds (`uint16`) |
| 38 | 2 | Deadline-miss counter (`uint16`) |
| 40 | 2 | Failsafe counter (`uint16`) |

`MOTOR_TELEMETRY` echoes the triggering packet's sequence and timestamp. The MCU emits it for each virtual sensor packet and after accepted `SYNC` or `COMMAND` packets; it does not acknowledge pilot setpoints separately.

## WebSocket controller and observer

`dashboard_server.py` serves the observer at `/` and the touch controller at `/controller`; WebSockets use `/ws`. A client must claim pilot ownership with `pilot_claim`; only the owner may send `pilot_cmd`. Pilot command sequence numbers must increase, and the command must contain `type`, `sequence`, `client_timestamp_ms`, throttle, roll, pitch, yaw, arm, and estop. Throttle is 0–1, axes are -1–1, and arm/estop are booleans. The server replies with `pilot_ack` or `pilot_result` and publishes `pilot_status`.

`hil_bridge.py` maps those normalized controls to MCU setpoints, sends them at 50 Hz, and expires a web command after 250 ms without an update. MCU text telemetry is published to WebSocket clients as `telemetry`; virtual plant and link data are published as `simulation_state`.

## Text compatibility path and safety

The MCU UART loop also retains the newline-delimited parser in `protocol.c/.h` and `frdm_mcxa153_uav.c`:

- `IMU,<sequence>,<timestamp_ms>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>`: sequence and timestamp are unsigned decimal integers; acceleration is m/s² (each axis -156 to 156), gyro is rad/s (each axis -35 to 35).
- `CONFIG,<deadband_deg>,<sensitivity>,<max_angle_deg>,<filter_tau_s>`: ranges are 0–15°, 0.1–3, 5–60°, and 0.05–5 s.
- `COMMAND,ARM`, `COMMAND,DISARM`, `COMMAND,ESTOP`, `COMMAND,RESET`, `COMMAND,CENTER`, `COMMAND,SYNC`, or `COMMAND,THROTTLE,<value>`; throttle is 0–1.

The Python live HIL bridge uses the binary protocol described above.

For binary HIL, the MCU requires a prior `SYNC` frame; arming also requires calibrated IMU data, a fresh sensor packet, a recent pilot setpoint, and no latched ESTOP. `RESET` clears the ESTOP latch only when calibration and fresh sensor/pilot data are present; it does not arm. Sensor or pilot timeout while armed disarms and zeros all four numerical motor commands. These are HIL software outputs, not physical ESC PWM.
