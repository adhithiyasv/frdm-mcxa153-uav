# HIL serial and dashboard protocol

The host and MCU exchange binary HIL frames over LPUART0 at 115200 baud. LPUART0 uses P0_2/P0_3 and the board USB virtual COM port. The shield's UART2 pins P1_4/P1_5 are a separate intended ELRS interface; this firmware does not implement an ELRS decoder.

## Binary frame

Every multibyte field uses little-endian byte order. The header is 11 bytes, the payload is 0-48 bytes, and the CRC trailer is 2 bytes. A complete frame is therefore 13-61 bytes.

| Offset | Size | Field |
|---:|---:|---|
| 0 | 2 | Sync bytes `A5 5A` |
| 2 | 1 | Protocol version, currently `1` |
| 3 | 1 | Packet type |
| 4 | 2 | Sequence number (`uint16`) |
| 6 | 4 | Timestamp in milliseconds (`uint32`) |
| 10 | 1 | Payload length (`uint8`) |
| 11 | 0-48 | Payload |
| `payload_end + 1` | 2 | CRC-16/CCITT-FALSE, little-endian |

The CRC uses initial value `0xFFFF`, polynomial `0x1021`, MSB-first bit processing, no reflection, and no final XOR. It covers bytes 2 through the end of the payload. It excludes the two sync bytes and the two CRC bytes. The known check vector `crc16("123456789")` is `0x29B1`.

## Packet types

| Type | Name | Payload |
|---:|---|---|
| `0x01` | `SYNC` | Empty |
| `0x02` | `PILOT_SETPOINT` | 9 bytes |
| `0x03` | `VIRTUAL_IMU` | 28 bytes |
| `0x04` | `COMMAND` | 1 byte |
| `0x81` | `MOTOR_TELEMETRY` | 21, 25, 26, or 42 bytes |

`PILOT_SETPOINT` carries `int16 roll_cdeg`, `int16 pitch_cdeg`, `int16 yaw_rate_mrad_s`, `uint16 throttle_or_altitude`, and `uint8 flags`. Flag `0x01` selects altitude hold. Without that flag, the `uint16` is throttle in thousandths from 0 to 1000. With it, the value is target altitude in centimetres from 0 to 2000.

`VIRTUAL_IMU` carries seven signed `int32` values: acceleration XYZ in milli-m/s², gyro XYZ in 10^-5 rad/s, and pressure in Pa. The MCU accepts acceleration axes from -156 to 156 m/s², gyro axes from -35 to 35 rad/s, and pressure from 10,000 to 120,000 Pa.

`COMMAND` uses `0` for DISARM, `1` for ARM, `2` for ESTOP, and `3` for RESET. Binary ARM requires calibration, fresh sensor and pilot data, pilot age no greater than 300 ms, sensor age no greater than 150 ms, and throttle no greater than 5%. The legacy newline-delimited `COMMAND,ARM` path does not enforce those two binary-HIL checks.

`SYNC` resets the HIL session. It disarms, clears sensor/pilot/command sequence history, sensor freshness and pressure-reference state, and responds with motor telemetry. It preserves IMU calibration and an existing ESTOP latch; the reason remains `EMERGENCY_STOP` while latched and is `NOT_ARMED` otherwise. The `FAILSAFE_LATCHED` flag is `0x10` in motor telemetry. A later binary RESET clears that latch only when calibration and fresh sensor/pilot data are present.

## Motor telemetry payload

The current 42-byte payload uses this layout:

| Offset | Size | Field |
|---:|---:|---|
| 0 | 8 | Four `uint16` motor commands, 0-1000 |
| 8 | 1 | Flags: armed `0x01`, calibrated `0x02`, altitude hold `0x04`, sensor valid `0x08`, failsafe latched `0x10` |
| 9 | 6 | Roll, pitch, yaw as `int16` centidegrees |
| 15 | 6 | Gyro XYZ as `int16` milliradians/s |
| 21 | 2 | Relative altitude as `int16` centimetres |
| 23 | 2 | Vertical velocity as `int16` centimetres/s |
| 25 | 1 | Failsafe reason: 0 OK, 1 sensor stale, 2 invalid input, 3 ESTOP, 4 not armed |
| 26 | 4 | MCU receive cycle count (`uint32`) |
| 30 | 4 | Reported MCU clock frequency in Hz (`uint32`) |
| 34 | 2 | Control period in microseconds (`uint16`) |
| 36 | 2 | Control duration in microseconds (`uint16`) |
| 38 | 2 | Deadline-miss counter (`uint16`) |
| 40 | 2 | Failsafe counter (`uint16`) |

The Python decoder accepts legacy 21-byte base telemetry, 25-byte telemetry with altitude/vertical velocity, 26-byte telemetry with a failsafe reason, and the current 42-byte telemetry with diagnostics. The 21-byte payload has motor commands, flags, attitude, and gyro only. The 25-byte payload adds altitude and vertical velocity. The 26-byte payload also adds the failsafe reason.

Motor telemetry echoes the triggering packet sequence and timestamp. The MCU sends it for every decoded `VIRTUAL_IMU` packet and after accepted `SYNC` or `COMMAND` packets. It does not acknowledge `PILOT_SETPOINT` separately.

## Sequence and freshness rules

Sensor, pilot, and command streams use wrap-safe, strictly newer 16-bit sequence numbers. A repeated or older sequence is rejected. Sensor timestamps must advance; a delta of zero is invalid and a delta above 1000 ms marks the sensor stale. The controller disarms and zeros motor commands on sensor or pilot timeout while armed.

## Dashboard transport

`dashboard_server.py` serves the observer at `/` and the touch controller at `/controller`. WebSockets accept only `/ws`; browser Origins must use HTTP on the dashboard port and match the request host (loopback aliases are allowed). Clients without an Origin header may still connect as non-browser clients. A client claims pilot ownership with `pilot_claim`; only the owner may send `pilot_cmd`. Each command contains `type`, `sequence`, `client_timestamp_ms`, throttle, roll, pitch, yaw, arm, and estop. Throttle is 0-1, axes are -1-1, and arm/estop are booleans. Safety events (invalid input, disconnect, and ESTOP) are prioritized over ordinary pilot updates. The server replies with `pilot_ack` or `pilot_result` and publishes `pilot_status`.

`hil_bridge.py` maps normalized controls to binary pilot setpoints and sends them at 50 Hz. It expires a web command after 250 ms without an update while keeping pilot ownership distinct from heartbeat freshness. CLI ARM and throttle do not generate pilot setpoints and are refused; use the dashboard pilot. MCU telemetry is forwarded to WebSocket clients; virtual plant and link state are published separately.

## Legacy text compatibility

The UART loop retains newline-delimited text parsing for diagnostics and compatibility:

- `IMU,<sequence>,<timestamp_ms>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>`
- `CONFIG,<deadband_deg>,<sensitivity>,<max_angle_deg>,<filter_tau_s>`
- `COMMAND,ARM`, `COMMAND,DISARM`, `COMMAND,ESTOP`, `COMMAND,RESET`, `COMMAND,CENTER`, `COMMAND,SYNC`
- `COMMAND,THROTTLE,<value>`

The text `COMMAND,ARM` and `COMMAND,RESET` paths do not apply the binary-HIL throttle and pilot-freshness checks described above. They are accepted only before binary `SYNC` enters the HIL session; text commands are rejected afterward. HIL motor values are software outputs, not physical ESC PWM.
