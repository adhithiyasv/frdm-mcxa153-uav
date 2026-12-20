from __future__ import annotations

from dataclasses import dataclass
import math
import queue
import struct
import threading

SYNC = b"\xA5\x5A"
VERSION = 1
HEADER = struct.Struct("<2sBBHI B")
CRC = struct.Struct("<H")
MAX_PAYLOAD = 48
MAX_FRAME = HEADER.size + MAX_PAYLOAD + CRC.size
SYNC_PACKET = 1
PILOT_SETPOINT = 2
VIRTUAL_IMU = 3
COMMAND = 4
MOTOR_TELEMETRY = 0x81
CMD_DISARM = 0
CMD_ARM = 1
CMD_ESTOP = 2
CMD_RESET = 3
PILOT_FORMAT = struct.Struct("<hhhHB")
IMU_FORMAT = struct.Struct("<iii iii i")
MOTOR_BASE_FORMAT = struct.Struct("<4HB6h")
MOTOR_FORMAT = struct.Struct("<4HB6h2h")
MOTOR_STATUS_FORMAT = struct.Struct("<4HB6h2hB")
MOTOR_DIAGNOSTICS_FORMAT = struct.Struct("<IIHHHH")
FLAG_ARMED = 1
FLAG_CALIBRATED = 2
FLAG_ALTITUDE_HOLD = 4
FLAG_SENSOR_VALID = 8
FLAG_FAILSAFE_LATCHED = 16
PILOT_FLAG_ALTITUDE_HOLD = 1
MAX_ALTITUDE_HOLD_M = 20.0
FAILSAFE_REASON_NAMES = (
    "OK",
    "SENSOR_STALE",
    "INVALID_INPUT",
    "EMERGENCY_STOP",
    "NOT_ARMED",
)
FAILSAFE_OK = 0
FAILSAFE_SENSOR_STALE = 1
FAILSAFE_INVALID_INPUT = 2
FAILSAFE_EMERGENCY_STOP = 3
FAILSAFE_NOT_ARMED = 4


@dataclass(frozen=True)
class Frame:
    packet_type: int
    sequence: int
    timestamp_ms: int
    payload: bytes = b""


@dataclass(frozen=True)
class PilotSetpoint:
    roll_deg: float
    pitch_deg: float
    yaw_rate_rad_s: float
    throttle: float
    altitude_hold: bool = False
    altitude_m: float = 0.0


@dataclass(frozen=True)
class VirtualImuMeasurement:
    acceleration_m_s2: tuple[float, float, float]
    angular_rate_rad_s: tuple[float, float, float]
    pressure_pa: float


@dataclass(frozen=True)
class MotorTelemetry:
    commands: tuple[int, int, int, int]
    armed: bool
    calibrated: bool
    attitude_deg: tuple[float, float, float]
    angular_rate_rad_s: tuple[float, float, float]
    altitude_m: float | None = None
    vertical_velocity_m_s: float | None = None
    altitude_hold: bool = False
    sensor_valid: bool | None = None
    failsafe_latched: bool = False
    failsafe_reason: str | None = None
    mcu_receive_cycles: int | None = None
    mcu_clock_hz: int | None = None
    control_period_us: int | None = None
    control_duration_us: int | None = None
    control_deadline_misses: int | None = None
    failsafe_count: int | None = None


def crc16(data: bytes | bytearray | memoryview) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode(frame: Frame) -> bytes:
    _validate_frame(frame)
    header = HEADER.pack(
        SYNC, VERSION, frame.packet_type, frame.sequence,
        frame.timestamp_ms, len(frame.payload),
    )
    body = header[2:] + frame.payload
    return header + frame.payload + CRC.pack(crc16(body))


def decode(data: bytes) -> Frame:
    if len(data) < HEADER.size + CRC.size:
        raise ValueError("truncated HIL frame")
    sync, version, packet_type, sequence, timestamp_ms, payload_length = HEADER.unpack_from(data)
    if sync != SYNC or version != VERSION:
        raise ValueError("invalid HIL header or version")
    if payload_length > MAX_PAYLOAD or len(data) != HEADER.size + payload_length + CRC.size:
        raise ValueError("invalid HIL frame length")
    expected_crc, = CRC.unpack_from(data, HEADER.size + payload_length)
    if crc16(data[2:HEADER.size + payload_length]) != expected_crc:
        raise ValueError("HIL CRC mismatch")
    frame = Frame(packet_type, sequence, timestamp_ms, data[HEADER.size:HEADER.size + payload_length])
    _validate_frame(frame)
    return frame


def encode_pilot(sequence: int, timestamp_ms: int, setpoint: PilotSetpoint) -> bytes:
    values = (
        setpoint.roll_deg, setpoint.pitch_deg, setpoint.yaw_rate_rad_s,
        setpoint.throttle, setpoint.altitude_m,
    )
    if not all(math.isfinite(value) for value in values):
        raise ValueError("pilot setpoint values must be finite")
    if abs(setpoint.roll_deg) > 60 or abs(setpoint.pitch_deg) > 60:
        raise ValueError("pilot attitude setpoint exceeds +/-60 degrees")
    if abs(setpoint.yaw_rate_rad_s) > 5:
        raise ValueError("pilot yaw-rate or throttle is out of range")
    if setpoint.altitude_hold:
        if not 0 <= setpoint.altitude_m <= MAX_ALTITUDE_HOLD_M:
            raise ValueError("altitude target must be in [0, 20] meters")
        throttle_or_altitude = round(setpoint.altitude_m * 100)
        flags = PILOT_FLAG_ALTITUDE_HOLD
    else:
        if not 0 <= setpoint.throttle <= 1:
            raise ValueError("pilot throttle is out of range")
        throttle_or_altitude = round(setpoint.throttle * 1000)
        flags = 0
    payload = PILOT_FORMAT.pack(
        round(setpoint.roll_deg * 100),
        round(setpoint.pitch_deg * 100),
        round(setpoint.yaw_rate_rad_s * 1000),
        throttle_or_altitude,
        flags,
    )
    return encode(Frame(PILOT_SETPOINT, sequence, timestamp_ms, payload))


def encode_virtual_imu(sequence: int, timestamp_ms: int, measurement: VirtualImuMeasurement) -> bytes:
    values = (*measurement.acceleration_m_s2, *measurement.angular_rate_rad_s, measurement.pressure_pa)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("virtual IMU values must be finite")
    if any(abs(value) > 156 for value in measurement.acceleration_m_s2):
        raise ValueError("virtual acceleration exceeds protocol limits")
    if any(abs(value) > 35 for value in measurement.angular_rate_rad_s):
        raise ValueError("virtual gyro rate exceeds protocol limits")
    if not 10_000 <= measurement.pressure_pa <= 120_000:
        raise ValueError("barometric pressure is outside protocol limits")
    payload = IMU_FORMAT.pack(
        *(round(value * 1000) for value in measurement.acceleration_m_s2),
        *(round(value * 100_000) for value in measurement.angular_rate_rad_s),
        round(measurement.pressure_pa),
    )
    return encode(Frame(VIRTUAL_IMU, sequence, timestamp_ms, payload))


def encode_command(sequence: int, timestamp_ms: int, command: int) -> bytes:
    if command not in (CMD_DISARM, CMD_ARM, CMD_ESTOP, CMD_RESET):
        raise ValueError("unknown HIL command")
    return encode(Frame(COMMAND, sequence, timestamp_ms, bytes((command,))))


def encode_sync(sequence: int, timestamp_ms: int) -> bytes:
    return encode(Frame(SYNC_PACKET, sequence, timestamp_ms))


def decode_motor(frame: Frame) -> MotorTelemetry:
    has_diagnostics = len(frame.payload) == (
        MOTOR_STATUS_FORMAT.size + MOTOR_DIAGNOSTICS_FORMAT.size
    )
    status_payload = (
        frame.payload[:MOTOR_STATUS_FORMAT.size]
        if has_diagnostics else frame.payload
    )
    if frame.packet_type != MOTOR_TELEMETRY or len(frame.payload) not in (
        MOTOR_BASE_FORMAT.size, MOTOR_FORMAT.size, MOTOR_STATUS_FORMAT.size,
        MOTOR_STATUS_FORMAT.size + MOTOR_DIAGNOSTICS_FORMAT.size,
    ):
        raise ValueError("not a valid motor telemetry frame")
    has_status = len(status_payload) in (
        MOTOR_STATUS_FORMAT.size,
        MOTOR_STATUS_FORMAT.size + MOTOR_DIAGNOSTICS_FORMAT.size,
    )
    diagnostics = (
        MOTOR_DIAGNOSTICS_FORMAT.unpack_from(
            frame.payload, MOTOR_STATUS_FORMAT.size
        )
        if has_diagnostics else (None, None, None, None, None, None)
    )
    if has_status:
        (
            *values, flags, roll, pitch, yaw, rate_x, rate_y, rate_z,
            altitude_cm, vertical_velocity_cm_s, failsafe_reason_code,
        ) = MOTOR_STATUS_FORMAT.unpack(status_payload)
        if failsafe_reason_code >= len(FAILSAFE_REASON_NAMES):
            raise ValueError("invalid MCU failsafe reason")
        failsafe_reason = FAILSAFE_REASON_NAMES[failsafe_reason_code]
    elif len(frame.payload) == MOTOR_FORMAT.size:
        (
            *values, flags, roll, pitch, yaw, rate_x, rate_y, rate_z,
            altitude_cm, vertical_velocity_cm_s,
        ) = MOTOR_FORMAT.unpack(status_payload)
    else:
        *values, flags, roll, pitch, yaw, rate_x, rate_y, rate_z = \
            MOTOR_BASE_FORMAT.unpack(status_payload)
        altitude_cm = vertical_velocity_cm_s = None
    commands = tuple(values)
    allowed_flags = 31 if has_status else 7
    if any(value > 1000 for value in commands) or flags & ~allowed_flags:
        raise ValueError("invalid motor telemetry values")
    return MotorTelemetry(
        commands=commands,  # type: ignore[arg-type]
        armed=bool(flags & FLAG_ARMED),
        calibrated=bool(flags & FLAG_CALIBRATED),
        attitude_deg=(roll / 100.0, pitch / 100.0, yaw / 100.0),
        angular_rate_rad_s=(rate_x / 1000.0, rate_y / 1000.0, rate_z / 1000.0),
        altitude_m=None if altitude_cm is None else altitude_cm / 100.0,
        vertical_velocity_m_s=(
            None if vertical_velocity_cm_s is None else vertical_velocity_cm_s / 100.0
        ),
        altitude_hold=bool(flags & FLAG_ALTITUDE_HOLD),
        sensor_valid=bool(flags & FLAG_SENSOR_VALID) if has_status else None,
        failsafe_latched=bool(flags & FLAG_FAILSAFE_LATCHED) if has_status else False,
        failsafe_reason=failsafe_reason if has_status else None,
        mcu_receive_cycles=diagnostics[0],
        mcu_clock_hz=diagnostics[1],
        control_period_us=diagnostics[2],
        control_duration_us=diagnostics[3],
        control_deadline_misses=diagnostics[4],
        failsafe_count=diagnostics[5],
    )


class MockMcuSerial:
    def __init__(self, timeout: float = 0.01) -> None:
        self.timeout = timeout
        self._responses: queue.Queue[bytes] = queue.Queue()
        self._decoder = FrameDecoder()
        self._lock = threading.Lock()
        self._closed = False
        self._remaining = b""
        self._armed = False
        self._calibrated = False
        self._data_valid = False
        self._estop_latched = False
        self._reason = FAILSAFE_NOT_ARMED
        self._throttle = 0.0
        self._have_sensor_sequence = False
        self._have_pilot_sequence = False
        self._have_command_sequence = False
        self._last_sensor_sequence = 0
        self._last_pilot_sequence = 0
        self._last_command_sequence = 0
        self._stable_imu_samples = 0
        self.last_sensor_timestamp_ms: int | None = None
        self.last_pilot_timestamp_ms: int | None = None
        self.responses: list[bytes] = []
        self._receive_cycles = 0
        self._pilot = (0, 0, 0, 0, 0)
        self._motors = (0, 0, 0, 0)
        self._attitude = (0, 0, 0)
        self._altitude_cm = 0
        self._vertical_velocity_cm_s = 0

    @property
    def armed(self) -> bool:
        return self._armed

    @armed.setter
    def armed(self, value: bool) -> None:
        self._armed = bool(value)

    @property
    def calibrated(self) -> bool:
        return self._calibrated

    @calibrated.setter
    def calibrated(self, value: bool) -> None:
        self._calibrated = bool(value)

    @property
    def data_valid(self) -> bool:
        return self._data_valid

    @data_valid.setter
    def data_valid(self, value: bool) -> None:
        self._data_valid = bool(value)

    @property
    def estop_latched(self) -> bool:
        return self._estop_latched

    @estop_latched.setter
    def estop_latched(self, value: bool) -> None:
        self._estop_latched = bool(value)

    @property
    def reason(self) -> int:
        return self._reason

    @reason.setter
    def reason(self, value: int) -> None:
        self._reason = value

    @property
    def throttle(self) -> float:
        return self._throttle

    @property
    def have_sensor_sequence(self) -> bool:
        return self._have_sensor_sequence

    @property
    def have_pilot_sequence(self) -> bool:
        return self._have_pilot_sequence

    @property
    def have_command_sequence(self) -> bool:
        return self._have_command_sequence

    @property
    def _estop(self) -> bool:
        return self._estop_latched

    @_estop.setter
    def _estop(self, value: bool) -> None:
        self._estop_latched = bool(value)

    @property
    def _have_pilot(self) -> bool:
        return self._have_pilot_sequence

    @_have_pilot.setter
    def _have_pilot(self, value: bool) -> None:
        self._have_pilot_sequence = bool(value)

    @property
    def in_waiting(self) -> int:
        return len(self._remaining)

    def read(self, size: int) -> bytes:
        if size <= 0:
            return b""
        with self._lock:
            if self._closed:
                return b""
            if self._remaining:
                data, self._remaining = self._remaining[:size], self._remaining[size:]
                return data
        try:
            response = self._responses.get(timeout=self.timeout)
        except queue.Empty:
            return b""
        with self._lock:
            if self._closed:
                return b""
            data, self._remaining = response[:size], response[size:]
            return data

    def __enter__(self) -> MockMcuSerial:
        with self._lock:
            self._closed = False
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def close(self) -> None:
        with self._lock:
            self._closed = True
            self._armed = False
            self._motors = (0, 0, 0, 0)

    def write(self, packet: bytes) -> int:
        with self._lock:
            if self._closed:
                raise OSError("mock MCU serial port is closed")
            for request in self._decoder.feed(packet):
                self._handle_frame(request)
        return len(packet)

    def _handle_frame(self, request: Frame) -> None:
        respond = False
        if request.packet_type == SYNC_PACKET:
            if request.payload:
                return
            self._armed = False
            self._data_valid = False
            self._have_sensor_sequence = False
            self._have_pilot_sequence = False
            self._have_command_sequence = False
            self.last_sensor_timestamp_ms = None
            self.last_pilot_timestamp_ms = None
            self._pilot = (0, 0, 0, 0, 0)
            self._throttle = 0.0
            self._motors = (0, 0, 0, 0)
            if not self._estop_latched:
                self._reason = FAILSAFE_NOT_ARMED
            respond = True
        elif request.packet_type == PILOT_SETPOINT:
            if not self._is_newer(
                request.sequence, self._last_pilot_sequence,
                self._have_pilot_sequence,
            ):
                return
            values = PILOT_FORMAT.unpack(request.payload)
            roll, pitch, yaw_rate, throttle_or_altitude, flags = values
            if (
                abs(roll) > 6000 or abs(pitch) > 6000
                or abs(yaw_rate) > 5000
                or flags & ~PILOT_FLAG_ALTITUDE_HOLD
                or (
                    throttle_or_altitude > 2000
                    if flags & PILOT_FLAG_ALTITUDE_HOLD
                    else throttle_or_altitude > 1000
                )
            ):
                return
            self._pilot = values
            self._throttle = (
                0.0 if flags & PILOT_FLAG_ALTITUDE_HOLD
                else throttle_or_altitude / 1000.0
            )
            self._last_pilot_sequence = request.sequence
            self._have_pilot_sequence = True
            self.last_pilot_timestamp_ms = request.timestamp_ms
        elif request.packet_type == VIRTUAL_IMU:
            self._process_imu(request)
            respond = True
        elif request.packet_type == COMMAND:
            if not self._is_newer(
                request.sequence, self._last_command_sequence,
                self._have_command_sequence,
            ):
                return
            command = request.payload[0]
            if command == CMD_ARM:
                if (
                    not self._calibrated
                    or not self._data_valid
                    or self._age_ms(
                        request.timestamp_ms, self.last_sensor_timestamp_ms
                    ) > 150
                    or self._age_ms(
                        request.timestamp_ms, self.last_pilot_timestamp_ms
                    ) > 300
                    or self._throttle > 0.05
                    or self._estop_latched
                ):
                    return
                self._armed = True
                self._reason = FAILSAFE_OK
            elif command == CMD_DISARM:
                self._armed = False
                self._pilot = (0, 0, 0, 0, 0)
                self._throttle = 0.0
                if not self._estop_latched:
                    self._reason = FAILSAFE_NOT_ARMED
            elif command == CMD_ESTOP:
                self._armed = False
                self._estop_latched = True
                self._reason = FAILSAFE_EMERGENCY_STOP
            elif command == CMD_RESET:
                if not (
                    self._estop_latched
                    and self._calibrated
                    and self._data_valid
                    and self._age_ms(
                        request.timestamp_ms, self.last_sensor_timestamp_ms
                    ) <= 150
                    and self._age_ms(
                        request.timestamp_ms, self.last_pilot_timestamp_ms
                    ) <= 300
                ):
                    return
                self._estop_latched = False
                self._reason = FAILSAFE_NOT_ARMED
            else:
                return
            self._last_command_sequence = request.sequence
            self._have_command_sequence = True
            self._update_motors()
            respond = True
        else:
            raise ValueError(f"unsupported mock MCU packet type {request.packet_type}")
        if respond:
            self._respond(request)

    @staticmethod
    def _is_newer(sequence: int, previous: int, have_previous: bool) -> bool:
        if not have_previous:
            return True
        difference = (sequence - previous) & 0xFFFF
        return 0 < difference < 0x8000

    @staticmethod
    def _age_ms(now_ms: int, then_ms: int | None) -> int:
        if then_ms is None:
            return 0xFFFFFFFF
        difference = (now_ms - then_ms) & 0xFFFFFFFF
        return difference if difference < 0x80000000 else 0xFFFFFFFF

    def _process_imu(self, request: Frame) -> bool:
        if not self._is_newer(
            request.sequence, self._last_sensor_sequence,
            self._have_sensor_sequence,
        ):
            return False
        values = IMU_FORMAT.unpack(request.payload)
        ax, ay, az = (value * 0.001 for value in values[:3])
        gx, gy, gz = (value * 0.00001 for value in values[3:6])
        pressure = values[6]
        acceleration_magnitude = math.sqrt(ax * ax + ay * ay + az * az)
        gyro_magnitude = math.sqrt(gx * gx + gy * gy + gz * gz)
        if (
            not all(math.isfinite(value) for value in (ax, ay, az, gx, gy, gz))
            or any(abs(value) > 156.0 for value in (ax, ay, az))
            or any(abs(value) > 35.0 for value in (gx, gy, gz))
            or not 10_000 <= pressure <= 120_000
        ):
            self._invalidate_sensor(FAILSAFE_INVALID_INPUT)
            return False
        previous_timestamp = self.last_sensor_timestamp_ms
        delta = (
            None if previous_timestamp is None
            else self._age_ms(request.timestamp_ms, previous_timestamp)
        )
        if delta is not None:
            if delta == 0 or delta >= 0x80000000:
                return False
        self._record_sensor(request)
        if delta is not None and delta > 1000:
            self._invalidate_sensor(FAILSAFE_SENSOR_STALE)
            return False
        self._data_valid = True
        if acceleration_magnitude > 40.0:
            self._invalidate_sensor(FAILSAFE_INVALID_INPUT)
            return False
        if not self._calibrated:
            if gyro_magnitude < 0.15 and 7.0 < acceleration_magnitude < 12.5:
                self._stable_imu_samples += 1
                if self._stable_imu_samples >= 10:
                    self._calibrated = True
            else:
                self._stable_imu_samples = 0
        self._attitude = (
            round(math.degrees(math.atan2(-ay, -az)) * 100),
            round(math.degrees(math.atan2(ax, math.hypot(ay, az))) * 100),
            self._attitude[2] + round(math.degrees(gz) * 100),
        )
        self._update_motors()
        return True

    def _invalidate_sensor(self, reason: int) -> None:
        self._data_valid = False
        self._armed = False
        self._motors = (0, 0, 0, 0)
        if not self._estop_latched:
            self._reason = reason

    def _record_sensor(self, request: Frame) -> None:
        self._last_sensor_sequence = request.sequence
        self._have_sensor_sequence = True
        self.last_sensor_timestamp_ms = request.timestamp_ms

    def _update_motors(self) -> None:
        if not self._armed or not self._calibrated or self._estop_latched:
            self._motors = (0, 0, 0, 0)
            return
        roll, pitch, yaw_rate, throttle_or_altitude, flags = self._pilot
        if flags & PILOT_FLAG_ALTITUDE_HOLD:
            self._altitude_cm = throttle_or_altitude
            collective = 110.0
        else:
            self._throttle = throttle_or_altitude / 1000.0
            collective = float(throttle_or_altitude)
        roll_mix = roll / 6000.0 * 250.0
        pitch_mix = pitch / 6000.0 * 250.0
        yaw_mix = yaw_rate / 5000.0 * 250.0
        mixed = (
            collective + roll_mix + pitch_mix + yaw_mix,
            collective - roll_mix + pitch_mix - yaw_mix,
            collective - roll_mix - pitch_mix + yaw_mix,
            collective + roll_mix - pitch_mix - yaw_mix,
        )
        maximum = max(mixed)
        minimum = min(mixed)
        span = maximum - minimum
        if span > 1000:
            scale = 1000.0 / span
            mixed = tuple(
                collective + (value - collective) * scale for value in mixed
            )
            maximum = max(mixed)
            minimum = min(mixed)
        shift = maximum - 1000.0 if maximum > 1000.0 else (
            minimum if minimum < 0.0 else 0.0
        )
        self._motors = tuple(
            max(0, min(1000, round(value - shift))) for value in mixed
        )

    def _telemetry_frame(self, triggering_frame: Frame) -> bytes:
        flags = (
            (FLAG_ARMED if self._armed else 0)
            | (FLAG_CALIBRATED if self._calibrated else 0)
            | (FLAG_ALTITUDE_HOLD if self._pilot[4] else 0)
            | (FLAG_SENSOR_VALID if self._data_valid else 0)
            | (FLAG_FAILSAFE_LATCHED if self._estop_latched else 0)
        )
        status = MOTOR_STATUS_FORMAT.pack(
            *self._motors,
            flags,
            *self._attitude,
            0, 0, 0,
            self._altitude_cm,
            self._vertical_velocity_cm_s,
            self._reason,
        )
        diagnostics = MOTOR_DIAGNOSTICS_FORMAT.pack(
            self._receive_cycles,
            12_000_000,
            4_000,
            0 if not self._calibrated else 500,
            0,
            0,
        )
        self._receive_cycles = (
            self._receive_cycles + 120_000
        ) & 0xFFFFFFFF
        response = encode(Frame(
            MOTOR_TELEMETRY,
            triggering_frame.sequence,
            triggering_frame.timestamp_ms,
            status + diagnostics,
        ))
        self.responses.append(response)
        return response

    def _respond(self, triggering_frame: Frame) -> None:
        self._responses.put_nowait(self._telemetry_frame(triggering_frame))


class FrameDecoder:
    def __init__(self) -> None:
        self._buffer = bytearray()
        self.invalid_frames = 0
        self.crc_errors = 0
        self.malformed_frames = 0

    def feed(self, data: bytes | bytearray | memoryview) -> list[Frame]:
        self._buffer.extend(data)
        frames: list[Frame] = []
        while True:
            sync_at = self._buffer.find(SYNC)
            if sync_at < 0:
                if self._buffer[-1:] == SYNC[:1]:
                    del self._buffer[:-1]
                else:
                    self._buffer.clear()
                break
            if sync_at:
                del self._buffer[:sync_at]
            if len(self._buffer) < HEADER.size:
                break
            payload_length = self._buffer[10]
            if payload_length > MAX_PAYLOAD:
                del self._buffer[0]
                self.invalid_frames += 1
                self.malformed_frames += 1
                continue
            total_length = HEADER.size + payload_length + CRC.size
            if len(self._buffer) < total_length:
                break
            candidate = bytes(self._buffer[:total_length])
            try:
                frames.append(decode(candidate))
                del self._buffer[:total_length]
            except ValueError as error:
                self.invalid_frames += 1
                if str(error) == "HIL CRC mismatch":
                    self.crc_errors += 1
                else:
                    self.malformed_frames += 1
                del self._buffer[0]
        return frames


def _validate_frame(frame: Frame) -> None:
    if not 0 <= frame.packet_type <= 0xFF:
        raise ValueError("packet type must fit uint8")
    if not 0 <= frame.sequence <= 0xFFFF:
        raise ValueError("sequence must fit uint16")
    if not 0 <= frame.timestamp_ms <= 0xFFFFFFFF:
        raise ValueError("timestamp must fit uint32")
    if len(frame.payload) > MAX_PAYLOAD:
        raise ValueError("payload too long")
    expected_lengths = {
        SYNC_PACKET: 0,
        PILOT_SETPOINT: PILOT_FORMAT.size,
        VIRTUAL_IMU: IMU_FORMAT.size,
        COMMAND: 1,
    }
    if frame.packet_type == MOTOR_TELEMETRY:
        if len(frame.payload) not in (
            MOTOR_BASE_FORMAT.size, MOTOR_FORMAT.size, MOTOR_STATUS_FORMAT.size,
            MOTOR_STATUS_FORMAT.size + MOTOR_DIAGNOSTICS_FORMAT.size,
        ):
            raise ValueError("invalid payload length for motor telemetry")
        return
    if frame.packet_type not in expected_lengths:
        raise ValueError("unknown HIL packet type")
    if len(frame.payload) != expected_lengths[frame.packet_type]:
        raise ValueError("invalid payload length for HIL packet type")
