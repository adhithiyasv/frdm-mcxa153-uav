from __future__ import annotations

from dataclasses import dataclass
import math
import struct
from collections.abc import Iterable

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
    def __init__(self) -> None:
        self.armed = False
        self.calibrated = False
        self.data_valid = False
        self.estop_latched = False
        self.reason = FAILSAFE_NOT_ARMED
        self.throttle = 0.0
        self.have_sensor_sequence = False
        self.have_pilot_sequence = False
        self.last_sensor_timestamp_ms: int | None = None
        self.last_pilot_timestamp_ms: int | None = None
        self.responses: list[bytes] = []
        self._rx = bytearray()
        self._receive_cycles = 0

    @property
    def in_waiting(self) -> int:
        return len(self._rx)

    def read(self, size: int) -> bytes:
        data = bytes(self._rx[:size])
        del self._rx[:size]
        return data

    def write(self, packet: bytes) -> int:
        request = decode(packet)
        if request.packet_type == PILOT_SETPOINT:
            _roll, _pitch, _yaw, throttle, flags = PILOT_FORMAT.unpack(
                request.payload
            )
            self.throttle = 0.0 if flags & PILOT_FLAG_ALTITUDE_HOLD else throttle / 1000.0
            self.have_pilot_sequence = True
            self.last_pilot_timestamp_ms = request.timestamp_ms
        elif request.packet_type == VIRTUAL_IMU:
            self.data_valid = True
            self.have_sensor_sequence = True
            self.last_sensor_timestamp_ms = request.timestamp_ms
            self.calibrated = True
            self._respond(request)
        elif request.packet_type == COMMAND:
            command = request.payload[0]
            if command == CMD_ARM:
                if (
                    not self.calibrated
                    or not self.data_valid
                    or not self.have_sensor_sequence
                    or not self.have_pilot_sequence
                    or self._age_ms(
                        request.timestamp_ms, self.last_sensor_timestamp_ms
                    ) > 150
                    or self._age_ms(
                        request.timestamp_ms, self.last_pilot_timestamp_ms
                    ) > 300
                    or self.throttle > 0.05
                    or self.estop_latched
                ):
                    return len(packet)
                self.armed = True
                self.reason = FAILSAFE_OK
            elif command == CMD_DISARM:
                self.armed = False
                self.reason = FAILSAFE_NOT_ARMED
            elif command == CMD_ESTOP:
                self.armed = False
                self.estop_latched = True
                self.reason = FAILSAFE_EMERGENCY_STOP
            elif command == CMD_RESET:
                if (
                    self.estop_latched
                    and self.calibrated
                    and self.data_valid
                    and self.have_sensor_sequence
                    and self.have_pilot_sequence
                    and self._age_ms(
                        request.timestamp_ms, self.last_sensor_timestamp_ms
                    ) <= 150
                    and self._age_ms(
                        request.timestamp_ms, self.last_pilot_timestamp_ms
                    ) <= 300
                ):
                    self.estop_latched = False
                    self.reason = FAILSAFE_NOT_ARMED
                else:
                    return len(packet)
            self._respond(request)
        elif request.packet_type == SYNC_PACKET:
            self.armed = False
            self.throttle = 0.0
            self.data_valid = False
            self.have_sensor_sequence = False
            self.have_pilot_sequence = False
            self.last_sensor_timestamp_ms = None
            self.last_pilot_timestamp_ms = None
            self.reason = FAILSAFE_NOT_ARMED
            self._respond(request)
        else:
            raise ValueError(f"unsupported mock MCU packet type {request.packet_type}")
        return len(packet)

    @staticmethod
    def _age_ms(now_ms: int, then_ms: int | None) -> int:
        if then_ms is None:
            return 0xFFFFFFFF
        return (now_ms - then_ms) & 0xFFFFFFFF

    def _respond(self, request: Frame) -> None:
        commands = (100, 100, 100, 100) if self.armed else (0, 0, 0, 0)
        flags = (
            (FLAG_ARMED if self.armed else 0)
            | (FLAG_CALIBRATED if self.calibrated else 0)
            | (FLAG_SENSOR_VALID if self.data_valid else 0)
            | (FLAG_FAILSAFE_LATCHED if self.estop_latched else 0)
        )
        status = MOTOR_STATUS_FORMAT.pack(
            *commands,
            flags,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            self.reason,
        )
        diagnostics = MOTOR_DIAGNOSTICS_FORMAT.pack(
            self._receive_cycles,
            12_000_000,
            10_000,
            500,
            0,
            0,
        )
        self._receive_cycles += 120_000
        response = encode(Frame(
            MOTOR_TELEMETRY,
            request.sequence,
            request.timestamp_ms,
            status + diagnostics,
        ))
        self.responses.append(response)
        self._rx.extend(response)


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
            del self._buffer[:total_length]
            try:
                frames.append(decode(candidate))
            except ValueError as error:
                self.invalid_frames += 1
                if str(error) == "HIL CRC mismatch":
                    self.crc_errors += 1
                else:
                    self.malformed_frames += 1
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
