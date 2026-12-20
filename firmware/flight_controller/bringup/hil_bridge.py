from __future__ import annotations

import argparse
import csv
import json
import logging
import math
import queue
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from typing import Any, Callable

from dashboard_server import DashboardService
from hil_protocol import (
    CMD_ARM,
    CMD_DISARM,
    CMD_ESTOP,
    CMD_RESET,
    COMMAND,
    FLAG_ALTITUDE_HOLD,
    FLAG_ARMED,
    FLAG_CALIBRATED,
    FrameDecoder,
    IMU_FORMAT,
    MOTOR_FORMAT,
    MOTOR_TELEMETRY,
    MotorTelemetry,
    MockMcuSerial,
    PILOT_FORMAT,
    PILOT_SETPOINT,
    PilotSetpoint,
    SYNC_PACKET,
    VirtualImuMeasurement,
    VIRTUAL_IMU,
    Frame,
    decode,
    decode_motor,
    encode as encode_frame,
    encode_command,
    encode_pilot,
    encode_sync,
    encode_virtual_imu,
)
from simulation.vehicle import VehicleState, VirtualQuadcopter
from simulation.replay import encode_replay_step, replay_file, write_replay_header
from windows_timing import HighResolutionWait, high_resolution_time

PHYSICS_STEP_S = 0.002
MAX_PHYSICS_CATCHUP_STEPS = 16
SENSOR_TX_PERIOD_S = 0.01
PILOT_TX_PERIOD_S = 1.0 / 30.0
SENSOR_INFLIGHT_RECOVERY_TIMEOUT_S = 0.04
WEB_CONTROLLER_TIMEOUT_S = 0.25
MCU_TIMEOUT_S = 0.5
SENSOR_TIMEOUT_S = 0.15
ARM_CONFIRM_TIMEOUT_S = 0.5
DASHBOARD_PERIOD_S = 1.0 / 30.0
UART_TIMEOUT_S = 0.1
LOGGER = logging.getLogger(__name__)
HIL_LOG_HEADER = (
    "host_time", "event", "source", "roll_deg", "pitch_deg", "yaw_rate_rad_s",
    "throttle", "mcu_commands", "altitude_hold", "altitude_target_m", "mcu_armed",
    "virtual_imu", "failsafe", "simulation_time_s", "true_position_ned_m",
    "true_velocity_ned_m_s", "true_attitude_deg", "true_altitude_m",
    "barometer_pressure_pa", "barometer_altitude_m", "mcu_attitude_deg",
    "mcu_angular_rate_rad_s", "mcu_estimated_altitude_m",
    "mcu_estimated_vertical_velocity_m_s", "mcu_altitude_hold",
    "sensor_to_mcu_round_trip_ms", "physics_hz", "sensor_tx_hz", "uart_tx_hz",
    "uart_rx_hz", "packet_loss_count", "physics_execution_mean_ms",
    "physics_execution_max_ms", "physics_jitter_max_ms", "physics_overruns",
    "deadline_misses", "scheduler_skipped_steps", "timing_degraded",
    "pilot_arm_requested", "pilot_estop_requested", "pilot_owner",
    "mcu_calibrated", "arm_gate_reason", "mcu_sensor_valid",
    "mcu_failsafe_reason", "mcu_failsafe_latched",
    "pilot_frame_sequence", "pilot_frame_timestamp_ms",
    "sensor_frame_sequence", "sensor_frame_timestamp_ms", "mcu_frame_sequence",
    "mcu_frame_timestamp_ms", "host_tx_monotonic_s", "mcu_receive_cycles",
    "mcu_clock_hz", "mcu_control_period_us", "mcu_control_duration_us",
    "mcu_control_deadline_misses", "mcu_failsafe_count",
    "mcu_control_period_min_us", "mcu_control_period_mean_us",
    "mcu_control_period_max_us", "mcu_control_period_p99_us",
    "mcu_control_duration_min_us", "mcu_control_duration_mean_us",
    "mcu_control_duration_max_us", "mcu_control_duration_p99_us",
)

class HILTimingMonitor:
    def __init__(self, window_s: float = 1.0, sample_capacity: int = 256):
        self.window_s = window_s
        self.physics_times: deque[float] = deque(maxlen=sample_capacity)
        self.sensor_tx_times: deque[float] = deque(maxlen=sample_capacity)
        self.physics_execution_s: deque[float] = deque(maxlen=sample_capacity)
        self.physics_interval_s: deque[float] = deque(maxlen=sample_capacity)
        self.uart_tx_times: deque[float] = deque(maxlen=sample_capacity)
        self.uart_rx_times: deque[float] = deque(maxlen=sample_capacity)
        self.round_trip_ms: deque[tuple[float, float]] = deque(maxlen=sample_capacity)
        self.mcu_control_period_us: deque[tuple[float, int]] = deque(maxlen=sample_capacity)
        self.mcu_control_duration_us: deque[tuple[float, int]] = deque(maxlen=sample_capacity)
        self.mcu_deadline_misses = 0
        self.mcu_failsafe_count = 0
        self._packet_loss_times: deque[float] = deque(maxlen=4096)
        self._lock = threading.Lock()
        self._last_uart_rx_sequence: dict[str | None, int] = {}
        self.packet_loss_total = 0
        self.physics_overruns = 0
        self.deadline_misses = 0
        self.scheduler_resets = 0
        self.scheduler_skipped_steps = 0

    def record_physics_step(
        self, scheduled_at: float, started_at: float, duration_s: float,
    ) -> None:
        with self._lock:
            if self.physics_times:
                interval = started_at - self.physics_times[-1]
                if interval > 0:
                    self.physics_interval_s.append(interval)
            self.physics_times.append(started_at)
            self.physics_execution_s.append(duration_s)
            if duration_s > PHYSICS_STEP_S:
                self.physics_overruns += 1
            if started_at - scheduled_at > PHYSICS_STEP_S:
                self.deadline_misses += 1

    def record_sensor_tx(self, timestamp: float) -> None:
        with self._lock:
            self.sensor_tx_times.append(timestamp)

    def record_uart_tx(self, timestamp: float, sensor_frame: bool = False) -> None:
        with self._lock:
            self.uart_tx_times.append(timestamp)
            if sensor_frame:
                self.sensor_tx_times.append(timestamp)

    def record_uart_rx(
        self,
        timestamp: float,
        sequence: int | None = None,
        stream: str | None = None,
    ) -> None:
        with self._lock:
            self.uart_rx_times.append(timestamp)
            if sequence is not None:
                previous = self._last_uart_rx_sequence.get(stream)
                if previous is not None:
                    gap = (sequence - previous) & 0xFFFF
                    if 1 < gap < 0x8000:
                        lost = gap - 1
                        self.packet_loss_total += lost
                        self._packet_loss_times.extend([timestamp] * lost)
                self._last_uart_rx_sequence[stream] = sequence

    def record_round_trip(
        self, round_trip_ms: float, timestamp: float | None = None,
    ) -> None:
        sample_time = high_resolution_time() if timestamp is None else timestamp
        if (
            not math.isfinite(round_trip_ms) or round_trip_ms < 0
            or not math.isfinite(sample_time)
        ):
            raise ValueError("round-trip sample must contain finite nonnegative values")
        with self._lock:
            self.round_trip_ms.append((sample_time, round_trip_ms))

    def record_mcu_diagnostics(
        self, timestamp: float, telemetry: MotorTelemetry,
    ) -> None:
        with self._lock:
            if telemetry.control_period_us is not None:
                self.mcu_control_period_us.append(
                    (timestamp, telemetry.control_period_us)
                )
            if telemetry.control_duration_us is not None:
                self.mcu_control_duration_us.append(
                    (timestamp, telemetry.control_duration_us)
                )
            if telemetry.control_deadline_misses is not None:
                self.mcu_deadline_misses = telemetry.control_deadline_misses
            if telemetry.failsafe_count is not None:
                self.mcu_failsafe_count = telemetry.failsafe_count

    def record_scheduler_reset(self, skipped_steps: int) -> None:
        with self._lock:
            self.scheduler_resets += 1
            self.scheduler_skipped_steps += skipped_steps

    def snapshot(self, now: float) -> dict[str, Any]:
        with self._lock:
            physics_times = tuple(self.physics_times)
            sensor_tx_times = tuple(self.sensor_tx_times)
            uart_tx_times = tuple(self.uart_tx_times)
            uart_rx_times = tuple(self.uart_rx_times)
            execution = tuple(self.physics_execution_s)
            intervals = tuple(self.physics_interval_s)
            rtts = sorted(
                latency for timestamp, latency in self.round_trip_ms
                if now - timestamp <= self.window_s
            )
            control_periods = sorted(
                value for timestamp, value in self.mcu_control_period_us
                if now - timestamp <= self.window_s
            )
            control_durations = sorted(
                value for timestamp, value in self.mcu_control_duration_us
                if now - timestamp <= self.window_s
            )
            physics_overruns = self.physics_overruns
            deadline_misses = self.deadline_misses
            scheduler_resets = self.scheduler_resets
            scheduler_skipped_steps = self.scheduler_skipped_steps
            packet_loss_count = sum(
                1 for timestamp in self._packet_loss_times
                if now - timestamp <= self.window_s
            )
            packet_loss_total = self.packet_loss_total
            mcu_deadline_misses = self.mcu_deadline_misses
            mcu_failsafe_count = self.mcu_failsafe_count

        def distribution(values: list[int]) -> dict[str, int | float | None]:
            if not values:
                return {"min": None, "mean": None, "max": None, "p99": None}
            return {
                "min": values[0],
                "mean": sum(values) / len(values),
                "max": values[-1],
                "p99": values[min(len(values) - 1, math.ceil(len(values) * 0.99) - 1)],
            }

        period_stats = distribution(control_periods)
        duration_stats = distribution(control_durations)

        def recent(values: tuple[float, ...]) -> list[float]:
            return [value for value in values if now - value <= self.window_s]

        def rate(times: list[float]) -> float | None:
            if len(times) < 2:
                return None
            span = times[-1] - times[0]
            return (len(times) - 1) / span if span > 0 else None

        return {
            "physics_hz": rate(recent(physics_times)),
            "sensor_tx_hz": rate(recent(sensor_tx_times)),
            "uart_tx_hz": rate(recent(uart_tx_times)),
            "uart_rx_hz": rate(recent(uart_rx_times)),
            "packet_loss_count": packet_loss_count,
            "packet_loss_total": packet_loss_total,
            "physics_execution_mean_ms": (
                1000.0 * sum(execution) / len(execution) if execution else 0.0
            ),
            "physics_execution_max_ms": (
                1000.0 * max(execution) if execution else 0.0
            ),
            "physics_jitter_max_ms": (
                1000.0 * max(
                    abs(interval - PHYSICS_STEP_S) for interval in intervals
                ) if intervals else 0.0
            ),
            "round_trip_mean_ms": (
                sum(rtts) / len(rtts) if rtts else None
            ),
            "round_trip_p95_ms": (
                rtts[min(len(rtts) - 1, math.ceil(len(rtts) * 0.95) - 1)]
                if rtts else None
            ),
            "round_trip_min_ms": min(rtts) if rtts else None,
            "round_trip_max_ms": max(rtts) if rtts else None,
            "round_trip_p99_ms": (
                rtts[min(len(rtts) - 1, math.ceil(len(rtts) * 0.99) - 1)]
                if rtts else None
            ),
            "mcu_control_period_min_us": period_stats["min"],
            "mcu_control_period_mean_us": period_stats["mean"],
            "mcu_control_period_max_us": period_stats["max"],
            "mcu_control_period_p99_us": period_stats["p99"],
            "mcu_control_duration_min_us": duration_stats["min"],
            "mcu_control_duration_mean_us": duration_stats["mean"],
            "mcu_control_duration_max_us": duration_stats["max"],
            "mcu_control_duration_p99_us": duration_stats["p99"],
            "mcu_control_deadline_misses": mcu_deadline_misses,
            "mcu_failsafe_count": mcu_failsafe_count,
            "physics_overruns": physics_overruns,
            "deadline_misses": deadline_misses,
            "scheduler_resets": scheduler_resets,
            "scheduler_skipped_steps": scheduler_skipped_steps,
            "degraded": bool(
                physics_overruns or deadline_misses or scheduler_resets
            ),
        }


class WebControllerFailsafe:
    def __init__(self, timeout_s: float = WEB_CONTROLLER_TIMEOUT_S):
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("web-controller timeout must be a positive finite duration")
        self.timeout_s = timeout_s
        self.command: dict[str, Any] | None = None
        self.received_at: float | None = None

    def update(self, command: dict[str, Any], received_at: float) -> None:
        if not math.isfinite(received_at):
            raise ValueError("pilot receive time must be finite")
        self.command = command
        self.received_at = received_at

    def clear(self) -> None:
        self.command = None
        self.received_at = None

    def current(self, now: float) -> dict[str, Any] | None:
        if self.command is None or self.received_at is None:
            return None
        if not math.isfinite(now) or now - self.received_at >= self.timeout_s:
            return None
        return self.command

    def age_ms(self, now: float) -> float | None:
        if self.received_at is None:
            return None
        return max(0.0, (now - self.received_at) * 1000.0)


def _web_controller_setpoint(command: dict[str, Any]) -> PilotSetpoint:
    return PilotSetpoint(
        roll_deg=command["roll"] * 25.0,
        pitch_deg=-command["pitch"] * 25.0,
        yaw_rate_rad_s=command["yaw"] * 2.0,
        throttle=command["throttle"],
    )


def _sensor_tx_allowed(
    pending_key: tuple[int, int] | None,
    pending_tx_at: float | None,
    now: float,
    recovery_timeout_s: float = SENSOR_INFLIGHT_RECOVERY_TIMEOUT_S,
) -> bool:
    if pending_key is None:
        return True
    if pending_tx_at is None:
        return False
    return now - pending_tx_at >= recovery_timeout_s


def _pilot_setpoint_signature(setpoint: PilotSetpoint) -> tuple[Any, ...]:
    return (
        setpoint.roll_deg,
        setpoint.pitch_deg,
        setpoint.yaw_rate_rad_s,
        setpoint.throttle,
        setpoint.altitude_hold,
        setpoint.altitude_m,
    )


def _parse_cli_throttle(command: str) -> float:
    parts = command.split(maxsplit=1)
    if len(parts) != 2:
        raise ValueError("throttle value is required")
    try:
        throttle = float(parts[1])
    except ValueError as error:
        raise ValueError("throttle must be a finite number in [0, 1]") from error
    if not math.isfinite(throttle) or not 0.0 <= throttle <= 1.0:
        raise ValueError("throttle must be a finite number in [0, 1]")
    return throttle


def _unexpected_mcu_disarm(
    was_armed: bool,
    is_armed: bool,
    arm_requested: bool,
    arm_confirmation_pending: bool,
) -> bool:
    return (
        was_armed and not is_armed and arm_requested
        and not arm_confirmation_pending
    )


def _web_arm_gate_reason(
    *,
    pilot_owner: bool,
    estop_latched: bool,
    arm_blocked: bool,
    throttle: float,
    telemetry: MotorTelemetry | None,
    telemetry_age_s: float | None,
    sensor_age_s: float | None = None,
    pilot_age_s: float | None = None,
    mcu_timeout_s: float = MCU_TIMEOUT_S,
    uart_connected: bool = True,
    arm_requested: bool = False,
    mcu_arm_not_confirmed: bool = False,
) -> str:
    if estop_latched or (
        telemetry is not None and telemetry.failsafe_latched
    ):
        return "ESTOP_LATCHED"
    if not pilot_owner:
        return "OBSERVER_ONLY"
    if mcu_arm_not_confirmed:
        return "MCU_ARM_NOT_CONFIRMED"
    if arm_blocked:
        return "ARM_REQUIRED_AFTER_FAILSAFE"
    if not uart_connected:
        return "NO_MCU_UART_RX"
    if telemetry is not None and telemetry.armed and arm_requested:
        return "ARMED"
    if throttle > 0.05:
        return "THROTTLE_ABOVE_5_PERCENT"
    if telemetry is None:
        return "NO_MCU_UART_RX"
    if telemetry_age_s is None or telemetry_age_s > mcu_timeout_s:
        return "MCU_UART_STALE"
    if not telemetry.calibrated:
        return "MCU_NOT_CALIBRATED"
    if telemetry.sensor_valid is False:
        return "MCU_SENSOR_INVALID"
    if sensor_age_s is None:
        return "NO_VIRTUAL_IMU_TX"
    if sensor_age_s > SENSOR_TIMEOUT_S:
        return "VIRTUAL_IMU_STALE"
    if pilot_age_s is None:
        return "NO_PILOT_SETPOINT_TX"
    if pilot_age_s > SENSOR_TIMEOUT_S * 2:
        return "PILOT_SETPOINT_STALE"
    if arm_requested:
        return "ARM_REQUESTED"
    return "READY_TO_ARM"


def _web_estop_reset_gate_reason(
    *,
    pilot_owner: bool,
    command: dict[str, Any] | None,
    telemetry: MotorTelemetry | None,
    telemetry_age_s: float | None,
    sensor_age_s: float | None,
    mcu_timeout_s: float = MCU_TIMEOUT_S,
    uart_connected: bool = True,
) -> str | None:
    if not pilot_owner:
        return "OBSERVER_ONLY"
    if command is None:
        return "PILOT_SETPOINT_STALE"
    if command.get("throttle") != 0.0:
        return "THROTTLE_ABOVE_0_PERCENT"
    if command.get("arm") or command.get("estop"):
        return "PILOT_NOT_DISARMED"
    if not uart_connected or telemetry is None:
        return "NO_MCU_UART_RX"
    if telemetry.armed:
        return "MCU_ARMED"
    if not telemetry.failsafe_latched:
        return "ESTOP_NOT_LATCHED"
    if telemetry_age_s is None or telemetry_age_s > mcu_timeout_s:
        return "MCU_UART_STALE"
    if not telemetry.calibrated:
        return "MCU_NOT_CALIBRATED"
    if telemetry.sensor_valid is False:
        return "MCU_SENSOR_INVALID"
    if sensor_age_s is None:
        return "NO_VIRTUAL_IMU_TX"
    if sensor_age_s > SENSOR_TIMEOUT_S:
        return "VIRTUAL_IMU_STALE"
    return None


def _mcu_stale_reason(
    link_state: dict[str, Any],
    telemetry_received_at: float | None,
    now: float,
) -> str:
    if not link_state.get("connected"):
        error = link_state.get("last_error")
        return (
            f"SerialException: {error}" if error else
            "SerialException: UART link is disconnected"
        )
    frame_error = link_state.get("last_frame_error")
    frame_error_at = link_state.get("last_frame_error_at")
    if (
        frame_error
        and frame_error_at is not None
        and (
            telemetry_received_at is None
            or frame_error_at >= telemetry_received_at
        )
    ):
        return str(frame_error)
    if telemetry_received_at is None:
        return "RX timeout: no valid MCU telemetry has arrived"
    age_ms = max(0.0, now - telemetry_received_at) * 1000.0
    return f"RX timeout: no valid MCU telemetry for {age_ms:.0f} ms"


class ReconnectingSerial:
    def __init__(
        self,
        serial_module: Any,
        port_name: str,
        baud: int,
        link_state: dict[str, Any],
        reconnect_delay_s: float = 1.0,
    ):
        self._serial_module = serial_module
        self._port_name = port_name
        self._baud = baud
        self._link_state = link_state
        self._reconnect_delay_s = reconnect_delay_s
        self._lock = threading.Lock()
        self._port: Any | None = None
        self._closed = False
        self._retry_after = 0.0
        self._next_log_at = 0.0

    def __enter__(self) -> ReconnectingSerial:
        self._ensure_open()
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def close(self) -> None:
        with self._lock:
            self._closed = True
            port, self._port = self._port, None
            self._link_state["connected"] = False
        if port is not None:
            port.close()


    def read(self, size: int) -> bytes:
        port = self._ensure_open()
        if port is None:
            return b""
        with self._lock:
            if self._closed or self._port is not port:
                return b""
            try:
                return port.read(size)
            except (self._serial_module.SerialException, OSError) as error:
                self._mark_disconnected_locked(port, error)
                return b""

    def write(self, packet: bytes) -> int:
        port = self._ensure_open()
        if port is None:
            with self._lock:
                self._link_state["dropped_frames"] += 1
            return 0
        with self._lock:
            if self._closed or self._port is not port:
                self._link_state["dropped_frames"] += 1
                return 0
            try:
                return port.write(packet)
            except (self._serial_module.SerialException, OSError) as error:
                self._mark_disconnected_locked(port, error)
                self._link_state["dropped_frames"] += 1
                return 0

    def _ensure_open(self) -> Any | None:
        with self._lock:
            if self._closed:
                return None
            if self._port is not None and self._port.is_open:
                return self._port
            if high_resolution_time() < self._retry_after:
                return None

            port = None
            try:
                port = self._serial_module.Serial(
                    self._port_name,
                    baudrate=self._baud,
                    bytesize=8,
                    parity="N",
                    stopbits=1,
                    timeout=0.01,
                    write_timeout=UART_TIMEOUT_S,
                )
                sync = encode_sync(0, 0)
                if port.write(sync) != len(sync):
                    raise OSError("serial port accepted a partial HIL sync frame")
            except (self._serial_module.SerialException, OSError) as error:
                if port is not None:
                    port.close()
                self._retry_after = high_resolution_time() + self._reconnect_delay_s
                self._link_state["connected"] = False
                self._link_state["last_error"] = str(error)
                if high_resolution_time() >= self._next_log_at:
                    LOGGER.error(
                        "MCU UART open failed (%s); retrying in %.1f s.",
                        error, self._reconnect_delay_s,
                    )
                    self._next_log_at = high_resolution_time() + 5.0
                return None

            self._port = port
            self._retry_after = 0.0
            self._link_state["connected"] = True
            self._link_state["last_error"] = None
            self._link_state["generation"] += 1
            LOGGER.info(
                "MCU UART connected on %s at %d baud; HIL sync sent.",
                self._port_name, self._baud,
            )
            return port

    def _mark_disconnected(self, port: Any, error: Exception) -> None:
        with self._lock:
            self._mark_disconnected_locked(port, error)

    def _mark_disconnected_locked(self, port: Any, error: Exception) -> None:
        if self._port is not port:
            return
        self._port = None
        self._retry_after = high_resolution_time() + self._reconnect_delay_s
        self._link_state["connected"] = False
        self._link_state["last_error"] = str(error)
        if high_resolution_time() >= self._next_log_at:
            LOGGER.error(
                "MCU UART disconnected (%s); virtual vehicle disarmed, "
                "retrying in %.1f s.",
                error, self._reconnect_delay_s,
            )
            self._next_log_at = high_resolution_time() + 5.0
        port.close()


class _ShutdownDisarmContext:
    def __init__(
        self,
        port_context: Any,
        stop: threading.Event,
        writer: Callable[[], threading.Thread | None],
        connected: Callable[[], bool],
        packet_factory: Callable[[], bytes],
    ):
        self._port_context = port_context
        self._stop = stop
        self._writer = writer
        self._connected = connected
        self._packet_factory = packet_factory
        self._port: Any | None = None

    def __enter__(self) -> Any:
        self._port = self._port_context.__enter__()
        return self._port

    def __exit__(self, exc_type: Any, exc: Any, traceback: Any) -> bool:
        self._stop.set()
        writer = self._writer()
        if writer is not None and writer.is_alive():
            writer.join(timeout=0.5)
        try:
            if self._connected() and self._port is not None:
                packet = self._packet_factory()
                written = self._port.write(packet)
                if written != len(packet):
                    LOGGER.error("MCU shutdown DISARM was not fully transmitted.")
        except Exception as error:
            LOGGER.error("MCU shutdown DISARM transmit failed: %s", error)
        return bool(self._port_context.__exit__(exc_type, exc, traceback))


def _serial_read_loop(
    port: Any,
    incoming: queue.Queue[Any],
    stop: threading.Event,
    serial_error: dict[str, str | None],
    diagnostics: dict[str, int],
    timing: HILTimingMonitor | None = None,
    pending_request_types: dict[tuple[int, int], list[int]] | None = None,
    pending_request_lock: Any | None = None,
    link_state: dict[str, Any] | None = None,
) -> None:
    decoder = FrameDecoder()
    line_buffer = ""
    try:
        while not stop.is_set():
            try:
                available = int(getattr(port, "in_waiting", 0))
                read_size = max(1, min(256, available))
            except (OSError, TypeError, ValueError):
                read_size = 1
            data = port.read(read_size)
            if not data:
                if link_state is not None and not link_state.get("connected", True):
                    stop.wait(0.01)
                continue
            before_crc_errors = decoder.crc_errors
            before_malformed_frames = decoder.malformed_frames
            frames = decoder.feed(data)
            if link_state is not None:
                lines = (line_buffer + data.decode("ascii", "ignore")).split("\n")
                line_buffer = lines.pop()[-128:]
                for line in lines:
                    line = line.rstrip("\r")
                    if line.startswith("ERROR,uart,"):
                        error_code = line.split(",", 2)[2].strip().upper()
                        link_state["last_frame_error"] = f"MCU_UART_{error_code}"
                        link_state["last_frame_error_at"] = high_resolution_time()
                if decoder.crc_errors > before_crc_errors:
                    link_state["last_frame_error"] = "HIL_FRAME_CRC_ERROR"
                    link_state["last_frame_error_at"] = high_resolution_time()
                elif decoder.malformed_frames > before_malformed_frames:
                    link_state["last_frame_error"] = "MALFORMED_HIL_FRAME"
                    link_state["last_frame_error_at"] = high_resolution_time()
            for frame in frames:
                received_at = high_resolution_time()
                if link_state is not None and frame.packet_type == MOTOR_TELEMETRY:
                    link_state["last_telemetry_at"] = received_at
                if timing is not None:
                    response_stream = None
                    sequence = None
                    if frame.packet_type == MOTOR_TELEMETRY:
                        if pending_request_types is None:
                            sequence = frame.sequence
                        elif pending_request_lock is not None:
                            with pending_request_lock:
                                key = (frame.sequence, frame.timestamp_ms)
                                request_types = pending_request_types.get(key)
                                request_type = (
                                    request_types.pop(0) if request_types else None
                                )
                                if request_types == []:
                                    pending_request_types.pop(key, None)
                            if request_type is not None:
                                response_stream = str(request_type)
                                sequence = frame.sequence
                    timing.record_uart_rx(received_at, sequence, response_stream)
                try:
                    incoming.put_nowait((received_at, frame))
                except queue.Full:
                    try:
                        incoming.get_nowait()
                    except queue.Empty:
                        pass
                    incoming.put_nowait(frame)
            diagnostics["invalid_frames"] = decoder.invalid_frames
            diagnostics["crc_errors"] = decoder.crc_errors
            diagnostics["malformed_frames"] = decoder.malformed_frames
    except Exception as error:
        if not stop.is_set():
            serial_error["error"] = str(error)
            stop.set()


def _serial_write_loop(
    port: Any,
    outgoing: queue.Queue[bytes],
    stop: threading.Event,
    serial_error: dict[str, str | None],
    timing: HILTimingMonitor | None = None,
    sensor_transmit_times: dict[tuple[int, int], float] | None = None,
    sensor_transmit_lock: Any | None = None,
    diagnostics: dict[str, Any] | None = None,
    pending_request_types: dict[tuple[int, int], list[int]] | None = None,
    pending_request_lock: Any | None = None,
) -> None:
    try:
        while not stop.is_set():
            try:
                packet = outgoing.get(timeout=0.05)
            except queue.Empty:
                continue
            try:
                frame = decode(packet)
                write_started = high_resolution_time()
                key = (frame.sequence, frame.timestamp_ms)
                if pending_request_types is not None and pending_request_lock is not None:
                    with pending_request_lock:
                        pending_request_types.setdefault(key, []).append(frame.packet_type)
                        while len(pending_request_types) > 4096:
                            pending_request_types.pop(next(iter(pending_request_types)))
                if frame.packet_type == VIRTUAL_IMU and sensor_transmit_times is not None:
                    if sensor_transmit_lock is None:
                        raise RuntimeError("sensor transmit timestamp lock is required")
                    with sensor_transmit_lock:
                        sensor_transmit_times[key] = write_started
                        if len(sensor_transmit_times) > 256:
                            del sensor_transmit_times[next(iter(sensor_transmit_times))]
                written = port.write(packet)
                write_finished = high_resolution_time()
                if written == 0:
                    if diagnostics is not None:
                        diagnostics["dropped_frames"] = (
                            diagnostics.get("dropped_frames", 0) + 1
                        )
                    if pending_request_types is not None and pending_request_lock is not None:
                        with pending_request_lock:
                            request_types = pending_request_types.get(key, [])
                            if frame.packet_type in request_types:
                                request_types.remove(frame.packet_type)
                            if not request_types:
                                pending_request_types.pop(key, None)
                    if (
                        frame.packet_type == VIRTUAL_IMU
                        and sensor_transmit_times is not None
                        and sensor_transmit_lock is not None
                    ):
                        with sensor_transmit_lock:
                            sensor_transmit_times.pop(key, None)
                    continue
                if written != len(packet):
                    raise OSError(
                        f"serial write accepted {written} of {len(packet)} frame bytes"
                    )
                if frame.packet_type == VIRTUAL_IMU and timing is not None:
                    timing.record_uart_tx(write_finished, sensor_frame=True)
                elif timing is not None:
                    timing.record_uart_tx(write_finished)
                if diagnostics is not None:
                    diagnostics["written_frames"] = diagnostics.get("written_frames", 0) + 1
                    if frame.packet_type == VIRTUAL_IMU:
                        diagnostics["sensor_frames"] = diagnostics.get("sensor_frames", 0) + 1
                        diagnostics["last_sensor_tx_at"] = write_finished
                    elif frame.packet_type == PILOT_SETPOINT:
                        diagnostics["last_pilot_tx_at"] = write_finished
            finally:
                outgoing.task_done()
    except Exception as error:
        if not stop.is_set():
            serial_error["error"] = str(error)
            stop.set()


def _queue_serial_write(
    outgoing: queue.Queue[bytes],
    packet: bytes,
    priority: bool = False,
    diagnostics: dict[str, Any] | None = None,
) -> bool:
    try:
        outgoing.put_nowait(packet)
        return True
    except queue.Full:
        if not priority:
            if diagnostics is not None:
                diagnostics["dropped_frames"] = diagnostics.get("dropped_frames", 0) + 1
            return False
    while True:
        try:
            outgoing.get_nowait()
            outgoing.task_done()
        except queue.Empty:
            pass
        try:
            outgoing.put_nowait(packet)
            return True
        except queue.Full:
            continue


def _log_writer_loop(
    log_file: Any,
    entries: queue.Queue[tuple[Any, ...] | None],
    errors: dict[str, str | None],
) -> None:
    try:
        writer = csv.writer(log_file)
        log_file.seek(0, 2)
        if log_file.tell() == 0:
            writer.writerow(HIL_LOG_HEADER)
        else:
            log_file.seek(0)
            existing_header = next(csv.reader(log_file), [])
            if tuple(existing_header) != HIL_LOG_HEADER:
                raise ValueError(
                    "HIL evidence log schema mismatch; choose a new --log path "
                    "(the current format is frdm-mcxa153-uav-hil-v3)"
                )
            log_file.seek(0, 2)
        while True:
            entry = entries.get()
            if entry is None:
                break
            writer.writerow(entry)
            if entries.empty():
                log_file.flush()
        log_file.flush()
    except Exception as error:
        errors["error"] = str(error)


def _replay_writer_loop(
    replay_path: Path,
    entries: queue.Queue[str | None],
    errors: dict[str, str | None],
) -> None:
    try:
        replay_path.parent.mkdir(parents=True, exist_ok=True)
        with replay_path.open("x", encoding="utf-8", newline="\n") as replay_file_handle:
            write_replay_header(
                replay_file_handle,
                PHYSICS_STEP_S,
                sensor_sample_rate_hz=1.0 / SENSOR_TX_PERIOD_S,
            )
            while True:
                entry = entries.get()
                if entry is None:
                    break
                replay_file_handle.write(entry)
            replay_file_handle.flush()
    except Exception as error:
        errors["error"] = str(error)


def _command_input(commands: queue.Queue[str], stop: threading.Event) -> None:
    print(
        "HIL commands: /disarm, /estop, /reset, /altitude 0..20m, "
        "/up delta_m, /altitude-off, /quit"
    )
    print("Use the dashboard pilot for ARM and throttle; the CLI does not send pilot setpoints.")
    while not stop.is_set():
        try:
            command = input().strip()
        except (EOFError, KeyboardInterrupt):
            commands.put("/quit")
            return
        commands.put(command)
        if command == "/quit":
            return


def _mcu_state(telemetry: MotorTelemetry | None) -> dict[str, Any] | None:
    if telemetry is None:
        return None
    return {
        "commands": list(telemetry.commands),
        "armed": telemetry.armed,
        "calibrated": telemetry.calibrated,
        "attitude_deg": list(telemetry.attitude_deg),
        "angular_rate_rad_s": list(telemetry.angular_rate_rad_s),
        "altitude_estimate_m": telemetry.altitude_m,
        "vertical_velocity_estimate_m_s": telemetry.vertical_velocity_m_s,
        "altitude_hold": telemetry.altitude_hold,
    }


def run_hil(
    port_name: str,
    baud: int,
    dashboard_host: str = "127.0.0.1",
    dashboard_http_port: int = 8766,
    dashboard_ws_port: int = 8765,
    log_path: Path = Path("frdm_mcxa153_uav_hil.csv"),
    replay_path: Path | None = None,
    mock_mcu: bool = False,
    mcu_timeout_ms: float = MCU_TIMEOUT_S * 1000.0,
) -> None:
    if not math.isfinite(mcu_timeout_ms) or mcu_timeout_ms <= 0:
        raise ValueError("MCU timeout must be a positive finite duration")
    mcu_timeout_s = mcu_timeout_ms / 1000.0
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )
    if replay_path is not None and replay_path.exists():
        raise FileExistsError(
            f"replay output already exists; choose a new path: {replay_path}"
        )
    try:
        import serial
    except ImportError as error:
        raise RuntimeError(
            "pyserial is required; install it with: python -m pip install -r requirements.txt"
        ) from error

    dashboard = DashboardService(
        Path(__file__).resolve().parent / "dashboard",
        host=dashboard_host,
        http_port=dashboard_http_port,
        websocket_port=dashboard_ws_port,
        pilot_control_enabled=True,
    )
    dashboard.start()
    if dashboard.http_running:
        print(f"Observer dashboard: {dashboard.dashboard_url}")
    if not dashboard.websocket_running:
        print("Dashboard WebSocket is unavailable; HIL continues without browser updates.")

    stop = threading.Event()
    commands: queue.Queue[str] = queue.Queue()
    command_thread = threading.Thread(
        target=_command_input,
        args=(commands, stop),
        name="uav-hil-command-input",
        daemon=True,
    )
    vehicle = VirtualQuadcopter(
        sensor_sample_rate_hz=1.0 / SENSOR_TX_PERIOD_S
    )
    incoming: queue.Queue[Any] = queue.Queue(maxsize=256)
    outgoing: queue.Queue[bytes] = queue.Queue(maxsize=128)
    serial_error: dict[str, str | None] = {"error": None}
    serial_diagnostics: dict[str, int] = {
        "invalid_frames": 0,
        "crc_errors": 0,
        "malformed_frames": 0,
    }
    serial_write_diagnostics: dict[str, Any] = {
        "written_frames": 0,
        "sensor_frames": 0,
        "dropped_frames": 0,
        "last_sensor_tx_at": None,
        "last_pilot_tx_at": None,
    }
    serial_link_state: dict[str, Any] = {
        "connected": False,
        "generation": 0,
        "last_error": None,
        "last_telemetry_at": None,
        "last_frame_error": None,
        "last_frame_error_at": None,
        "dropped_frames": 0,
    }
    telemetry: MotorTelemetry | None = None
    current_state: VehicleState | None = None
    timing = HILTimingMonitor()
    timing_snapshot = timing.snapshot(high_resolution_time())
    telemetry_received_at: float | None = None
    communication_latency_ms: float | None = None
    pending_sensor_sent_at: dict[tuple[int, int], float] = {}
    sensor_transmit_lock = threading.Lock()
    pending_request_types: dict[tuple[int, int], list[int]] = {}
    pending_request_lock = threading.Lock()
    latest_setpoint: PilotSetpoint | None = None
    motor_commands: tuple[int, int, int, int] | None = None
    pending_motor_commands: tuple[int, int, int, int] | None = None
    pilot_sequence = 0
    sensor_sequence = 0
    command_sequence = 0
    pending_sensor_inflight: tuple[int, int] | None = None
    pending_sensor_tx_at: float | None = None
    last_sent_pilot_signature: tuple[Any, ...] | None = None
    last_sensor_tx = 0.0
    last_sensor_sample_timestamp_ms: int | None = None
    last_pilot_tx = 0.0
    last_dashboard_tx = 0.0
    sim_origin = high_resolution_time()
    next_physics = sim_origin
    mcu_stale_disarmed = False
    controller_stale_disarmed = False
    throttle = 0.0
    web_input = WebControllerFailsafe()
    pilot_owner = False
    web_timed_out = False
    web_arm_requested = False
    web_arm_refused = False
    web_arm_blocked = False
    web_estop_reset_pending = False
    web_arm_sent_at: float | None = None
    web_arm_confirmation_failed = False
    web_estop_latched = False
    web_failsafe_reason: str | None = None
    altitude_hold = False
    altitude_target_m = 0.0
    bridge_arm_permitted = False
    unauthorized_arm_disarmed = False
    pilot_arm_requested = False
    pilot_estop_requested = False
    arm_gate_reason = "NO_MCU_UART_RX"
    last_logged_arm_gate_reason: str | None = None
    last_error: str | None = None
    mcu_stale_reason: str | None = None
    last_serial_generation = 0
    serial_reader: threading.Thread | None = None
    serial_writer: threading.Thread | None = None
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log_file = log_path.open("a+", newline="", encoding="utf-8")
    log_entries: queue.Queue[tuple[Any, ...] | None] = queue.Queue(maxsize=2048)
    log_errors: dict[str, str | None] = {"error": None}
    log_thread = threading.Thread(
        target=_log_writer_loop,
        args=(log_file, log_entries, log_errors),
        name="uav-hil-log-writer",
        daemon=True,
    )
    log_thread.start()
    replay_entries: queue.Queue[str | None] | None = None
    replay_errors: dict[str, str | None] = {"error": None}
    replay_thread: threading.Thread | None = None
    if replay_path is not None:
        replay_entries = queue.Queue(maxsize=4096)
        replay_thread = threading.Thread(
            target=_replay_writer_loop,
            args=(replay_path, replay_entries, replay_errors),
            name="uav-hil-replay-writer",
            daemon=True,
        )
        replay_thread.start()
    replay_step_index = 0
    loop_waiter: HighResolutionWait | None = None
    last_timing_snapshot_at = 0.0

    def queue_serial_write(packet: bytes, *, priority: bool = False) -> bool:
        return _queue_serial_write(
            outgoing, packet, priority=priority,
            diagnostics=serial_write_diagnostics,
        )

    def request_estop_reset(command: dict[str, Any] | None, now: float) -> str | None:
        nonlocal command_sequence, pilot_sequence, last_pilot_tx
        nonlocal latest_setpoint, web_estop_reset_pending

        reason = _web_estop_reset_gate_reason(
            pilot_owner=pilot_owner,
            command=command,
            telemetry=telemetry,
            telemetry_age_s=(
                None if telemetry_received_at is None else now - telemetry_received_at
            ),
            sensor_age_s=(
                None if serial_write_diagnostics["last_sensor_tx_at"] is None else
                now - serial_write_diagnostics["last_sensor_tx_at"]
            ),
            mcu_timeout_s=mcu_timeout_s,
            uart_connected=serial_link_state["connected"],
        )
        if reason is not None:
            return reason

        latest_setpoint = _web_controller_setpoint(command)
        timestamp_ms = int((now - sim_origin) * 1000) & 0xFFFFFFFF
        if not queue_serial_write(encode_pilot(
            pilot_sequence, timestamp_ms, latest_setpoint,
        )):
            return "MCU_UART_TX_QUEUE_FULL"
        pilot_sequence = (pilot_sequence + 1) & 0xFFFF
        last_pilot_tx = now - sim_origin
        if not queue_serial_write(encode_command(
            command_sequence, timestamp_ms, CMD_RESET,
        )):
            return "MCU_UART_TX_QUEUE_FULL"
        command_sequence = (command_sequence + 1) & 0xFFFF
        web_estop_reset_pending = True
        return None

    def shutdown_disarm_packet() -> bytes:
        nonlocal command_sequence
        sequence = command_sequence
        command_sequence = (command_sequence + 1) & 0xFFFF
        timestamp = int((high_resolution_time() - sim_origin) * 1000) & 0xFFFFFFFF
        return encode_command(sequence, timestamp, CMD_DISARM)

    def log_event(
        event: str,
        source: str = "",
        setpoint: PilotSetpoint | None = None,
        commands_value: tuple[int, int, int, int] | None = None,
        mcu_armed: bool | None = None,
        mcu_sensor_valid: bool | None = None,
        mcu_failsafe_reason: str | None = None,
        mcu_failsafe_latched: bool | None = None,
        virtual_imu: tuple[object, ...] | None = None,
        failsafe: str = "",
        pilot_frame_sequence: int | None = None,
        pilot_frame_timestamp_ms: int | None = None,
        sensor_frame_sequence: int | None = None,
        sensor_frame_timestamp_ms: int | None = None,
        mcu_frame_sequence: int | None = None,
        mcu_frame_timestamp_ms: int | None = None,
        host_tx_monotonic_s: float | None = None,
    ) -> None:
        if current_state is None:
            true_position = true_velocity = true_attitude = None
            true_altitude = barometer_pressure = barometer_altitude = None
        else:
            physics = current_state.physics
            roll, pitch, yaw = physics.roll_pitch_yaw_rad
            true_position = physics.position_ned_m
            true_velocity = physics.velocity_ned_m_s
            true_attitude = (
                math.degrees(roll), math.degrees(pitch), math.degrees(yaw)
            )
            true_altitude = current_state.altitude_m
            barometer_pressure = current_state.sensors.barometric_pressure_pa
            barometer_altitude = current_state.sensors.barometric_altitude_m
        entry = (
            datetime.now().astimezone().isoformat(timespec="milliseconds"),
            event,
            source,
            setpoint.roll_deg if setpoint else "",
            setpoint.pitch_deg if setpoint else "",
            setpoint.yaw_rate_rad_s if setpoint else "",
            setpoint.throttle if setpoint else "",
            commands_value or "",
            int(setpoint.altitude_hold) if setpoint else "",
            setpoint.altitude_m if setpoint and setpoint.altitude_hold else "",
            "" if mcu_armed is None else int(mcu_armed),
            virtual_imu or "",
            failsafe,
            "" if current_state is None else current_state.timestamp_s,
            "" if true_position is None else json.dumps(true_position, separators=(",", ":")),
            "" if true_velocity is None else json.dumps(true_velocity, separators=(",", ":")),
            "" if true_attitude is None else json.dumps(true_attitude, separators=(",", ":")),
            "" if true_altitude is None else true_altitude,
            "" if barometer_pressure is None else barometer_pressure,
            "" if barometer_altitude is None else barometer_altitude,
            json.dumps(telemetry.attitude_deg if telemetry else None, separators=(",", ":")),
            json.dumps(telemetry.angular_rate_rad_s if telemetry else None, separators=(",", ":")),
            "" if telemetry is None or telemetry.altitude_m is None else telemetry.altitude_m,
            "" if telemetry is None or telemetry.vertical_velocity_m_s is None else telemetry.vertical_velocity_m_s,
            "" if telemetry is None else int(telemetry.altitude_hold),
            "" if communication_latency_ms is None else communication_latency_ms,
            timing_snapshot["physics_hz"],
            timing_snapshot["sensor_tx_hz"],
            timing_snapshot["uart_tx_hz"],
            timing_snapshot["uart_rx_hz"],
            timing_snapshot["packet_loss_count"],
            timing_snapshot["physics_execution_mean_ms"],
            timing_snapshot["physics_execution_max_ms"],
            timing_snapshot["physics_jitter_max_ms"],
            timing_snapshot["physics_overruns"],
            timing_snapshot["deadline_misses"],
            timing_snapshot["scheduler_skipped_steps"],
            int(timing_snapshot["degraded"]),
            int(pilot_arm_requested),
            int(pilot_estop_requested),
            int(pilot_owner),
            "" if telemetry is None else int(telemetry.calibrated),
            arm_gate_reason,
            "" if mcu_sensor_valid is None else int(mcu_sensor_valid),
            mcu_failsafe_reason or "",
            "" if mcu_failsafe_latched is None else int(mcu_failsafe_latched),
            "" if pilot_frame_sequence is None else pilot_frame_sequence,
            "" if pilot_frame_timestamp_ms is None else pilot_frame_timestamp_ms,
            "" if sensor_frame_sequence is None else sensor_frame_sequence,
            "" if sensor_frame_timestamp_ms is None else sensor_frame_timestamp_ms,
            "" if mcu_frame_sequence is None else mcu_frame_sequence,
            "" if mcu_frame_timestamp_ms is None else mcu_frame_timestamp_ms,
            "" if host_tx_monotonic_s is None else host_tx_monotonic_s,
            "" if telemetry is None or telemetry.mcu_receive_cycles is None else telemetry.mcu_receive_cycles,
            "" if telemetry is None or telemetry.mcu_clock_hz is None else telemetry.mcu_clock_hz,
            "" if telemetry is None or telemetry.control_period_us is None else telemetry.control_period_us,
            "" if telemetry is None or telemetry.control_duration_us is None else telemetry.control_duration_us,
            "" if telemetry is None or telemetry.control_deadline_misses is None else telemetry.control_deadline_misses,
            "" if telemetry is None or telemetry.failsafe_count is None else telemetry.failsafe_count,
            timing_snapshot["mcu_control_period_min_us"],
            timing_snapshot["mcu_control_period_mean_us"],
            timing_snapshot["mcu_control_period_max_us"],
            timing_snapshot["mcu_control_period_p99_us"],
            timing_snapshot["mcu_control_duration_min_us"],
            timing_snapshot["mcu_control_duration_mean_us"],
            timing_snapshot["mcu_control_duration_max_us"],
            timing_snapshot["mcu_control_duration_p99_us"],
        )
        try:
            log_entries.put_nowait(entry)
        except queue.Full as error:
            raise RuntimeError("HIL evidence log queue is full") from error

    try:
        port_context = (
            MockMcuSerial()
            if mock_mcu else
            ReconnectingSerial(serial, port_name, baud, serial_link_state)
        )
        with _ShutdownDisarmContext(
            port_context,
            stop,
            lambda: serial_writer,
            lambda: bool(serial_link_state["connected"]),
            shutdown_disarm_packet,
        ) as port:
            if mock_mcu:
                print("Mock MCU enabled: no serial port is opened.")
                serial_link_state["connected"] = True
                serial_link_state["generation"] = 1
                queue_serial_write(encode_sync(command_sequence, 0), priority=True)
            else:
                print(
                    f"HIL UART owner: {port_name} at {baud} baud, 8N1 "
                    "(automatic reconnect enabled)"
                )
            command_sequence = (command_sequence + 1) & 0xFFFF
            print("Simulation-only: MCU numerical outputs drive virtual ESCs; no PWM/motor GPIO.")
            command_thread.start()
            serial_reader = threading.Thread(
                target=_serial_read_loop,
                args=(
                    port, incoming, stop, serial_error, serial_diagnostics, timing,
                    pending_request_types, pending_request_lock,
                    serial_link_state,
                ),
                name="uav-hil-uart-reader",
                daemon=True,
            )
            serial_writer = threading.Thread(
                target=_serial_write_loop,
                args=(
                    port, outgoing, stop, serial_error, timing,
                    pending_sensor_sent_at, sensor_transmit_lock,
                    serial_write_diagnostics,
                    pending_request_types, pending_request_lock,
                ),
                name="uav-hil-uart-writer",
                daemon=True,
            )
            serial_reader.start()
            serial_writer.start()

            while not stop.is_set():
                if log_errors["error"] is not None:
                    raise RuntimeError(f"HIL evidence log failed: {log_errors['error']}")
                if replay_errors["error"] is not None:
                    raise RuntimeError(f"HIL replay recording failed: {replay_errors['error']}")
                now = high_resolution_time()
                if now - last_timing_snapshot_at >= DASHBOARD_PERIOD_S:
                    timing_snapshot = timing.snapshot(now)
                    last_timing_snapshot_at = now
                rx_time = serial_link_state["last_telemetry_at"]
                if rx_time is not None and (
                    telemetry_received_at is None or
                    rx_time > telemetry_received_at
                ):
                    telemetry_received_at = rx_time
                generation = serial_link_state["generation"]
                if generation > last_serial_generation:
                    if last_serial_generation > 0:
                        LOGGER.info(
                            "MCU UART reconnected; waiting for fresh telemetry before arming."
                        )
                        vehicle.disarm()
                        bridge_arm_permitted = False
                        web_arm_requested = False
                        web_arm_sent_at = None
                        web_arm_blocked = True
                    last_serial_generation = generation
                while True:
                    pilot_message = dashboard.get_pilot_message()
                    if pilot_message is None:
                        break
                    event = pilot_message["event"]
                    if event == "connect":
                        pilot_owner = True
                        web_timed_out = False
                        LOGGER.info("Web controller ownership granted.")
                    elif event == "command":
                        if not pilot_owner:
                            continue
                        arm_was_requested = pilot_arm_requested
                        web_input.update(pilot_message, pilot_message["received_at"])
                        web_timed_out = False
                        web_failsafe_reason = None
                        pilot_arm_requested = pilot_message["arm"]
                        pilot_estop_requested = pilot_message["estop"]
                        if pilot_arm_requested and not arm_was_requested:
                            LOGGER.info("Web controller arm requested.")
                            web_arm_confirmation_failed = False
                        if pilot_message["estop"]:
                            if not web_estop_latched:
                                LOGGER.warning("Web controller ESTOP received; disarming MCU and virtual vehicle.")
                                vehicle.emergency_stop()
                                web_estop_latched = True
                                throttle = 0.0
                                web_arm_requested = False
                                web_arm_sent_at = None
                                web_arm_confirmation_failed = False
                                pilot_arm_requested = False
                                web_arm_blocked = True
                                bridge_arm_permitted = False
                                queue_serial_write(encode_command(
                                    command_sequence,
                                    int((now - sim_origin) * 1000) & 0xFFFFFFFF,
                                    CMD_ESTOP,
                                ), priority=True)
                                command_sequence = (command_sequence + 1) & 0xFFFF
                        elif not pilot_message["arm"]:
                            web_arm_refused = False
                            web_arm_blocked = False
                            web_arm_confirmation_failed = False
                        elif web_arm_blocked:
                            if not web_arm_refused:
                                LOGGER.warning(
                                    "Web controller arm refused: ARM_REQUIRED_AFTER_FAILSAFE."
                                )
                            web_arm_refused = True
                            web_failsafe_reason = "ARM_REQUIRED_AFTER_FAILSAFE"
                        elif (
                            pilot_message["arm"]
                            and not web_arm_requested
                            and pilot_message["throttle"] > 0.05
                        ):
                            if not web_arm_refused:
                                LOGGER.warning(
                                    "Web controller arm refused: THROTTLE_ABOVE_5_PERCENT."
                                )
                            web_arm_refused = True
                            web_failsafe_reason = "ARM_REFUSED_THROTTLE"
                        else:
                            web_arm_refused = False
                    elif event == "reset":
                        reset_reason = request_estop_reset(
                            web_input.current(now), now,
                        )
                        if reset_reason is None:
                            LOGGER.info(
                                "Web controller ESTOP reset sent at 0%% throttle while disarmed; "
                                "waiting for MCU confirmation."
                            )
                        else:
                            LOGGER.warning(
                                "Web controller ESTOP reset refused: %s.",
                                reset_reason,
                            )
                    elif event in ("invalid", "disconnect"):
                        LOGGER.warning(
                            "Web pilot %s; disarming: %s.",
                            "command rejected" if event == "invalid" else "ownership released",
                            pilot_message.get("reason", "controller disconnected"),
                        )
                        web_input.clear()
                        if event == "disconnect":
                            pilot_owner = False
                        web_timed_out = True
                        pilot_arm_requested = False
                        pilot_estop_requested = False
                        throttle = 0.0
                        web_arm_requested = False
                        web_arm_sent_at = None
                        web_arm_confirmation_failed = False
                        web_arm_blocked = True
                        bridge_arm_permitted = False
                        vehicle.disarm()
                        web_failsafe_reason = (
                            "INVALID_PILOT_CMD" if event == "invalid" else
                            "WEB_CONTROLLER_DISCONNECTED"
                        )
                        queue_serial_write(encode_command(
                            command_sequence,
                            int((now - sim_origin) * 1000) & 0xFFFFFFFF,
                            CMD_DISARM,
                        ), priority=True)
                        command_sequence = (command_sequence + 1) & 0xFFFF
                while True:
                    try:
                        received_at, frame = incoming.get_nowait()
                    except queue.Empty:
                        break
                    if frame.packet_type != MOTOR_TELEMETRY:
                        continue
                    try:
                        received_telemetry = decode_motor(frame)
                    except ValueError as error:
                        last_error = f"invalid MCU telemetry: {error}"
                        continue
                    acknowledge_key = (frame.sequence, frame.timestamp_ms)
                    if acknowledge_key == pending_sensor_inflight:
                        pending_sensor_inflight = None
                        pending_sensor_tx_at = None
                    was_armed = bool(telemetry and telemetry.armed)
                    telemetry = received_telemetry
                    if telemetry.failsafe_latched:
                        if not web_estop_latched:
                            vehicle.emergency_stop()
                        web_estop_latched = True
                        web_arm_requested = False
                        web_arm_sent_at = None
                        web_arm_confirmation_failed = False
                        web_arm_refused = True
                        web_arm_blocked = True
                        bridge_arm_permitted = False
                        pilot_arm_requested = False
                        web_failsafe_reason = "ESTOP_LATCHED"
                    elif web_estop_reset_pending:
                        web_estop_latched = False
                        web_estop_reset_pending = False
                        vehicle.reset_emergency_stop()
                        web_arm_requested = False
                        web_arm_sent_at = None
                        web_arm_confirmation_failed = False
                        web_arm_refused = False
                        web_arm_blocked = True
                        bridge_arm_permitted = False
                        web_failsafe_reason = None
                    if _unexpected_mcu_disarm(
                        was_armed,
                        telemetry.armed,
                        web_arm_requested,
                        web_arm_sent_at is not None,
                    ):
                        reason = telemetry.failsafe_reason or "UNKNOWN"
                        LOGGER.warning(
                            "MCU disarmed unexpectedly (%s); clearing pilot arm request "
                            "and requiring a fresh disarm/re-arm.",
                            reason,
                        )
                        web_arm_requested = False
                        web_arm_sent_at = None
                        web_arm_confirmation_failed = False
                        bridge_arm_permitted = False
                        web_arm_blocked = True
                        web_arm_refused = False
                        pilot_arm_requested = False
                        web_failsafe_reason = f"MCU_FAILSAFE_{reason}"
                    timing.record_mcu_diagnostics(received_at, telemetry)
                    telemetry_received_at = received_at
                    with sensor_transmit_lock:
                        sent_at = pending_sensor_sent_at.pop(
                            (frame.sequence, frame.timestamp_ms), None
                        )
                    if sent_at is not None:
                        communication_latency_ms = max(
                            0.0, (received_at - sent_at) * 1000.0
                        )
                        timing.record_round_trip(
                            communication_latency_ms, received_at
                        )
                    log_event(
                        "MCU_MOTOR_TELEMETRY",
                        source="MCU",
                        commands_value=telemetry.commands,
                        mcu_armed=telemetry.armed,
                        mcu_sensor_valid=telemetry.sensor_valid,
                        mcu_failsafe_reason=telemetry.failsafe_reason,
                        mcu_failsafe_latched=telemetry.failsafe_latched,
                        mcu_frame_sequence=frame.sequence,
                        mcu_frame_timestamp_ms=frame.timestamp_ms,
                        sensor_frame_sequence=(
                            frame.sequence if sent_at is not None else None
                        ),
                        sensor_frame_timestamp_ms=(
                            frame.timestamp_ms if sent_at is not None else None
                        ),
                        host_tx_monotonic_s=sent_at,
                    )
                    motor_commands = telemetry.commands
                    pending_motor_commands = telemetry.commands
                    if telemetry.armed and bridge_arm_permitted:
                        web_arm_sent_at = None
                        web_arm_confirmation_failed = False
                        if not vehicle.armed and not vehicle.arm():
                            last_error = "virtual ESCs rejected MCU armed state"
                        unauthorized_arm_disarmed = False
                    elif telemetry.armed:
                        vehicle.disarm()
                        if not unauthorized_arm_disarmed:
                            queue_serial_write(encode_command(
                                command_sequence,
                                int((now - sim_origin) * 1000) & 0xFFFFFFFF,
                                CMD_DISARM,
                            ), priority=True)
                            command_sequence = (command_sequence + 1) & 0xFFFF
                            unauthorized_arm_disarmed = True
                    else:
                        unauthorized_arm_disarmed = False
                        if vehicle.armed:
                            vehicle.disarm()

                while True:
                    try:
                        command = commands.get_nowait()
                    except queue.Empty:
                        break
                    if command == "/quit":
                        stop.set()
                        break
                    if command.startswith("/throttle "):
                        try:
                            _parse_cli_throttle(command)
                        except ValueError as error:
                            print(f"Invalid throttle command: {error}")
                        else:
                            if not pilot_owner or web_input.current(now) is None:
                                print(
                                    "CLI throttle refused: no active pilot setpoint "
                                    "stream; connect a dashboard pilot."
                                )
                            else:
                                print(
                                    "CLI throttle refused: pilot setpoints are owned "
                                    "by the dashboard controller."
                                )
                        continue
                    if command.startswith("/altitude "):
                        try:
                            requested_altitude = float(command.split(maxsplit=1)[1])
                            if not math.isfinite(requested_altitude) or not (
                                0.0 <= requested_altitude <= 20.0
                            ):
                                raise ValueError("altitude must be in [0, 20] meters")
                            altitude_target_m = requested_altitude
                            altitude_hold = True
                            print(f"MCU altitude-hold target: {altitude_target_m:.2f} m")
                        except (ValueError, IndexError) as error:
                            print(f"Invalid altitude command: {error}")
                        continue
                    if command.startswith("/up "):
                        try:
                            altitude_increment = float(command.split(maxsplit=1)[1])
                            requested_altitude = altitude_target_m + altitude_increment
                            if not math.isfinite(requested_altitude) or not (
                                0.0 <= requested_altitude <= 20.0
                            ):
                                raise ValueError(
                                    "resulting altitude target must be in [0, 20] meters"
                                )
                            altitude_target_m = requested_altitude
                            altitude_hold = True
                            print(f"MCU altitude-hold target: {altitude_target_m:.2f} m")
                        except (ValueError, IndexError) as error:
                            print(f"Invalid UP command: {error}")
                        continue
                    if command == "/altitude-off":
                        altitude_hold = False
                        print("MCU altitude hold disabled; direct throttle mode selected.")
                        continue
                    command_id = {
                        "/disarm": CMD_DISARM,
                        "/arm": CMD_ARM,
                        "/estop": CMD_ESTOP,
                        "/reset": CMD_RESET,
                    }.get(command)
                    if command_id is None:
                        print(f"Unknown HIL command: {command}")
                        continue
                    if command == "/arm":
                        if not pilot_owner or web_input.current(now) is None:
                            print(
                                "CLI /arm refused: no active pilot setpoint stream; "
                                "connect a dashboard pilot."
                            )
                            continue
                        print(
                            "CLI /arm refused: use the dashboard controller while "
                            "it owns the pilot setpoint stream."
                        )
                        continue
                    if command == "/estop":
                        vehicle.emergency_stop()
                        bridge_arm_permitted = False
                    elif command == "/disarm":
                        vehicle.disarm()
                        bridge_arm_permitted = False
                        web_arm_requested = False
                        web_arm_sent_at = None
                    elif command == "/reset":
                        reset_reason = request_estop_reset(
                            web_input.current(now), now,
                        )
                        if reset_reason is not None:
                            print(f"ESTOP reset refused: {reset_reason}.")
                        continue
                    elif command == "/arm":
                        bridge_arm_permitted = True
                    queue_serial_write(encode_command(
                        command_sequence, int((now - sim_origin) * 1000) & 0xFFFFFFFF,
                        command_id,
                    ), priority=command_id in (CMD_DISARM, CMD_ESTOP))
                    command_sequence = (command_sequence + 1) & 0xFFFF

                web_command: dict[str, Any] | None = None
                web_command = web_input.current(now)
                controller_fresh = web_command is not None and not web_estop_latched
                if web_command is None:
                    controller_failsafe = web_failsafe_reason or (
                        "WEB_CONTROLLER_TIMEOUT" if web_timed_out else
                        "WEB_CONTROLLER_WAITING"
                    )
                else:
                    controller_failsafe = web_failsafe_reason
                if web_command is None:
                    if web_input.received_at is not None and not web_timed_out:
                        web_timed_out = True
                        throttle = 0.0
                        LOGGER.warning(
                            "Pilot failsafe: WEB_CONTROLLER_HEARTBEAT_TIMEOUT."
                        )
                        pilot_arm_requested = False
                        pilot_estop_requested = False
                        web_arm_requested = False
                        web_arm_blocked = True
                        bridge_arm_permitted = False
                        vehicle.disarm()
                        web_failsafe_reason = "WEB_CONTROLLER_TIMEOUT"
                        controller_failsafe = web_failsafe_reason
                        queue_serial_write(encode_command(
                            command_sequence,
                            int((now - sim_origin) * 1000) & 0xFFFFFFFF,
                            CMD_DISARM,
                        ), priority=True)
                        command_sequence = (command_sequence + 1) & 0xFFFF
                else:
                    throttle = web_command["throttle"]
                    requested_arm = web_command["arm"]
                    if web_estop_latched:
                        requested_arm = False
                    if requested_arm and not web_arm_requested and not web_arm_refused:
                        gate = _web_arm_gate_reason(
                            pilot_owner=pilot_owner,
                            estop_latched=web_estop_latched,
                            arm_blocked=web_arm_blocked,
                            throttle=throttle,
                            telemetry=telemetry,
                            telemetry_age_s=(
                                None if telemetry_received_at is None else
                                now - telemetry_received_at
                            ),
                            mcu_timeout_s=mcu_timeout_s,
                            uart_connected=serial_link_state["connected"],
                            sensor_age_s=(
                                None if serial_write_diagnostics["last_sensor_tx_at"] is None else
                                now - serial_write_diagnostics["last_sensor_tx_at"]
                            ),
                            pilot_age_s=(
                                None if serial_write_diagnostics["last_pilot_tx_at"] is None else
                                now - serial_write_diagnostics["last_pilot_tx_at"]
                            ),
                        )
                        if gate == "READY_TO_ARM":
                            web_arm_requested = True
                            web_arm_sent_at = now
                            bridge_arm_permitted = True
                            LOGGER.info("Web controller arm request accepted; waiting for MCU armed telemetry.")
                            queue_serial_write(encode_command(
                                command_sequence,
                                int((now - sim_origin) * 1000) & 0xFFFFFFFF,
                                CMD_ARM,
                            ))
                            command_sequence = (command_sequence + 1) & 0xFFFF
                        else:
                            web_arm_refused = True
                            web_failsafe_reason = f"ARM_REFUSED_{gate}"
                            LOGGER.warning("Web controller arm refused: %s.", gate)
                    elif not requested_arm and web_arm_requested:
                        LOGGER.info("Web controller disarm requested.")
                        web_arm_requested = False
                        web_arm_sent_at = None
                        bridge_arm_permitted = False
                        vehicle.disarm()
                        queue_serial_write(encode_command(
                            command_sequence,
                            int((now - sim_origin) * 1000) & 0xFFFFFFFF,
                            CMD_DISARM,
                        ), priority=True)
                        command_sequence = (command_sequence + 1) & 0xFFFF
                if (
                    web_arm_requested
                    and web_arm_sent_at is not None
                    and not (telemetry is not None and telemetry.armed)
                    and not (telemetry is not None and telemetry.failsafe_latched)
                    and now - web_arm_sent_at >= ARM_CONFIRM_TIMEOUT_S
                ):
                    web_arm_requested = False
                    web_arm_sent_at = None
                    web_arm_confirmation_failed = True
                    bridge_arm_permitted = False
                    web_arm_refused = True
                    web_failsafe_reason = "ARM_REFUSED_MCU_ARM_NOT_CONFIRMED"
                    LOGGER.warning(
                        "Web controller arm failed: MCU_ARM_NOT_CONFIRMED after %.0f ms.",
                        ARM_CONFIRM_TIMEOUT_S * 1000,
                    )
                    queue_serial_write(encode_command(
                        command_sequence,
                        int((now - sim_origin) * 1000) & 0xFFFFFFFF,
                        CMD_DISARM,
                    ), priority=True)
                    command_sequence = (command_sequence + 1) & 0xFFFF
                if not controller_fresh and vehicle.armed and not controller_stale_disarmed:
                    LOGGER.warning("Pilot failsafe: %s.", controller_failsafe or "PILOT_NOT_READY")
                    vehicle.disarm()
                    bridge_arm_permitted = False
                    controller_stale_disarmed = True
                    queue_serial_write(encode_command(
                            command_sequence,
                            int((now - sim_origin) * 1000) & 0xFFFFFFFF,
                            CMD_DISARM,
                        ), priority=True)
                    command_sequence = (command_sequence + 1) & 0xFFFF
                elif controller_fresh:
                    controller_stale_disarmed = False

                mcu_fresh = (
                    serial_link_state["connected"]
                    and
                    telemetry_received_at is not None
                    and now - telemetry_received_at <= mcu_timeout_s
                )
                if not mcu_fresh and not mcu_stale_disarmed:
                    mcu_stale_reason = _mcu_stale_reason(
                        serial_link_state, telemetry_received_at, now
                    )
                    LOGGER.warning(
                        "MCU_STALE: %s; disarming pilot control and virtual vehicle.",
                        mcu_stale_reason,
                    )
                    vehicle.disarm()
                    bridge_arm_permitted = False
                    mcu_stale_disarmed = True
                    pending_motor_commands = None
                    web_arm_requested = False
                    web_arm_sent_at = None
                    web_arm_blocked = True
                    throttle = 0.0
                    if serial_link_state["connected"]:
                        queue_serial_write(encode_command(
                            command_sequence,
                            int((now - sim_origin) * 1000) & 0xFFFFFFFF,
                            CMD_DISARM,
                        ), priority=True)
                        command_sequence = (command_sequence + 1) & 0xFFFF
                elif mcu_fresh:
                    if mcu_stale_disarmed:
                        LOGGER.info("MCU UART telemetry restored; MCU link is fresh.")
                    mcu_stale_reason = None
                    mcu_stale_disarmed = False

                physics_steps = 0
                while (
                    now >= next_physics
                    and physics_steps < MAX_PHYSICS_CATCHUP_STEPS
                ):
                    sim_time = next_physics - sim_origin
                    physics_started = high_resolution_time()
                    applied_motor_commands: tuple[int, int, int, int] | None = None
                    if pending_motor_commands is not None and mcu_fresh and telemetry and telemetry.armed:
                        motor_commands = pending_motor_commands
                        applied_motor_commands = pending_motor_commands
                        pending_motor_commands = None
                        state = vehicle.step(motor_commands)
                    else:
                        state = vehicle.step()
                    physics_finished = high_resolution_time()
                    physics_steps += 1
                    current_state = state
                    timing.record_physics_step(
                        next_physics, physics_started,
                        physics_finished - physics_started,
                    )
                    if replay_entries is not None:
                        try:
                            replay_entries.put_nowait(encode_replay_step(
                                replay_step_index,
                                state.timestamp_s,
                                vehicle.armed,
                                applied_motor_commands,
                            ))
                        except queue.Full as error:
                            raise RuntimeError("HIL replay recording queue is full") from error
                        replay_step_index += 1
                    next_physics += PHYSICS_STEP_S

                    if sim_time - last_sensor_tx >= SENSOR_TX_PERIOD_S:
                        last_sensor_tx = sim_time
                        if _sensor_tx_allowed(
                            pending_sensor_inflight,
                            pending_sensor_tx_at,
                            now,
                        ):
                            sensor = state.sensors
                            sensor_timestamp_ms = int(sensor.timestamp_s * 1000) & 0xFFFFFFFF
                            if sensor_timestamp_ms != last_sensor_sample_timestamp_ms:
                                measurement = VirtualImuMeasurement(
                                    sensor.accelerometer_frd_m_s2,
                                    sensor.gyroscope_frd_rad_s,
                                    sensor.barometric_pressure_pa,
                                )
                                sensor_packet = encode_virtual_imu(
                                    sensor_sequence, sensor_timestamp_ms, measurement,
                                )
                                if queue_serial_write(sensor_packet):
                                    pending_sensor_inflight = (
                                        sensor_sequence, sensor_timestamp_ms,
                                    )
                                    pending_sensor_tx_at = now
                                    log_event(
                                        "VIRTUAL_IMU_TX",
                                        source="VIRTUAL PLANT",
                                        setpoint=latest_setpoint,
                                        commands_value=motor_commands,
                                        mcu_armed=bool(telemetry and telemetry.armed),
                                        virtual_imu=(
                                            *sensor.accelerometer_frd_m_s2,
                                            *sensor.gyroscope_frd_rad_s,
                                            sensor.barometric_pressure_pa,
                                        ),
                                        sensor_frame_sequence=sensor_sequence,
                                        sensor_frame_timestamp_ms=sensor_timestamp_ms,
                                    )
                                    sensor_sequence = (sensor_sequence + 1) & 0xFFFF
                                    last_sensor_sample_timestamp_ms = sensor_timestamp_ms

                    if controller_fresh and sim_time - last_pilot_tx >= PILOT_TX_PERIOD_S:
                        if web_command is None:
                            continue
                        mapped_setpoint = _web_controller_setpoint(web_command)
                        latest_setpoint = PilotSetpoint(
                            mapped_setpoint.roll_deg,
                            mapped_setpoint.pitch_deg,
                            mapped_setpoint.yaw_rate_rad_s,
                            mapped_setpoint.throttle,
                            altitude_hold=altitude_hold,
                            altitude_m=altitude_target_m,
                        )
                        pilot_signature = _pilot_setpoint_signature(latest_setpoint)
                        pilot_timestamp_ms = int(
                            state.timestamp_s * 1000
                        ) & 0xFFFFFFFF
                        queue_serial_write(encode_pilot(
                            pilot_sequence,
                            pilot_timestamp_ms,
                            latest_setpoint,
                        ))
                        log_event(
                            "PILOT_SETPOINT_TX",
                            source="WEB CONTROLLER",
                            setpoint=latest_setpoint,
                            commands_value=motor_commands,
                            mcu_armed=bool(telemetry and telemetry.armed),
                            failsafe="CLEAR" if controller_fresh and mcu_fresh else "STALE",
                            pilot_frame_sequence=pilot_sequence,
                            pilot_frame_timestamp_ms=pilot_timestamp_ms,
                        )
                        pilot_sequence = (pilot_sequence + 1) & 0xFFFF
                        last_pilot_tx = sim_time
                        last_sent_pilot_signature = pilot_signature

                    if sim_time - last_dashboard_tx >= DASHBOARD_PERIOD_S:
                        arm_gate_reason = _web_arm_gate_reason(
                            pilot_owner=pilot_owner,
                            estop_latched=web_estop_latched,
                            arm_blocked=web_arm_blocked,
                            throttle=throttle,
                            telemetry=telemetry,
                            telemetry_age_s=(
                                None if telemetry_received_at is None else
                                now - telemetry_received_at
                            ),
                            mcu_timeout_s=mcu_timeout_s,
                            uart_connected=serial_link_state["connected"],
                            sensor_age_s=(
                                None if serial_write_diagnostics["last_sensor_tx_at"] is None else
                                now - serial_write_diagnostics["last_sensor_tx_at"]
                            ),
                            pilot_age_s=(
                                None if serial_write_diagnostics["last_pilot_tx_at"] is None else
                                now - serial_write_diagnostics["last_pilot_tx_at"]
                            ),
                            arm_requested=web_arm_requested,
                            mcu_arm_not_confirmed=web_arm_confirmation_failed,
                        )
                        if arm_gate_reason != last_logged_arm_gate_reason:
                            LOGGER.info("Web controller arm gate: %s.", arm_gate_reason)
                            last_logged_arm_gate_reason = arm_gate_reason
                        link_state = {
                            "mode": "HIL",
                            "simulation_running": True,
                            "controller_ready": controller_fresh,
                            "controller_connected": pilot_owner,
                            "controller_age_ms": web_input.age_ms(now),
                            "controller_rtt_ms": dashboard.get_pilot_rtt_ms(),
                            "mcu_connected": mcu_fresh,
                            "mcu_calibrated": bool(telemetry and telemetry.calibrated),
                            "mcu_sensor_valid": (
                                None if telemetry is None else telemetry.sensor_valid
                            ),
                            "mcu_failsafe_reason": (
                                None if telemetry is None else telemetry.failsafe_reason
                            ),
                            "mcu_failsafe_latched": (
                                None if telemetry is None else telemetry.failsafe_latched
                            ),
                            "mcu_rx_hz": timing_snapshot["uart_rx_hz"],
                            "mcu_stale_reason": (
                                mcu_stale_reason if not mcu_fresh else None
                            ),
                            "mcu_age_ms": None if telemetry_received_at is None else
                                max(0.0, (now - telemetry_received_at) * 1000.0),
                            "communication_latency_ms": communication_latency_ms,
                            "armed": bool(
                                telemetry and telemetry.armed and bridge_arm_permitted
                                and mcu_fresh
                            ),
                            "pilot_owner": pilot_owner,
                            "pilot_arm_requested": pilot_arm_requested,
                            "pilot_estop_requested": pilot_estop_requested,
                            "arm_gate_reason": arm_gate_reason,
                            "failsafe": (
                                "ESTOP" if web_estop_latched or (
                                    telemetry is not None and
                                    telemetry.failsafe_latched
                                ) else
                                web_failsafe_reason if web_failsafe_reason is not None else
                                controller_failsafe if controller_failsafe is not None else
                                "MCU_STALE" if not mcu_fresh else
                                "ESTOP" if vehicle.emergency_stop_latched else
                                "MCU_ARM_REFUSED" if telemetry and telemetry.armed and
                                    not bridge_arm_permitted else
                                "CLEAR"
                            ),
                            "sensor_tx_hz": timing_snapshot["sensor_tx_hz"],
                            "physics_hz": timing_snapshot["physics_hz"],
                            "uart_tx_hz": timing_snapshot["uart_tx_hz"],
                            "uart_rx_hz": timing_snapshot["uart_rx_hz"],
                            "packet_loss_count": timing_snapshot["packet_loss_count"],
                            "target_rates_hz": {
                                "physics": 1.0 / PHYSICS_STEP_S,
                                "sensor_tx": 1.0 / SENSOR_TX_PERIOD_S,
                                "pilot_tx": 1.0 / PILOT_TX_PERIOD_S,
                                "controller_heartbeat": 30.0,
                            },
                            "timing": timing_snapshot,
                            "invalid_frames": serial_diagnostics["invalid_frames"],
                            "written_frames": serial_write_diagnostics["written_frames"],
                            "sensor_frames_written": serial_write_diagnostics["sensor_frames"],
                            "last_error": (
                                serial_link_state["last_error"] or
                                mcu_stale_reason or last_error
                            ),
                        }
                        payload = {
                            "simulation": state.to_dict(),
                            "mcu": _mcu_state(telemetry),
                            "controller": {
                                "connected": pilot_owner,
                                "age_ms": web_input.age_ms(now),
                                "heartbeat_hz": 30.0 if web_command is not None else None,
                                "setpoint": None if latest_setpoint is None else {
                                    "roll_deg": latest_setpoint.roll_deg,
                                    "pitch_deg": latest_setpoint.pitch_deg,
                                    "yaw_rate_rad_s": latest_setpoint.yaw_rate_rad_s,
                                    "throttle": latest_setpoint.throttle,
                                    "altitude_hold": latest_setpoint.altitude_hold,
                                    "altitude_m": latest_setpoint.altitude_m,
                                },
                            },
                            "link": link_state,
                        }
                        dashboard.publish_simulation_state(payload)
                        last_dashboard_tx = sim_time

                now = high_resolution_time()
                if next_physics <= now:
                    skipped_steps = int((now - next_physics) / PHYSICS_STEP_S) + 1
                    timing.record_scheduler_reset(skipped_steps)
                    next_physics = now + PHYSICS_STEP_S

                delay = next_physics - high_resolution_time()
                if delay > 0:
                    if loop_waiter is None:
                        loop_waiter = HighResolutionWait()
                    loop_waiter.wait(stop, min(delay, 0.001))
            if serial_error["error"] is not None:
                raise RuntimeError(
                    f"MCU serial link failed; virtual propulsion disarmed: {serial_error['error']}"
                )
            if log_errors["error"] is not None:
                raise RuntimeError(f"HIL evidence log failed: {log_errors['error']}")
    except Exception as error:
        vehicle.disarm()
        if "serial" in locals() and isinstance(error, serial.SerialException):
            raise RuntimeError(f"MCU serial link failed; virtual propulsion disarmed: {error}") from error
        raise
    finally:
        vehicle.disarm()
        stop.set()
        if serial_reader is not None and serial_reader.is_alive():
            serial_reader.join(timeout=0.5)
        if serial_writer is not None and serial_writer.is_alive():
            serial_writer.join(timeout=0.5)
        try:
            log_entries.put(None, timeout=1.0)
        except queue.Full:
            print("HIL evidence log queue did not drain before shutdown.")
        if replay_entries is not None:
            try:
                replay_entries.put(None, timeout=1.0)
            except queue.Full:
                print("HIL replay queue did not drain before shutdown.")
        log_thread.join(timeout=2.0)
        if replay_thread is not None:
            replay_thread.join(timeout=2.0)
        dashboard.stop()
        log_file.close()
        if loop_waiter is not None:
            loop_waiter.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="Run the FRDM-MCXA153 UAV serial HIL bridge.")
    parser.add_argument("--port", default="COM5")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument(
        "--mcu-timeout-ms", type=float, default=MCU_TIMEOUT_S * 1000.0,
        help="MCU telemetry timeout in milliseconds (default: 500)",
    )
    parser.add_argument(
        "--host", "--dashboard-host", dest="dashboard_host", default="127.0.0.1",
        help="HTTP and WebSocket bind address; use 0.0.0.0 for LAN controller access",
    )
    parser.add_argument("--dashboard-http-port", type=int, default=8766)
    parser.add_argument("--dashboard-ws-port", type=int, default=8765)
    parser.add_argument(
        "--mock-mcu", action="store_true",
        help="Use a binary-protocol mock MCU instead of opening the serial port",
    )
    parser.add_argument("--log", type=Path, default=Path("frdm_mcxa153_uav_hil.csv"))
    parser.add_argument(
        "--record-replay", type=Path,
        help="Write an opt-in deterministic replay of applied MCU motor commands",
    )
    parser.add_argument(
        "--replay", type=Path,
        help="Replay a recorded MCU motor-command timeline without connecting to an MCU",
    )
    parser.add_argument(
        "--replay-output", type=Path, default=Path("frdm_mcxa153_uav_replay.csv"),
        help="CSV output path used with --replay",
    )
    args = parser.parse_args()
    if args.replay is not None:
        if args.record_replay is not None:
            parser.error("--replay and --record-replay cannot be used together")
        try:
            steps, final_state = replay_file(args.replay, args.replay_output)
        except (OSError, ValueError, RuntimeError) as error:
            parser.error(str(error))
        print(
            f"Replayed {steps} fixed steps; final altitude "
            f"{final_state.altitude_m:.3f} m. Output: {args.replay_output}"
        )
        return
    try:
        run_hil(
            args.port,
            args.baud,
            dashboard_host=args.dashboard_host,
            dashboard_http_port=args.dashboard_http_port,
            dashboard_ws_port=args.dashboard_ws_port,
            log_path=args.log,
            replay_path=args.record_replay,
            mock_mcu=args.mock_mcu,
            mcu_timeout_ms=args.mcu_timeout_ms,
        )
    except KeyboardInterrupt:
        LOGGER.info("HIL bridge interrupted; shutdown DISARM was transmitted.")


if __name__ == "__main__":
    main()
