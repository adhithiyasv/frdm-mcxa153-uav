from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import statistics
import sys
import threading
import time
from typing import Any, Callable

from hil_protocol import (
    CMD_ARM,
    CMD_DISARM,
    MOTOR_TELEMETRY,
    Frame,
    FrameDecoder,
    MotorTelemetry,
    PilotSetpoint,
    VirtualImuMeasurement,
    decode_motor,
    encode_command,
    encode_pilot,
    encode_sync,
    encode_virtual_imu,
)
from simulation.vehicle import VehicleState, VirtualQuadcopter
from windows_timing import HighResolutionWait

SENSOR_PERIOD_S = 0.01
PHYSICS_STEPS_PER_SENSOR = 5
LOG_FIELDS = (
    "host_monotonic_s", "event", "source", "stage",
    "pilot_sequence", "pilot_timestamp_ms",
    "sensor_sequence", "sensor_timestamp_ms",
    "mcu_sequence", "mcu_timestamp_ms",
    "armed", "calibrated", "motor_commands",
    "mcu_attitude_deg", "mcu_rate_rad_s", "mcu_altitude_m",
    "mcu_receive_cycles", "mcu_clock_hz",
    "mcu_control_period_us", "mcu_control_duration_us",
    "mcu_deadline_misses", "mcu_failsafe_count",
    "mcu_failsafe_reason",
    "host_rtt_ms", "packet_age_at_mcu_ingress_ms",
    "clock_sync_uncertainty_ms",
    "sim_time_s", "true_attitude_deg", "true_rate_rad_s",
    "true_altitude_m", "barometer_pressure_pa", "virtual_imu",
    "disturbance_torque_body_nm",
)


def distribution(values: list[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "min": None, "mean": None, "max": None, "p99": None}
    ordered = sorted(values)
    return {
        "count": len(ordered),
        "min": ordered[0],
        "mean": statistics.fmean(ordered),
        "max": ordered[-1],
        "p99": ordered[math.ceil(0.99 * len(ordered)) - 1],
    }


def pilot_timeout_failsafe_passed(
    stage_entry: MotorTelemetry,
    stage_exit: MotorTelemetry,
) -> bool:
    return (
        stage_entry.armed
        and stage_entry.failsafe_count is not None
        and stage_exit.failsafe_count is not None
        and stage_exit.failsafe_count > stage_entry.failsafe_count
        and not stage_exit.armed
        and stage_exit.commands == (0, 0, 0, 0)
        and stage_exit.failsafe_reason == "SENSOR_STALE"
    )


def run_control_ticks(
    control_tick: Callable[..., MotorTelemetry],
    stage: str,
    setpoint: PilotSetpoint,
    count: int,
    disturbance: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> list[MotorTelemetry]:
    return [
        control_tick(stage, setpoint, disturbance=disturbance)
        for _ in range(count)
    ]


def truncated_frame_recovery_passed(telemetry: MotorTelemetry) -> bool:
    return (
        not telemetry.armed
        and telemetry.commands == (0, 0, 0, 0)
    )


class McuClockMapper:
    """Map MCU cycles to host time using serial-exchange midpoint samples."""

    def __init__(self) -> None:
        self._previous_raw: int | None = None
        self._unwrapped_cycles = 0
        self._clock_hz: int | None = None
        self._best_offset_s: float | None = None
        self._best_uncertainty_s: float | None = None
        self._best_rtt_s: float | None = None
        self._observations: list[tuple[int, float, float]] = []
        self._fit_origin_cycles: float | None = None
        self._fit_origin_host_s: float | None = None
        self._fit_scale: float | None = None

    def _unwrap(self, raw_cycles: int) -> int:
        if self._previous_raw is None:
            self._unwrapped_cycles = raw_cycles
        else:
            delta = (raw_cycles - self._previous_raw) & 0xFFFFFFFF
            if delta >= 0x80000000:
                raise ValueError("MCU cycle counter moved backwards or wrapped ambiguously")
            self._unwrapped_cycles += delta
        self._previous_raw = raw_cycles
        return self._unwrapped_cycles

    def observe_sync(
        self,
        telemetry: MotorTelemetry,
        host_tx_s: float,
        host_rx_s: float,
    ) -> None:
        cycles = self._validated_cycles(telemetry, host_tx_s, host_rx_s)
        rtt_s = host_rx_s - host_tx_s
        offset_s = (host_tx_s + host_rx_s) / 2.0 - cycles / self._clock_hz
        if self._best_rtt_s is None or rtt_s < self._best_rtt_s:
            self._best_rtt_s = rtt_s
            self._best_offset_s = offset_s
            self._best_uncertainty_s = rtt_s / 2.0
        self._add_observation(cycles, host_tx_s, host_rx_s)

    def host_receive_time_s(self, telemetry: MotorTelemetry) -> float:
        if (
            self._best_offset_s is None or telemetry.mcu_receive_cycles is None
            or telemetry.mcu_clock_hz != self._clock_hz
        ):
            raise ValueError("MCU clock offset is not calibrated")
        cycles = self._unwrap(telemetry.mcu_receive_cycles)
        return self._map_cycles(cycles)

    def observe_exchange(
        self,
        telemetry: MotorTelemetry,
        host_tx_s: float,
        host_rx_s: float,
    ) -> float:
        cycles = self._validated_cycles(telemetry, host_tx_s, host_rx_s)
        self._add_observation(cycles, host_tx_s, host_rx_s)
        return self._map_cycles(cycles)

    def _validated_cycles(
        self,
        telemetry: MotorTelemetry,
        host_tx_s: float,
        host_rx_s: float,
    ) -> int:
        if telemetry.mcu_receive_cycles is None or telemetry.mcu_clock_hz is None:
            raise ValueError("firmware lacks MCU timing telemetry; update and flash HIL firmware")
        if telemetry.mcu_clock_hz <= 0 or host_rx_s < host_tx_s:
            raise ValueError("invalid MCU clock synchronization sample")
        if self._clock_hz is None:
            self._clock_hz = telemetry.mcu_clock_hz
        elif telemetry.mcu_clock_hz != self._clock_hz:
            raise ValueError("MCU reported an inconsistent nominal clock rate")
        return self._unwrap(telemetry.mcu_receive_cycles)

    def _add_observation(self, cycles: int, host_tx_s: float, host_rx_s: float) -> None:
        rtt_s = host_rx_s - host_tx_s
        midpoint_s = (host_tx_s + host_rx_s) / 2.0
        weight = 1.0 / max(rtt_s, 0.001) ** 2
        self._observations.append((cycles, midpoint_s, weight))
        if len(self._observations) < 8 or self._clock_hz is None:
            return

        origin_cycles = self._observations[0][0]
        cycle_span_s = (
            self._observations[-1][0] - origin_cycles
        ) / self._clock_hz
        if cycle_span_s < 0.5:
            return

        weighted_cycles = [
            (sample_cycles - origin_cycles) / self._clock_hz
            for sample_cycles, _, _ in self._observations
        ]
        weighted_hosts = [sample_host for _, sample_host, _ in self._observations]
        weights = [sample_weight for _, _, sample_weight in self._observations]
        total_weight = sum(weights)
        mean_cycles_s = sum(
            value * weight for value, weight in zip(weighted_cycles, weights)
        ) / total_weight
        mean_host_s = sum(
            value * weight for value, weight in zip(weighted_hosts, weights)
        ) / total_weight
        variance = sum(
            weight * (value - mean_cycles_s) ** 2
            for value, weight in zip(weighted_cycles, weights)
        )
        if variance <= 0.0:
            return
        covariance = sum(
            weight * (cycle_s - mean_cycles_s) * (host_s - mean_host_s)
            for cycle_s, host_s, weight in zip(
                weighted_cycles, weighted_hosts, weights
            )
        )
        scale = covariance / variance
        estimated_hz = self._clock_hz / scale if scale > 0.0 else 0.0
        if not math.isfinite(estimated_hz) or not (
            0.9 * self._clock_hz <= estimated_hz <= 1.1 * self._clock_hz
        ):
            raise ValueError("measured MCU clock rate is inconsistent with its nominal rate")
        self._fit_origin_cycles = origin_cycles + mean_cycles_s * self._clock_hz
        self._fit_origin_host_s = mean_host_s
        self._fit_scale = scale

    def _map_cycles(self, cycles: int) -> float:
        if self._fit_origin_cycles is not None:
            if self._fit_origin_host_s is None or self._fit_scale is None:
                raise ValueError("incomplete MCU clock-rate fit")
            return self._fit_origin_host_s + self._fit_scale * (
                cycles - self._fit_origin_cycles
            ) / self._clock_hz
        if self._best_offset_s is None or self._clock_hz is None:
            raise ValueError("MCU clock offset is not calibrated")
        return cycles / self._clock_hz + self._best_offset_s

    @property
    def estimated_clock_hz(self) -> float | None:
        if self._clock_hz is None:
            return None
        if self._fit_scale is None:
            return float(self._clock_hz)
        return self._clock_hz / self._fit_scale

    @property
    def uncertainty_ms(self) -> float | None:
        if self._best_uncertainty_s is None:
            return None
        return self._best_uncertainty_s * 1000.0


class SerialHIL:
    def __init__(self, port: Any):
        self.port = port
        self.decoder = FrameDecoder()

    def exchange(self, packet: bytes, sequence: int, timestamp_ms: int) -> tuple[Frame, float, float]:
        started = time.perf_counter()
        written = self.port.write(packet)
        if written != len(packet):
            raise OSError(f"partial UART write: {written}/{len(packet)} bytes")
        return self.receive(sequence, timestamp_ms, started)

    def receive(
        self, sequence: int, timestamp_ms: int, started: float | None = None,
    ) -> tuple[Frame, float, float]:
        if started is None:
            started = time.perf_counter()
        deadline = time.perf_counter() + 1.0
        while time.perf_counter() < deadline:
            available = int(getattr(self.port, "in_waiting", 0))
            data = self.port.read(max(1, available))
            if not data:
                continue
            for frame in self.decoder.feed(data):
                if (
                    frame.packet_type == MOTOR_TELEMETRY
                    and frame.sequence == sequence
                    and frame.timestamp_ms == timestamp_ms
                ):
                    return frame, started, time.perf_counter()
        raise TimeoutError(
            f"no matching MCU telemetry for sequence={sequence}, timestamp_ms={timestamp_ms}"
        )

    def send(self, packet: bytes) -> float:
        started = time.perf_counter()
        written = self.port.write(packet)
        if written != len(packet):
            raise OSError(f"partial UART write: {written}/{len(packet)} bytes")
        return started

    def send_frames(self, packets: tuple[bytes, ...]) -> float:
        return self.send(b"".join(packets))


def _json(value: object) -> str:
    return json.dumps(value, separators=(",", ":"), allow_nan=False)


def _attitude_deg(state: VehicleState) -> tuple[float, float, float]:
    return tuple(math.degrees(value) for value in state.physics.roll_pitch_yaw_rad)


def _await_startup_self_test(port: Any, timeout_s: float) -> bool:
    deadline = time.perf_counter() + timeout_s
    received = bytearray()
    while time.perf_counter() < deadline:
        received.extend(port.read(128))
        if b"Hello from MCXA153!" in received:
            return True
        if len(received) > 512:
            del received[:-128]
    return False


def run_acceptance(port_name: str, baud: int, log_path: Path, summary_path: Path) -> int:
    try:
        import serial
        from serial.tools import list_ports
    except ImportError as error:
        raise RuntimeError("pyserial is required; install requirements.txt") from error

    if log_path.exists() or summary_path.exists():
        raise FileExistsError("acceptance output exists; choose new log and summary paths")

    discovered = [
        {"device": info.device, "description": info.description}
        for info in list_ports.comports()
    ]
    if not any(item["device"].upper() == port_name.upper() for item in discovered):
        summary = {
            "schema": "frdm-mcxa153-uav-hil-acceptance-v1",
            "status": "NOT_RUN",
            "live_hardware": False,
            "port": port_name,
            "baud": baud,
            "reason": "requested serial port is not enumerated; no MCU was contacted",
            "available_ports": discovered,
            "csv_log": None,
            "timing": {},
        }
        summary_path.parent.mkdir(parents=True, exist_ok=True)
        summary_path.write_text(
            json.dumps(summary, indent=2, allow_nan=False) + "\n", encoding="utf-8"
        )
        print(f"NOT RUN: {port_name} is not present; no serial device was opened.")
        print(f"Available ports: {json.dumps(discovered, separators=(',', ':'))}")
        print(f"Status summary: {summary_path}")
        return 2

    serial_port = serial.Serial(
        port_name, baudrate=baud, bytesize=8, parity="N", stopbits=1,
        timeout=0.01, write_timeout=0.25,
    )
    tests: dict[str, dict[str, Any]] = {}
    timing: dict[str, list[float]] = {
        "host_rtt_ms": [],
        "packet_age_at_mcu_ingress_ms": [],
        "mcu_control_period_us": [],
        "mcu_control_duration_us": [],
    }
    counters = {"mcu_deadline_misses": 0, "mcu_failsafe_count": 0}
    wait_stop = threading.Event()
    waiter: HighResolutionWait | None = None
    summary: dict[str, Any] = {
        "schema": "frdm-mcxa153-uav-hil-acceptance-v1",
        "status": "INCOMPLETE",
        "live_hardware": True,
        "port": port_name,
        "baud": baud,
        "source": "scripted pilot setpoints; simulated onboard IMU/barometer",
        "physical_actuator_outputs_enabled": False,
        "tests": tests,
        "timing": {},
        "notes": [
            "MCU packet age is estimated from serial-exchange host midpoints; the cycle-rate fit uses matched MCU telemetry and uncertainty is at least half the best SYNC RTT.",
            "MCU control duration covers update_hil_motors only, not the UART frame parser or telemetry transmission.",
            "Hover thresholds are simulation acceptance thresholds, not physical-flight criteria.",
        ],
    }
    log_file = None
    writer: csv.DictWriter | None = None
    try:
        if not _await_startup_self_test(serial_port, 1.5):
            tests["startup_self_test"] = {
                "status": "UNVERIFIED",
                "reason": "fresh post-self-test firmware greeting not observed; reset the board and retry",
            }
            summary["status"] = "BLOCKED"
            print("BLOCKED: fresh FRDM-MCXA153 startup self-test greeting was not observed.")
            return 3

        log_path.parent.mkdir(parents=True, exist_ok=True)
        log_file = log_path.open("x", encoding="utf-8", newline="")
        writer = csv.DictWriter(log_file, fieldnames=LOG_FIELDS)
        writer.writeheader()
        link = SerialHIL(serial_port)
        waiter = HighResolutionWait()
        clock = McuClockMapper()
        command_sequence = 0

        def next_command_sequence() -> int:
            nonlocal command_sequence
            sequence = command_sequence
            command_sequence = (command_sequence + 1) & 0xFFFF
            return sequence

        def wait_until(timeout_s: float) -> None:
            if waiter is None:
                raise RuntimeError("acceptance timing waiter is unavailable")
            waiter.wait(wait_stop, timeout_s)

        for sync_sequence in range(5):
            timestamp_ms = int(time.perf_counter() * 1000) & 0xFFFFFFFF
            frame, tx_s, rx_s = link.exchange(
                encode_sync(sync_sequence, timestamp_ms), sync_sequence, timestamp_ms
            )
            telemetry = decode_motor(frame)
            clock.observe_sync(telemetry, tx_s, rx_s)
            if telemetry.armed or telemetry.commands != (0, 0, 0, 0):
                raise RuntimeError("MCU did not remain disarmed during clock synchronization")
        tests["startup_self_test"] = {"status": "PASS", "evidence": "fresh firmware greeting observed"}
        tests["clock_sync"] = {
            "status": "PASS",
            "samples": 5,
            "best_rtt_ms": clock._best_rtt_s * 1000.0 if clock._best_rtt_s is not None else None,
            "uncertainty_ms": clock.uncertainty_ms,
        }

        vehicle = VirtualQuadcopter(sensor_sample_rate_hz=100.0)
        sensor_sequence = 0
        pilot_sequence = 0
        last_sensor_timestamp_ms = -1
        current_telemetry: MotorTelemetry | None = None
        current_state = vehicle.state()
        current_commands = (0, 0, 0, 0)
        sample_number = 0
        hover_history: list[VehicleState] = []
        roll_step_states: list[VehicleState] = []
        pitch_step_states: list[VehicleState] = []
        disturbance_states: list[VehicleState] = []
        recovery_states: list[VehicleState] = []
        roll_motor_values: list[tuple[int, int, int, int]] = []
        pitch_motor_values: list[tuple[int, int, int, int]] = []
        stage_armed: dict[str, bool] = {}
        next_due = time.perf_counter()

        def write_event(
            event: str,
            stage: str,
            state: VehicleState,
            telemetry: MotorTelemetry | None = None,
            pilot_seq: int | None = None,
            pilot_timestamp: int | None = None,
            sensor_seq: int | None = None,
            sensor_timestamp: int | None = None,
            mcu_seq: int | None = None,
            mcu_timestamp: int | None = None,
            rtt_ms: float | None = None,
            packet_age_ms: float | None = None,
            disturbance: tuple[float, float, float] = (0.0, 0.0, 0.0),
        ) -> None:
            if writer is None:
                return
            writer.writerow({
                "host_monotonic_s": time.perf_counter(),
                "event": event,
                "source": "SCRIPTED ACCEPTANCE / VIRTUAL PLANT",
                "stage": stage,
                "pilot_sequence": "" if pilot_seq is None else pilot_seq,
                "pilot_timestamp_ms": "" if pilot_timestamp is None else pilot_timestamp,
                "sensor_sequence": "" if sensor_seq is None else sensor_seq,
                "sensor_timestamp_ms": "" if sensor_timestamp is None else sensor_timestamp,
                "mcu_sequence": "" if mcu_seq is None else mcu_seq,
                "mcu_timestamp_ms": "" if mcu_timestamp is None else mcu_timestamp,
                "armed": "" if telemetry is None else int(telemetry.armed),
                "calibrated": "" if telemetry is None else int(telemetry.calibrated),
                "motor_commands": "" if telemetry is None else _json(telemetry.commands),
                "mcu_attitude_deg": "" if telemetry is None else _json(telemetry.attitude_deg),
                "mcu_rate_rad_s": "" if telemetry is None else _json(telemetry.angular_rate_rad_s),
                "mcu_altitude_m": "" if telemetry is None else telemetry.altitude_m,
                "mcu_receive_cycles": "" if telemetry is None else telemetry.mcu_receive_cycles,
                "mcu_clock_hz": "" if telemetry is None else telemetry.mcu_clock_hz,
                "mcu_control_period_us": "" if telemetry is None else telemetry.control_period_us,
                "mcu_control_duration_us": "" if telemetry is None else telemetry.control_duration_us,
                "mcu_deadline_misses": "" if telemetry is None else telemetry.control_deadline_misses,
                "mcu_failsafe_count": "" if telemetry is None else telemetry.failsafe_count,
                "mcu_failsafe_reason": "" if telemetry is None else telemetry.failsafe_reason,
                "host_rtt_ms": "" if rtt_ms is None else rtt_ms,
                "packet_age_at_mcu_ingress_ms": "" if packet_age_ms is None else packet_age_ms,
                "clock_sync_uncertainty_ms": "" if packet_age_ms is None else clock.uncertainty_ms,
                "sim_time_s": state.timestamp_s,
                "true_attitude_deg": _json(_attitude_deg(state)),
                "true_rate_rad_s": _json(state.physics.angular_rate_frd_rad_s),
                "true_altitude_m": state.altitude_m,
                "barometer_pressure_pa": state.sensors.barometric_pressure_pa,
                "virtual_imu": _json({
                    "acceleration_frd_m_s2": state.sensors.accelerometer_frd_m_s2,
                    "gyroscope_frd_rad_s": state.sensors.gyroscope_frd_rad_s,
                }),
                "disturbance_torque_body_nm": _json(disturbance),
            })

        def build_pilot(
            setpoint: PilotSetpoint,
        ) -> tuple[int, int, bytes]:
            nonlocal pilot_sequence
            timestamp = int(current_state.timestamp_s * 1000) & 0xFFFFFFFF
            sequence = pilot_sequence
            packet = encode_pilot(sequence, timestamp, setpoint)
            pilot_sequence = (pilot_sequence + 1) & 0xFFFF
            return sequence, timestamp, packet

        def send_pilot(setpoint: PilotSetpoint, stage: str) -> tuple[int, int]:
            sequence, timestamp, packet = build_pilot(setpoint)
            link.send(packet)
            write_event(
                "PILOT_SETPOINT_TX", stage, current_state,
                current_telemetry, pilot_seq=sequence, pilot_timestamp=timestamp,
            )
            return sequence, timestamp

        def control_tick(
            stage: str,
            setpoint: PilotSetpoint,
            send_pilot_frame: bool = True,
            disturbance: tuple[float, float, float] = (0.0, 0.0, 0.0),
        ) -> MotorTelemetry:
            nonlocal current_state, current_telemetry, current_commands
            nonlocal sensor_sequence, last_sensor_timestamp_ms, sample_number, next_due
            now = time.perf_counter()
            if now < next_due:
                wait_until(next_due - now)
            elif now - next_due > SENSOR_PERIOD_S:
                next_due = now
            next_due += SENSOR_PERIOD_S
            for _ in range(PHYSICS_STEPS_PER_SENSOR):
                current_state = vehicle.step(
                    current_commands if vehicle.armed else (0, 0, 0, 0),
                    disturbance_torque_body_nm=disturbance,
                )
                write_event("VIRTUAL_PLANT_STEP", stage, current_state,
                            current_telemetry, disturbance=disturbance)
            pilot_packet = None
            if send_pilot_frame:
                pilot_seq, pilot_timestamp, pilot_packet = build_pilot(setpoint)
                write_event(
                    "PILOT_SETPOINT_TX", stage, current_state,
                    current_telemetry, pilot_seq=pilot_seq,
                    pilot_timestamp=pilot_timestamp,
                )
            else:
                pilot_seq = pilot_timestamp = None

            sensor = current_state.sensors
            sensor_timestamp = int(sensor.timestamp_s * 1000) & 0xFFFFFFFF
            if sensor_timestamp == last_sensor_timestamp_ms:
                raise RuntimeError("virtual sensor timestamp did not advance")
            last_sensor_timestamp_ms = sensor_timestamp
            sensor_seq = sensor_sequence
            sensor_packet = encode_virtual_imu(
                sensor_seq, sensor_timestamp,
                VirtualImuMeasurement(
                    sensor.accelerometer_frd_m_s2,
                    sensor.gyroscope_frd_rad_s,
                    sensor.barometric_pressure_pa,
                ),
            )
            generated_at = time.perf_counter()
            sensor_tx_s = (
                link.send_frames((pilot_packet, sensor_packet))
                if pilot_packet is not None
                else link.send(sensor_packet)
            )
            write_event(
                "VIRTUAL_IMU_TX", stage, current_state, current_telemetry,
                pilot_seq, pilot_timestamp, sensor_seq, sensor_timestamp,
            )
            frame, _, host_rx_s = link.receive(
                sensor_seq, sensor_timestamp, sensor_tx_s
            )
            current_telemetry = decode_motor(frame)
            if (
                current_telemetry.mcu_receive_cycles is None
                or current_telemetry.mcu_clock_hz is None
            ):
                raise RuntimeError(
                    "MCU timing diagnostics missing; build and flash the updated HIL firmware"
                )
            mcu_ingress_host_s = clock.observe_exchange(
                current_telemetry, sensor_tx_s, host_rx_s
            )
            packet_age_ms = (mcu_ingress_host_s - generated_at) * 1000.0
            rtt_ms = (host_rx_s - sensor_tx_s) * 1000.0
            timing["host_rtt_ms"].append(rtt_ms)
            timing["packet_age_at_mcu_ingress_ms"].append(packet_age_ms)
            if current_telemetry.control_period_us:
                timing["mcu_control_period_us"].append(
                    float(current_telemetry.control_period_us)
                )
            if (
                current_telemetry.calibrated
                and current_telemetry.control_duration_us is not None
                and current_telemetry.control_duration_us > 0
            ):
                timing["mcu_control_duration_us"].append(
                    float(current_telemetry.control_duration_us)
                )
            counters["mcu_deadline_misses"] = (
                current_telemetry.control_deadline_misses or 0
            )
            counters["mcu_failsafe_count"] = current_telemetry.failsafe_count or 0
            write_event(
                "MCU_MOTOR_TELEMETRY", stage, current_state, current_telemetry,
                pilot_seq, pilot_timestamp, sensor_seq, sensor_timestamp,
                frame.sequence, frame.timestamp_ms, rtt_ms, packet_age_ms,
                disturbance,
            )
            current_commands = (
                current_telemetry.commands if current_telemetry.armed
                else (0, 0, 0, 0)
            )
            if current_telemetry.armed and not vehicle.armed and not vehicle.arm():
                raise RuntimeError("virtual ESC model refused MCU armed state")
            if not current_telemetry.armed and vehicle.armed:
                vehicle.disarm()
            sensor_sequence = (sensor_sequence + 1) & 0xFFFF
            sample_number += 1
            return current_telemetry

        neutral = PilotSetpoint(0.0, 0.0, 0.0, 0.0)
        for _ in range(12):
            current_telemetry = control_tick("neutral_calibration", neutral)
        tests["neutral_calibration"] = {
            "status": "PASS" if current_telemetry.calibrated else "FAIL",
            "samples": sample_number,
            "mcu_calibrated": current_telemetry.calibrated,
        }
        if not current_telemetry.calibrated:
            raise RuntimeError("MCU did not calibrate from 12 stationary virtual IMU samples")

        if link.port.write(b"\xA5\x5A") != 2:
            raise OSError("failed to write truncated HIL frame bytes")
        recovery_deadline = time.perf_counter() + 0.05
        while time.perf_counter() < recovery_deadline:
            if int(getattr(link.port, "in_waiting", 0)) > 0:
                break
            remaining = recovery_deadline - time.perf_counter()
            if remaining <= 0:
                break
            wait_until(min(0.001, remaining))
        recovery_timestamp = int(time.perf_counter() * 1000) & 0xFFFFFFFF
        recovery_sequence = next_command_sequence()
        recovery_frame, _, recovery_rx_s = link.exchange(
            encode_sync(recovery_sequence, recovery_timestamp),
            recovery_sequence, recovery_timestamp,
        )
        recovery_telemetry = decode_motor(recovery_frame)
        tests["truncated_frame_recovery"] = {
            "status": (
                "PASS" if truncated_frame_recovery_passed(recovery_telemetry)
                else "FAIL"
            ),
            "mcu_armed": recovery_telemetry.armed,
            "motor_commands": recovery_telemetry.commands,
        }

        primed_telemetry = control_tick(
            "direct_arm_high_throttle_prime",
            neutral,
            send_pilot_frame=False,
        )
        if primed_telemetry.sensor_valid is not True:
            raise RuntimeError("fresh virtual IMU telemetry was not accepted before ARM")

        high_throttle_setpoint = PilotSetpoint(0.0, 0.0, 0.0, 0.60)
        pilot_seq, pilot_timestamp = send_pilot(high_throttle_setpoint, "direct_arm_high_throttle")
        high_arm_timestamp = int(time.perf_counter() * 1000) & 0xFFFFFFFF
        high_arm_sequence = next_command_sequence()
        link.send(
            encode_command(high_arm_sequence, high_arm_timestamp, CMD_ARM)
        )
        write_event(
            "MCU_HIGH_THROTTLE_ARM_TX", "direct_arm_high_throttle",
            current_state, current_telemetry, pilot_seq, pilot_timestamp,
        )
        high_arm_telemetry = control_tick(
            "direct_arm_high_throttle_probe",
            high_throttle_setpoint,
            send_pilot_frame=False,
        )
        tests["direct_high_throttle_arm_rejected"] = {
            "status": "PASS" if not high_arm_telemetry.armed
            and high_arm_telemetry.commands == (0, 0, 0, 0)
            else "FAIL",
            "mcu_armed": high_arm_telemetry.armed,
            "motor_commands": high_arm_telemetry.commands,
            "confirmation": "follow-up virtual IMU telemetry",
        }
        if high_arm_telemetry.armed or high_arm_telemetry.commands != (0, 0, 0, 0):
            raise RuntimeError(
                "MCU remained armed or reported nonzero motors after high-throttle ARM probe"
            )
        current_telemetry = high_arm_telemetry

        hover_setpoint = PilotSetpoint(0.0, 0.0, 0.0, 0.0, True, 0.3)
        pilot_seq, pilot_timestamp = send_pilot(hover_setpoint, "arm_hover")
        arm_timestamp = int(time.perf_counter() * 1000) & 0xFFFFFFFF
        arm_sequence = next_command_sequence()
        arm_frame, arm_tx_s, arm_rx_s = link.exchange(
            encode_command(arm_sequence, arm_timestamp, CMD_ARM),
            arm_sequence, arm_timestamp,
        )
        arm_telemetry = decode_motor(arm_frame)
        write_event(
            "MCU_ARM_RESPONSE", "arm_hover", current_state, arm_telemetry,
            pilot_seq, pilot_timestamp, mcu_seq=arm_frame.sequence,
            mcu_timestamp=arm_frame.timestamp_ms,
            rtt_ms=(arm_rx_s - arm_tx_s) * 1000.0,
        )
        tests["arm"] = {
            "status": "PASS" if arm_telemetry.armed else "FAIL",
            "mcu_armed": arm_telemetry.armed,
        }
        if tests["arm"]["status"] != "PASS":
            raise RuntimeError("MCU rejected the safe ARM request")
        current_telemetry = arm_telemetry
        if current_telemetry.armed and not vehicle.arm():
            raise RuntimeError("virtual ESC model refused ARM")

        pre_sync_commands = [
            telemetry.commands
            for telemetry in run_control_ticks(
                control_tick, "sync_motor_zero", hover_setpoint, 10
            )
        ]
        if not any(
            command > 0
            for commands in pre_sync_commands
            for command in commands
        ):
            raise RuntimeError("armed control did not produce nonzero motor commands before SYNC")

        sync_timestamp = int(time.perf_counter() * 1000) & 0xFFFFFFFF
        sync_sequence = next_command_sequence()
        sync_frame, sync_tx_s, sync_rx_s = link.exchange(
            encode_sync(sync_sequence, sync_timestamp),
            sync_sequence, sync_timestamp,
        )
        sync_telemetry = decode_motor(sync_frame)
        write_event(
            "MCU_SYNC_ZERO_RESPONSE", "sync_motor_zero", current_state,
            sync_telemetry, mcu_seq=sync_frame.sequence,
            mcu_timestamp=sync_frame.timestamp_ms,
            rtt_ms=(sync_rx_s - sync_tx_s) * 1000.0,
        )
        tests["sync_motor_zero"] = {
            "status": "PASS" if not sync_telemetry.armed
            and sync_telemetry.commands == (0, 0, 0, 0)
            else "FAIL",
            "mcu_armed": sync_telemetry.armed,
            "motor_commands": sync_telemetry.commands,
        }
        if sync_telemetry.armed or sync_telemetry.commands != (0, 0, 0, 0):
            raise RuntimeError("SYNC did not immediately disarm and zero motors")
        vehicle.disarm()

        rearm_prime_telemetry = control_tick(
            "rearm_prime_after_sync", hover_setpoint,
        )
        tests["rearm_prime_after_sync"] = {
            "status": "PASS" if not rearm_prime_telemetry.armed
            and rearm_prime_telemetry.commands == (0, 0, 0, 0)
            else "FAIL",
            "mcu_armed": rearm_prime_telemetry.armed,
            "motor_commands": rearm_prime_telemetry.commands,
        }
        if (
            rearm_prime_telemetry.armed
            or rearm_prime_telemetry.commands != (0, 0, 0, 0)
        ):
            raise RuntimeError("MCU did not remain disarmed while priming after SYNC")

        pilot_seq, pilot_timestamp = send_pilot(hover_setpoint, "rearm_after_sync")
        rearm_timestamp = int(time.perf_counter() * 1000) & 0xFFFFFFFF
        rearm_sequence = next_command_sequence()
        rearm_frame, rearm_tx_s, rearm_rx_s = link.exchange(
            encode_command(rearm_sequence, rearm_timestamp, CMD_ARM),
            rearm_sequence, rearm_timestamp,
        )
        arm_telemetry = decode_motor(rearm_frame)
        write_event(
            "MCU_REARM_RESPONSE", "rearm_after_sync", current_state,
            arm_telemetry, pilot_seq, pilot_timestamp,
            mcu_seq=rearm_frame.sequence, mcu_timestamp=rearm_frame.timestamp_ms,
            rtt_ms=(rearm_rx_s - rearm_tx_s) * 1000.0,
        )
        if not arm_telemetry.armed:
            raise RuntimeError("MCU did not re-arm after SYNC")
        current_telemetry = arm_telemetry
        if not vehicle.arm():
            raise RuntimeError("virtual ESC model refused re-ARM")

        hover_history = []
        hover_armed_throughout = bool(current_telemetry and current_telemetry.armed)
        for _ in range(100):
            current_telemetry = control_tick("altitude_hold_hover", hover_setpoint)
            hover_history.append(current_state)
            hover_armed_throughout = hover_armed_throughout and current_telemetry.armed
        final_hover = hover_history[-10:]
        final_altitude = statistics.fmean(state.altitude_m for state in final_hover)
        final_vertical_speed = statistics.fmean(
            -state.physics.velocity_ned_m_s[2] for state in final_hover
        )
        max_hover_tilt = max(
            max(abs(value) for value in _attitude_deg(state)[:2])
            for state in hover_history
        )
        hover_pass = (
            hover_armed_throughout
            and abs(final_altitude - 0.3) <= 0.15
            and abs(final_vertical_speed) <= 0.25
            and max_hover_tilt <= 5.0
        )
        tests["hover_stability"] = {
            "status": "PASS" if hover_pass else "FAIL",
            "target_altitude_m": 0.3,
            "final_altitude_mean_m": final_altitude,
            "final_vertical_speed_mean_m_s": final_vertical_speed,
            "max_roll_pitch_deg": max_hover_tilt,
            "mcu_armed_throughout": hover_armed_throughout,
            "thresholds": {
                "altitude_error_m": 0.15,
                "vertical_speed_m_s": 0.25,
                "roll_pitch_deg": 5.0,
            },
        }

        def run_step_phase(
            name: str, setpoint: PilotSetpoint, target: list[VehicleState],
            count: int = 50,
            disturbance: tuple[float, float, float] = (0.0, 0.0, 0.0),
        ) -> None:
            stage_armed[name] = bool(current_telemetry and current_telemetry.armed)
            for current in run_control_ticks(
                control_tick, name, setpoint, count, disturbance
            ):
                target.append(current_state)
                stage_armed[name] = stage_armed[name] and current.armed
                if current.armed and any(command > 0 for command in current.commands):
                    if name == "roll_step_positive":
                        roll_motor_values.append(current.commands)
                    elif name == "pitch_step_forward":
                        pitch_motor_values.append(current.commands)

        run_step_phase(
            "roll_step_positive",
            PilotSetpoint(5.0, 0.0, 0.0, 0.0, True, 0.3),
            roll_step_states,
        )
        run_step_phase("roll_recovery", hover_setpoint, recovery_states)
        run_step_phase(
            "pitch_step_forward",
            PilotSetpoint(0.0, -5.0, 0.0, 0.0, True, 0.3),
            pitch_step_states,
        )
        run_step_phase("pitch_recovery", hover_setpoint, recovery_states)
        disturbance = (0.002, 0.0, 0.0)
        run_step_phase(
            "simulated_disturbance",
            hover_setpoint,
            disturbance_states,
            count=25,
            disturbance=disturbance,
        )
        stage_armed["disturbance_recovery"] = bool(
            current_telemetry and current_telemetry.armed
        )
        for _ in range(100):
            current_telemetry = control_tick(
                "disturbance_recovery", hover_setpoint, disturbance=(0.0, 0.0, 0.0)
            )
            recovery_states.append(current_state)
            stage_armed["disturbance_recovery"] = (
                stage_armed["disturbance_recovery"] and current_telemetry.armed
            )

        roll_motor_response = any(
            commands[0] + commands[3] > commands[1] + commands[2] + 5
            for commands in roll_motor_values
        )
        pitch_motor_response = any(
            commands[0] + commands[1] < commands[2] + commands[3] - 5
            for commands in pitch_motor_values
        )
        positive_roll_response = max(
            (_attitude_deg(state)[0] for state in roll_step_states),
            default=0.0,
        ) > 0.05
        negative_pitch_response = min(
            (_attitude_deg(state)[1] for state in pitch_step_states),
            default=0.0,
        ) < -0.05
        roll_pitch_armed = all(
            stage_armed.get(name, False)
            for name in (
                "roll_step_positive", "roll_recovery",
                "pitch_step_forward", "pitch_recovery",
            )
        )
        roll_pitch_pass = (
            roll_motor_response and pitch_motor_response
            and positive_roll_response and negative_pitch_response
            and roll_pitch_armed
        )
        tests["roll_pitch_response"] = {
            "status": "PASS" if roll_pitch_pass else "FAIL",
            "roll_motor_differential": roll_motor_response,
            "pitch_motor_differential": pitch_motor_response,
            "positive_roll_attitude": positive_roll_response,
            "negative_pitch_attitude": negative_pitch_response,
            "mcu_armed_throughout": roll_pitch_armed,
            "roll_samples": len(roll_step_states),
            "pitch_samples": len(pitch_step_states),
        }
        disturbance_peak = max(
            (abs(_attitude_deg(state)[0]) for state in disturbance_states),
            default=0.0,
        )
        recovery_final = statistics.fmean(
            abs(_attitude_deg(state)[0]) for state in recovery_states[-10:]
        )
        disturbance_armed = (
            stage_armed.get("simulated_disturbance", False)
            and stage_armed.get("disturbance_recovery", False)
        )
        disturbance_pass = (
            disturbance_armed
            and disturbance_peak > 0.05
            and recovery_final < disturbance_peak
        )
        tests["disturbance_rejection"] = {
            "status": "PASS" if disturbance_pass else "FAIL",
            "peak_roll_deg": disturbance_peak,
            "final_mean_abs_roll_deg": recovery_final,
            "mcu_armed_throughout": disturbance_armed,
        }

        timeout_stage_entry = current_telemetry
        for _ in range(40):
            current_telemetry = control_tick(
                "pilot_timeout_failsafe", hover_setpoint, send_pilot_frame=False
            )
        failsafe_pass = pilot_timeout_failsafe_passed(
            timeout_stage_entry, current_telemetry
        )
        tests["pilot_timeout_failsafe"] = {
            "status": "PASS" if failsafe_pass else "FAIL",
            "mcu_armed_at_stage_entry": timeout_stage_entry.armed,
            "mcu_armed": current_telemetry.armed,
            "motor_commands": current_telemetry.commands,
            "mcu_failsafe_count_at_stage_entry": timeout_stage_entry.failsafe_count,
            "mcu_failsafe_count": counters["mcu_failsafe_count"],
            "mcu_failsafe_reason": current_telemetry.failsafe_reason,
        }

        disarm_timestamp = int(time.perf_counter() * 1000) & 0xFFFFFFFF
        disarm_sequence = next_command_sequence()
        disarm_frame, disarm_tx_s, disarm_rx_s = link.exchange(
            encode_command(disarm_sequence, disarm_timestamp, CMD_DISARM),
            disarm_sequence, disarm_timestamp,
        )
        final_telemetry = decode_motor(disarm_frame)
        write_event(
            "MCU_DISARM_CONFIRMED", "shutdown", current_state, final_telemetry,
            mcu_seq=disarm_frame.sequence, mcu_timestamp=disarm_frame.timestamp_ms,
            rtt_ms=(disarm_rx_s - disarm_tx_s) * 1000.0,
        )
        tests["final_disarm"] = {
            "status": (
                "PASS" if not final_telemetry.armed
                and final_telemetry.commands == (0, 0, 0, 0) else "FAIL"
            ),
            "mcu_armed": final_telemetry.armed,
            "motor_commands": final_telemetry.commands,
        }
        summary["status"] = (
            "PASS" if all(item.get("status") == "PASS" for item in tests.values())
            else "FAIL"
        )
        summary["csv_log"] = str(log_path)
        summary["sample_count"] = sample_number
        summary["timing"] = {
            name: distribution(values) for name, values in timing.items()
        }
        summary["timing"]["mcu_deadline_misses_total"] = counters["mcu_deadline_misses"]
        summary["timing"]["mcu_failsafe_count"] = counters["mcu_failsafe_count"]
        summary["timing"]["clock_sync_uncertainty_ms"] = clock.uncertainty_ms
        summary["timing"]["mcu_clock_hz_estimate"] = clock.estimated_clock_hz
        return 0 if summary["status"] == "PASS" else 1
    except Exception as error:
        summary["status"] = "INCOMPLETE"
        summary["error"] = f"{type(error).__name__}: {error}"
        return 1
    finally:
        try:
            if (
                serial_port.is_open and "link" in locals()
                and "next_command_sequence" in locals()
            ):
                final_timestamp = int(time.perf_counter() * 1000) & 0xFFFFFFFF
                final_sequence = next_command_sequence()
                packet = encode_command(final_sequence, final_timestamp, CMD_DISARM)
                if serial_port.write(packet) != len(packet):
                    summary["final_safety_action"] = "partial DISARM write"
                else:
                    summary["final_safety_action"] = "DISARM transmitted"
        except Exception as error:
            summary["final_safety_action"] = f"DISARM transmit error: {error}"
        serial_port.close()
        if log_file is not None:
            log_file.flush()
            log_file.close()
        if waiter is not None:
            waiter.close()
        summary_path.parent.mkdir(parents=True, exist_ok=True)
        summary_path.write_text(
            json.dumps(summary, indent=2, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        print(f"{summary.get('status')}: {summary_path}")
        if summary.get("csv_log"):
            print(f"Correlated log: {summary['csv_log']}")


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Run numerical, physical-actuator-disabled MCXA153 HIL acceptance."
    )
    parser.add_argument("--port", default="COM5")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument(
        "--log", type=Path, default=Path("frdm_mcxa153_uav_hil_acceptance.csv")
    )
    parser.add_argument(
        "--summary", type=Path,
        default=Path("frdm_mcxa153_uav_hil_acceptance_summary.json")
    )
    args = parser.parse_args()
    try:
        result = run_acceptance(args.port, args.baud, args.log, args.summary)
    except (OSError, ValueError, RuntimeError) as error:
        print(f"ACCEPTANCE ERROR: {error}", file=sys.stderr)
        result = 1
    raise SystemExit(result)


if __name__ == "__main__":
    main()
