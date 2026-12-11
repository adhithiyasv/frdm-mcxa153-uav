#!/usr/bin/env python3
"""Probe the binary HIL UART link without the browser/controller pipeline."""

from __future__ import annotations

import argparse
from pathlib import Path
import queue
import sys
import threading
import time
from collections import Counter
from dataclasses import dataclass
import statistics

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from hil_protocol import (  # noqa: E402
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
from windows_timing import HighResolutionWait, high_resolution_time

SENSOR_PERIOD_S = 0.010
PILOT_PERIOD_S = 0.020
ARMED_ROLL_FRACTION = 0.2
ARMED_ROLL_DEG = ARMED_ROLL_FRACTION * 25.0
ARMED_THROTTLE = 0.35
ACTIVE_DURATION_S = 1.0
STATIONARY_IMU = VirtualImuMeasurement(
    (0.0, 0.0, -9.80665),
    (0.0, 0.0, 0.0),
    101325.0,
)


@dataclass(frozen=True)
class ReceivedTelemetry:
    received_at: float
    frame: Frame
    telemetry: MotorTelemetry


def _read_loop(port, stop: threading.Event, received: queue.Queue, errors: dict) -> None:
    decoder = FrameDecoder()
    try:
        while not stop.is_set():
            data = port.read(1)
            if not data:
                continue
            for frame in decoder.feed(data):
                if frame.packet_type != MOTOR_TELEMETRY:
                    continue
                try:
                    telemetry = decode_motor(frame)
                except ValueError as error:
                    errors["telemetry_decode"] += 1
                    print(f"Invalid motor telemetry: {error}", file=sys.stderr)
                    continue
                received.put(ReceivedTelemetry(high_resolution_time(), frame, telemetry))
    except Exception as error:
        if not stop.is_set():
            errors["reader"] = error
    finally:
        errors["crc"] = decoder.crc_errors
        errors["invalid"] = decoder.invalid_frames


def _write(port, packet: bytes, kind: int, counts: Counter) -> None:
    written = port.write(packet)
    if written != len(packet):
        raise OSError(f"partial UART write: {written}/{len(packet)} bytes")
    counts[kind] += 1


def _print_snapshot(label: str, item: ReceivedTelemetry | None) -> None:
    if item is None:
        print(f"{label}: no valid MCU telemetry")
        return
    telemetry = item.telemetry
    print(
        f"{label}: calibrated={telemetry.calibrated} armed={telemetry.armed} "
        f"sensor_valid={telemetry.sensor_valid} "
        f"failsafe_latched={telemetry.failsafe_latched} "
        f"failsafe_reason={telemetry.failsafe_reason} "
        f"M1-M4={telemetry.commands} seq={item.frame.sequence} "
        f"timestamp_ms={item.frame.timestamp_ms}"
    )


def probe(port_name: str, baud: int, duration_s: float) -> None:
    try:
        import serial
    except ImportError as error:
        raise RuntimeError(
            "pyserial is required; install it with: python -m pip install -r requirements.txt"
        ) from error

    stop = threading.Event()
    received: queue.Queue[ReceivedTelemetry] = queue.Queue()
    errors: dict[str, int | Exception] = {
        "crc": 0,
        "invalid": 0,
        "telemetry_decode": 0,
    }
    tx_counts: Counter = Counter()
    sensor_requests: set[tuple[int, int]] = set()
    sensor_responses: set[tuple[int, int]] = set()
    rx_times: list[float] = []
    latest: ReceivedTelemetry | None = None
    snapshots: dict[str, ReceivedTelemetry] = {}
    sensor_sequence = 0
    pilot_sequence = 0
    command_sequence = 0
    phase = "calibrating"
    arm_sent = False
    active_started: float | None = None
    active_ended = False
    next_sensor = 0.0
    next_pilot = 0.0
    started = high_resolution_time()
    deadline = started + duration_s
    missed_sensor_slots = 0
    missed_pilot_slots = 0
    loop_durations_ms: list[float] = []

    port = serial.Serial(
        port=None,
        baudrate=baud,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=0.01,
        write_timeout=0.1,
        xonxoff=False,
        rtscts=False,
        dsrdtr=False,
    )
    port.dtr = False
    port.rts = False
    port.port = port_name
    reader = threading.Thread(
        target=_read_loop,
        args=(port, stop, received, errors),
        name="live-hil-probe-reader",
        daemon=True,
    )
    disarm_packet = None
    loop_waiter = HighResolutionWait()
    try:
        port.open()
        reader.start()
        print(
            f"Probe on {port_name} at {baud} baud for {duration_s:.1f}s; "
            "HIL firmware reports numerical motor outputs only (no PWM/ESC drive)."
        )
        _write(port, encode_sync(command_sequence, 0), 1, tx_counts)
        command_sequence = (command_sequence + 1) & 0xFFFF

        while high_resolution_time() < deadline:
            loop_started = time.perf_counter()
            now = high_resolution_time()
            elapsed = now - started

            while True:
                try:
                    item = received.get_nowait()
                except queue.Empty:
                    break
                latest = item
                rx_times.append(item.received_at)
                key = (item.frame.sequence, item.frame.timestamp_ms)
                if key in sensor_requests:
                    sensor_responses.add(key)
                telemetry = item.telemetry
                if telemetry.calibrated:
                    snapshots["calibrated"] = item
                    if not arm_sent:
                        phase = "arming"
                        arm_sent = True
                        _write(
                            port,
                            encode_pilot(
                                pilot_sequence,
                                int(elapsed * 1000) & 0xFFFFFFFF,
                                PilotSetpoint(0.0, 0.0, 0.0, 0.0),
                            ),
                            2,
                            tx_counts,
                        )
                        pilot_sequence = (pilot_sequence + 1) & 0xFFFF
                        _write(
                            port,
                            encode_command(
                                command_sequence,
                                int(elapsed * 1000) & 0xFFFFFFFF,
                                CMD_ARM,
                            ),
                            4,
                            tx_counts,
                        )
                        command_sequence = (command_sequence + 1) & 0xFFFF
                if phase == "arming" and telemetry.armed:
                    phase = "zero_throttle_armed"
                    active_started = now + 0.10
                    snapshots[phase] = item
                elif phase == "zero_throttle_armed":
                    snapshots[phase] = item
                elif phase == "throttle_roll":
                    snapshots[phase] = item
                elif phase == "disarmed":
                    snapshots[phase] = item

            if "reader" in errors:
                raise RuntimeError(f"serial reader failed: {errors['reader']}")

            now = high_resolution_time()
            elapsed = now - started
            if active_started is not None and phase == "zero_throttle_armed" and now >= active_started:
                phase = "throttle_roll"
                active_started = now
                print(
                    "Active telemetry test: throttle=0.35, normalized roll=+0.2 "
                    f"(protocol roll_deg=+{ARMED_ROLL_DEG:.1f}) for 1.0s."
                )
            elif (
                phase == "throttle_roll"
                and active_started is not None
                and now - active_started >= ACTIVE_DURATION_S
                and not active_ended
            ):
                disarm_packet = encode_command(
                    command_sequence,
                    int(elapsed * 1000) & 0xFFFFFFFF,
                    CMD_DISARM,
                )
                _write(port, disarm_packet, 4, tx_counts)
                command_sequence = (command_sequence + 1) & 0xFFFF
                phase = "disarmed"
                active_ended = True

            if now - started >= next_sensor:
                timestamp_ms = int(elapsed * 1000) & 0xFFFFFFFF
                packet = encode_virtual_imu(
                    sensor_sequence,
                    timestamp_ms,
                    STATIONARY_IMU,
                )
                _write(port, packet, 3, tx_counts)
                sensor_requests.add((sensor_sequence, timestamp_ms))
                sensor_sequence = (sensor_sequence + 1) & 0xFFFF
                next_sensor += SENSOR_PERIOD_S
                while next_sensor <= elapsed:
                    next_sensor += SENSOR_PERIOD_S
                    missed_sensor_slots += 1

            if now - started >= next_pilot:
                if phase == "throttle_roll":
                    pilot_setpoint = PilotSetpoint(
                        ARMED_ROLL_DEG, 0.0, 0.0, ARMED_THROTTLE
                    )
                else:
                    pilot_setpoint = PilotSetpoint(0.0, 0.0, 0.0, 0.0)
                _write(
                    port,
                    encode_pilot(
                        pilot_sequence,
                        int(elapsed * 1000) & 0xFFFFFFFF,
                        pilot_setpoint,
                    ),
                    2,
                    tx_counts,
                )
                pilot_sequence = (pilot_sequence + 1) & 0xFFFF
                next_pilot += PILOT_PERIOD_S
                while next_pilot <= elapsed:
                    next_pilot += PILOT_PERIOD_S
                    missed_pilot_slots += 1

            loop_waiter.wait(stop, 0.001)
            loop_durations_ms.append((time.perf_counter() - loop_started) * 1000.0)
    finally:
        try:
            if port.is_open:
                elapsed = high_resolution_time() - started
                disarm_packet = encode_command(
                    command_sequence,
                    int(elapsed * 1000) & 0xFFFFFFFF,
                    CMD_DISARM,
                )
                _write(port, disarm_packet, 4, tx_counts)
                phase = "disarmed"
        finally:
            stop.set()
            if reader.is_alive():
                reader.join(timeout=0.5)
            if port.is_open:
                port.close()
            loop_waiter.close()

    while True:
        try:
            item = received.get_nowait()
        except queue.Empty:
            break
        latest = item
        rx_times.append(item.received_at)
        key = (item.frame.sequence, item.frame.timestamp_ms)
        if key in sensor_requests:
            sensor_responses.add(key)
        snapshots["disarmed"] = item

    if latest is not None and not latest.telemetry.armed:
        snapshots["disarmed"] = latest

    elapsed_s = high_resolution_time() - started
    tx_total = sum(tx_counts.values())
    tx_hz = tx_total / elapsed_s if elapsed_s > 0 else 0.0
    sensor_hz = tx_counts[3] / elapsed_s if elapsed_s > 0 else 0.0
    pilot_hz = tx_counts[2] / elapsed_s if elapsed_s > 0 else 0.0
    rx_hz = len(rx_times) / elapsed_s if elapsed_s > 0 else 0.0
    gaps_ms = [
        (right - left) * 1000.0
        for left, right in zip(rx_times, rx_times[1:])
    ]

    print(
        f"TX total={tx_total} ({tx_hz:.1f} Hz), "
        f"VIRTUAL_IMU={tx_counts[3]} ({sensor_hz:.1f} Hz), "
        f"PILOT={tx_counts[2]} ({pilot_hz:.1f} Hz); "
        f"RX telemetry={len(rx_times)} ({rx_hz:.1f} Hz), "
        f"max_rx_gap_ms={max(gaps_ms, default=0.0):.1f}"
    )
    print(
        f"CRC errors={errors['crc']}, invalid frames={errors['invalid']}, "
        f"telemetry decode errors={errors['telemetry_decode']}, "
        f"unanswered sensor frames={len(sensor_requests - sensor_responses)}, "
        f"missed scheduler slots: sensor={missed_sensor_slots}, pilot={missed_pilot_slots}"
    )
    print(
        "Main-loop duration: "
        f"median={statistics.median(loop_durations_ms):.2f} ms, "
        f"max={max(loop_durations_ms, default=0.0):.2f} ms"
    )
    for label in ("calibrated", "zero_throttle_armed", "throttle_roll", "disarmed"):
        _print_snapshot(label, snapshots.get(label))
    if latest is not None:
        _print_snapshot("last", latest)

def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM5")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--duration-s", type=float, default=5.0)
    args = parser.parse_args()
    if args.duration_s <= 0:
        parser.error("--duration-s must be positive")
    try:
        probe(args.port, args.baud, args.duration_s)
    except (OSError, RuntimeError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
