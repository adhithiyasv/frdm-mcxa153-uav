from __future__ import annotations

import csv
import json
import math
from pathlib import Path
from typing import Any, TextIO

from .vehicle import VehicleState, VirtualQuadcopter

REPLAY_FORMAT = "FRDM-MCXA153 UAV-motor-command-replay"
REPLAY_VERSION = 1
REPLAY_MODEL = "VirtualQuadcopter-default-v1"


def write_replay_header(
    stream: TextIO, fixed_timestep_s: float, sensor_sample_rate_hz: float = 200.0,
) -> None:
    if not math.isfinite(fixed_timestep_s) or not 0 < fixed_timestep_s <= 0.01:
        raise ValueError("replay timestep must be finite and in (0, 0.01]")
    if not math.isfinite(sensor_sample_rate_hz) or sensor_sample_rate_hz <= 0:
        raise ValueError("replay sensor rate must be finite and positive")
    stream.write(json.dumps({
        "type": "header",
        "format": REPLAY_FORMAT,
        "version": REPLAY_VERSION,
        "model": REPLAY_MODEL,
        "fixed_timestep_s": fixed_timestep_s,
        "sensor_sample_rate_hz": sensor_sample_rate_hz,
    }, separators=(",", ":")) + "\n")
    stream.flush()


def encode_replay_step(
    index: int,
    timestamp_s: float,
    armed: bool,
    motor_commands: tuple[int, int, int, int] | None,
) -> str:
    if (
        isinstance(index, bool)
        or not isinstance(index, int)
        or index < 0
        or isinstance(timestamp_s, bool)
        or not isinstance(timestamp_s, (int, float))
        or not math.isfinite(timestamp_s)
        or timestamp_s <= 0
    ):
        raise ValueError(
            "replay step index must be a nonnegative integer and timestamp positive"
        )
    if not isinstance(armed, bool):
        raise ValueError("replay armed state must be boolean")
    if motor_commands is not None and (
        len(motor_commands) != 4
        or any(
            isinstance(value, bool) or not isinstance(value, int) or not 0 <= value <= 1000
            for value in motor_commands
        )
    ):
        raise ValueError("replay motor commands must contain four integers in [0, 1000]")
    return json.dumps({
        "type": "step",
        "index": index,
        "timestamp_s": timestamp_s,
        "armed": armed,
        "motor_commands": motor_commands,
    }, separators=(",", ":")) + "\n"


def replay_file(recording_path: Path, output_path: Path) -> tuple[int, VehicleState]:
    if recording_path.resolve() == output_path.resolve():
        raise ValueError("replay input and output paths must be different")
    with recording_path.open("r", encoding="utf-8") as source:
        header_line = source.readline()
        try:
            header = json.loads(header_line)
        except json.JSONDecodeError as error:
            raise ValueError("replay recording has an invalid header") from error
        if not isinstance(header, dict) or (
            header.get("type") != "header"
            or header.get("format") != REPLAY_FORMAT
            or header.get("version") != REPLAY_VERSION
            or header.get("model") != REPLAY_MODEL
        ):
            raise ValueError("replay recording format, version, or model is unsupported")
        timestep_s = header.get("fixed_timestep_s")
        if (
            isinstance(timestep_s, bool)
            or not isinstance(timestep_s, (int, float))
            or not math.isfinite(timestep_s)
            or not 0 < timestep_s <= 0.01
        ):
            raise ValueError("replay recording has an invalid fixed timestep")
        sensor_rate_hz = header.get("sensor_sample_rate_hz", 200.0)
        if (
            isinstance(sensor_rate_hz, bool)
            or not isinstance(sensor_rate_hz, (int, float))
            or not math.isfinite(sensor_rate_hz)
            or sensor_rate_hz <= 0
        ):
            raise ValueError("replay recording has an invalid sensor rate")

        vehicle = VirtualQuadcopter(
            fixed_timestep_s=float(timestep_s),
            sensor_sample_rate_hz=float(sensor_rate_hz),
        )
        output_path.parent.mkdir(parents=True, exist_ok=True)
        count = 0
        with output_path.open("w", newline="", encoding="utf-8") as output:
            writer = csv.writer(output)
            writer.writerow((
                "step", "timestamp_s", "armed", "motor_commands",
                "true_n_m", "true_e_m", "true_d_m", "true_altitude_m",
                "true_vn_m_s", "true_ve_m_s", "true_vd_m_s",
                "true_roll_deg", "true_pitch_deg", "true_yaw_deg",
                "barometer_pressure_pa", "barometer_altitude_m",
            ))
            for line_number, line in enumerate(source, start=2):
                if not line.strip():
                    continue
                try:
                    entry = json.loads(line)
                except json.JSONDecodeError as error:
                    raise ValueError(
                        f"replay step on line {line_number} is invalid JSON"
                    ) from error
                frame = _validate_step(entry, count, timestep_s, line_number)
                if frame["armed"] and not vehicle.armed:
                    if not vehicle.arm():
                        raise RuntimeError(
                            f"virtual ESCs rejected ARM state on replay line {line_number}"
                        )
                elif not frame["armed"] and vehicle.armed:
                    vehicle.disarm()
                commands = frame["motor_commands"]
                if commands is not None and not frame["armed"]:
                    raise ValueError(
                        f"disarmed replay step contains motor commands on line {line_number}"
                    )
                state = vehicle.step(commands)
                truth = state.to_dict()["ground_truth"]
                writer.writerow((
                    count, state.timestamp_s, int(frame["armed"]),
                    "" if commands is None else ",".join(map(str, commands)),
                    *truth["position_ned_m"], truth["altitude_m"],
                    *truth["velocity_ned_m_s"], *truth["attitude_deg"],
                    state.sensors.barometric_pressure_pa,
                    state.sensors.barometric_altitude_m,
                ))
                count += 1

    if count == 0:
        raise ValueError("replay recording contains no simulation steps")
    return count, state


def _validate_step(
    entry: Any, expected_index: int, timestep_s: float, line_number: int,
) -> dict[str, Any]:
    if not isinstance(entry, dict) or entry.get("type") != "step":
        raise ValueError(f"replay step on line {line_number} has an invalid shape")
    index = entry.get("index")
    timestamp_s = entry.get("timestamp_s")
    armed = entry.get("armed")
    commands = entry.get("motor_commands")
    if (
        isinstance(index, bool)
        or not isinstance(index, int)
        or index != expected_index
    ):
        raise ValueError(
            f"replay step index on line {line_number} is not sequential"
        )
    expected_time = (expected_index + 1) * timestep_s
    if (
        isinstance(timestamp_s, bool)
        or not isinstance(timestamp_s, (int, float))
        or not math.isfinite(timestamp_s)
        or not math.isclose(
            timestamp_s, expected_time, rel_tol=0.0,
            abs_tol=max(1e-8, expected_time * 1e-9),
        )
    ):
        raise ValueError(
            f"replay timestamp on line {line_number} is not fixed-step monotonic time"
        )
    if not isinstance(armed, bool):
        raise ValueError(f"replay armed state on line {line_number} is invalid")
    if commands is not None and (
        not isinstance(commands, list)
        or len(commands) != 4
        or any(
            isinstance(value, bool)
            or not isinstance(value, int)
            or not 0 <= value <= 1000
            for value in commands
        )
    ):
        raise ValueError(f"replay motor commands on line {line_number} are invalid")
    return {
        "armed": armed,
        "motor_commands": None if commands is None else tuple(commands),
    }
