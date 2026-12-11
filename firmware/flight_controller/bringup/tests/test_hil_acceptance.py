import json
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest.mock import patch

from hil_protocol import (
    MOTOR_BASE_FORMAT,
    MOTOR_TELEMETRY,
    Frame,
    MotorTelemetry,
    encode,
)
from run_hil_acceptance import (
    McuClockMapper,
    SerialHIL,
    distribution,
    pilot_timeout_failsafe_passed,
    run_acceptance,
)


class HILAcceptanceHelperTests(unittest.TestCase):
    def test_unavailable_port_summary_uses_project_schema(self):
        serial_module = types.ModuleType("serial")
        serial_module.__path__ = []
        tools_module = types.ModuleType("serial.tools")
        tools_module.__path__ = []
        ports_module = types.ModuleType("serial.tools.list_ports")
        ports_module.comports = lambda: []
        tools_module.list_ports = ports_module
        serial_module.tools = tools_module

        with tempfile.TemporaryDirectory() as directory:
            summary_path = Path(directory) / "summary.json"
            with patch.dict(sys.modules, {
                "serial": serial_module,
                "serial.tools": tools_module,
                "serial.tools.list_ports": ports_module,
            }):
                result = run_acceptance(
                    "COM_UNAVAILABLE", 115200, Path(directory) / "capture.csv",
                    summary_path,
                )

            summary = json.loads(summary_path.read_text(encoding="utf-8"))

        self.assertEqual(result, 2)
        self.assertEqual(summary["status"], "NOT_RUN")
        self.assertEqual(summary["schema"], "frdm-mcxa153-uav-hil-acceptance-v1")

    def test_distribution_uses_nearest_rank_p99(self):
        self.assertEqual(
            distribution([1.0, 2.0, 3.0, 4.0, 5.0]),
            {"count": 5, "min": 1.0, "mean": 3.0, "max": 5.0, "p99": 5.0},
        )
        self.assertEqual(distribution([])["count"], 0)

    def test_mcu_clock_offset_maps_receive_cycles_and_exposes_uncertainty(self):
        mapper = McuClockMapper()
        sync_response = MotorTelemetry(
            commands=(0, 0, 0, 0), armed=False, calibrated=False,
            attitude_deg=(0.0, 0.0, 0.0), angular_rate_rad_s=(0.0, 0.0, 0.0),
            mcu_receive_cycles=100_000, mcu_clock_hz=1_000_000,
        )
        mapper.observe_sync(sync_response, 1.0, 1.004)
        next_response = MotorTelemetry(
            commands=(0, 0, 0, 0), armed=False, calibrated=False,
            attitude_deg=(0.0, 0.0, 0.0), angular_rate_rad_s=(0.0, 0.0, 0.0),
            mcu_receive_cycles=110_000, mcu_clock_hz=1_000_000,
        )
        self.assertAlmostEqual(mapper.host_receive_time_s(next_response), 1.012)
        self.assertAlmostEqual(mapper.uncertainty_ms, 2.0)

    def test_mcu_clock_mapper_estimates_rate_drift_from_exchange_midpoints(self):
        mapper = McuClockMapper()
        nominal_hz = 1_000_000
        actual_hz = 1_005_000

        def telemetry(cycles):
            return MotorTelemetry(
                commands=(0, 0, 0, 0), armed=False, calibrated=False,
                attitude_deg=(0.0, 0.0, 0.0),
                angular_rate_rad_s=(0.0, 0.0, 0.0),
                mcu_receive_cycles=cycles, mcu_clock_hz=nominal_hz,
            )

        midpoint = 5.005
        mapper.observe_sync(telemetry(1_000_000), midpoint - 0.005, midpoint + 0.005)
        mapped = midpoint
        for sample in range(1, 51):
            midpoint = 5.005 + sample * 0.1
            cycles = 1_000_000 + round(sample * 0.1 * actual_hz)
            mapped = mapper.observe_exchange(
                telemetry(cycles), midpoint - 0.005, midpoint + 0.005
            )

        self.assertAlmostEqual(mapper.estimated_clock_hz, actual_hz, delta=1.0)
        self.assertAlmostEqual(mapped, midpoint, delta=0.001)

    def test_timeout_failsafe_requires_armed_entry_and_new_sensor_stale_failsafe(self):
        def telemetry(armed, failsafe_count, reason, commands):
            return MotorTelemetry(
                commands=commands, armed=armed, calibrated=True,
                attitude_deg=(0.0, 0.0, 0.0),
                angular_rate_rad_s=(0.0, 0.0, 0.0),
                failsafe_count=failsafe_count, failsafe_reason=reason,
            )

        prior_disarm = telemetry(False, 1, "INVALID_INPUT", (0, 0, 0, 0))
        false_pass_exit = telemetry(False, 1, "INVALID_INPUT", (0, 0, 0, 0))
        self.assertFalse(
            pilot_timeout_failsafe_passed(prior_disarm, false_pass_exit)
        )

        armed_entry = telemetry(True, 0, "OK", (100, 100, 100, 100))
        timeout_exit = telemetry(False, 1, "SENSOR_STALE", (0, 0, 0, 0))
        self.assertTrue(pilot_timeout_failsafe_passed(armed_entry, timeout_exit))
        self.assertFalse(
            pilot_timeout_failsafe_passed(armed_entry, false_pass_exit)
        )

    def test_serial_hil_reads_only_buffered_response_bytes(self):
        frame_bytes = encode(Frame(
            MOTOR_TELEMETRY, 7, 123,
            MOTOR_BASE_FORMAT.pack(*([0] * 11)),
        ))

        class BufferedSerial:
            def __init__(self, data):
                self.data = bytearray(data)
                self.read_sizes = []

            @property
            def in_waiting(self):
                return len(self.data)

            def read(self, size):
                self.read_sizes.append(size)
                result = bytes(self.data[:size])
                del self.data[:size]
                return result

        port = BufferedSerial(frame_bytes)
        frame, _, _ = SerialHIL(port).receive(7, 123)

        self.assertEqual(frame.sequence, 7)
        self.assertEqual(port.read_sizes, [len(frame_bytes)])

    def test_serial_hil_waits_for_split_telemetry_frame(self):
        frame_bytes = encode(Frame(
            MOTOR_TELEMETRY, 7, 123,
            MOTOR_BASE_FORMAT.pack(*([0] * 11)),
        ))

        class SplitBufferedSerial:
            def __init__(self, chunks):
                self.chunks = list(chunks)
                self.data = bytearray(self.chunks.pop(0))
                self.read_sizes = []

            @property
            def in_waiting(self):
                return len(self.data)

            def read(self, size):
                self.read_sizes.append(size)
                if not self.data and self.chunks:
                    next_chunk = self.chunks.pop(0)
                    if size == 1:
                        self.data.extend(next_chunk[1:])
                        return next_chunk[:1]
                    self.data.extend(next_chunk)
                result = bytes(self.data[:size])
                del self.data[:size]
                return result

        split_at = 8
        port = SplitBufferedSerial((frame_bytes[:split_at], frame_bytes[split_at:]))
        frame, _, _ = SerialHIL(port).receive(7, 123)

        self.assertEqual(frame.sequence, 7)
        self.assertEqual(frame.timestamp_ms, 123)
        self.assertEqual(
            port.read_sizes,
            [split_at, 1, len(frame_bytes) - split_at - 1],
        )


if __name__ == "__main__":
    unittest.main()
