import json
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest.mock import patch

from hil_protocol import (
    CMD_ARM,
    MOTOR_BASE_FORMAT,
    MOTOR_TELEMETRY,
    Frame,
    MockMcuSerial,
    MotorTelemetry,
    PilotSetpoint,
    VirtualImuMeasurement,
    decode_motor,
    encode,
    encode_command,
    encode_pilot,
    encode_sync,
    encode_virtual_imu,
)
from run_hil_acceptance import (
    McuClockMapper,
    SerialHIL,
    distribution,
    pilot_timeout_failsafe_passed,
    run_control_ticks,
    run_acceptance,
    truncated_frame_recovery_passed,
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

    def test_unavailable_port_does_not_overwrite_existing_output(self):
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
            summary_path.write_text("canonical", encoding="utf-8")
            with patch.dict(sys.modules, {
                "serial": serial_module,
                "serial.tools": tools_module,
                "serial.tools.list_ports": ports_module,
            }):
                with self.assertRaisesRegex(FileExistsError, "acceptance output exists"):
                    run_acceptance(
                        "COM_UNAVAILABLE",
                        115200,
                        Path(directory) / "capture.csv",
                        summary_path,
                    )

            self.assertEqual(summary_path.read_text(encoding="utf-8"), "canonical")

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

    def test_serial_hil_coalesces_back_to_back_control_frames(self):
        class RecordingSerial:
            def __init__(self):
                self.writes = []

            def write(self, packet):
                self.writes.append(packet)
                return len(packet)

        pilot_frame = encode_pilot(
            7, 123, PilotSetpoint(0.0, 0.0, 0.0, 0.0),
        )
        sensor_frame = encode_virtual_imu(
            7, 123,
            VirtualImuMeasurement(
                (0.0, 0.0, -9.80665), (0.0, 0.0, 0.0), 101325.0,
            ),
        )
        port = RecordingSerial()

        SerialHIL(port).send_frames((pilot_frame, sensor_frame))

        self.assertEqual(port.writes, [pilot_frame + sensor_frame])

    def test_control_ticks_forward_disturbance_torque(self):
        disturbances = []

        def control_tick(_stage, _setpoint, disturbance=(0.0, 0.0, 0.0)):
            disturbances.append(disturbance)
            return MotorTelemetry(
                commands=(0, 0, 0, 0),
                armed=True,
                calibrated=True,
                attitude_deg=(0.0, 0.0, 0.0),
                angular_rate_rad_s=(0.0, 0.0, 0.0),
            )

        torque = (0.002, -0.001, 0.0005)
        run_control_ticks(
            control_tick,
            "simulated_disturbance",
            PilotSetpoint(0.0, 0.0, 0.0, 0.0, True, 0.3),
            3,
            torque,
        )

        self.assertEqual(disturbances, [torque, torque, torque])

    def test_truncated_frame_recovery_requires_zero_motor_commands(self):
        zero = MotorTelemetry(
            commands=(0, 0, 0, 0),
            armed=False,
            calibrated=True,
            attitude_deg=(0.0, 0.0, 0.0),
            angular_rate_rad_s=(0.0, 0.0, 0.0),
        )
        nonzero = MotorTelemetry(
            commands=(1, 0, 0, 0),
            armed=False,
            calibrated=True,
            attitude_deg=(0.0, 0.0, 0.0),
            angular_rate_rad_s=(0.0, 0.0, 0.0),
        )

        self.assertTrue(truncated_frame_recovery_passed(zero))
        self.assertFalse(truncated_frame_recovery_passed(nonzero))

    def test_rejected_high_throttle_arm_is_confirmed_by_imu_telemetry(self):
        mcu = MockMcuSerial()
        link = SerialHIL(mcu)
        link.send(encode_pilot(
            6, 122, PilotSetpoint(0.0, 0.0, 0.0, 0.0),
        ))
        frame, _, _ = link.exchange(
            encode_virtual_imu(
                6, 123,
                VirtualImuMeasurement(
                    (0.0, 0.0, -9.80665), (0.0, 0.0, 0.0), 101325.0,
                ),
            ),
            6,
            123,
        )
        self.assertFalse(decode_motor(frame).armed)
        self.assertTrue(decode_motor(frame).sensor_valid)

        link.send(encode_pilot(
            7, 124, PilotSetpoint(0.0, 0.0, 0.0, 0.60),
        ))
        link.send(encode_command(1, 125, CMD_ARM))
        self.assertEqual(len(mcu.responses), 1)

        probe_sequence = 12
        probe_timestamp = 234
        frame, _, _ = link.exchange(
            encode_virtual_imu(
                probe_sequence,
                probe_timestamp,
                VirtualImuMeasurement(
                    (0.0, 0.0, -9.80665), (0.0, 0.0, 0.0), 101325.0,
                ),
            ),
            probe_sequence,
            probe_timestamp,
        )
        telemetry = decode_motor(frame)

        self.assertFalse(telemetry.armed)
        self.assertEqual(telemetry.commands, (0, 0, 0, 0))
        self.assertEqual(len(mcu.responses), 2)

    def test_sync_clears_mock_arm_freshness_until_new_sensor_and_pilot(self):
        mcu = MockMcuSerial()
        link = SerialHIL(mcu)

        frame, _, _ = link.exchange(encode_sync(0, 200), 0, 200)
        self.assertFalse(decode_motor(frame).armed)
        link.send(encode_command(1, 201, CMD_ARM))
        self.assertEqual(len(mcu.responses), 1)

        for sample in range(10, 20):
            frame, _, _ = link.exchange(
                encode_virtual_imu(
                    sample, 192 + sample,
                    VirtualImuMeasurement(
                        (0.0, 0.0, -9.80665), (0.0, 0.0, 0.0), 101325.0,
                    ),
                ),
                sample,
                192 + sample,
            )
        self.assertFalse(decode_motor(frame).armed)
        link.send(encode_command(2, 212, CMD_ARM))
        self.assertEqual(len(mcu.responses), 11)

        link.send(encode_pilot(
            1, 213, PilotSetpoint(0.0, 0.0, 0.0, 0.05),
        ))
        frame, _, _ = link.exchange(encode_command(3, 214, CMD_ARM), 3, 214)

        self.assertTrue(decode_motor(frame).armed)
        self.assertEqual(decode_motor(frame).commands, (50, 50, 50, 50))

    def test_sync_zeroes_preexisting_nonzero_motor_commands(self):
        mcu = MockMcuSerial()
        link = SerialHIL(mcu)
        link.send(encode_pilot(
            1, 204, PilotSetpoint(0.0, 0.0, 0.0, 0.05),
        ))
        for sample in range(10, 20):
            frame, _, _ = link.exchange(
                encode_virtual_imu(
                    sample,
                    195 + sample,
                    VirtualImuMeasurement(
                        (0.0, 0.0, -9.80665), (0.0, 0.0, 0.0), 101325.0,
                    ),
                ),
                sample,
                195 + sample,
            )
        self.assertFalse(decode_motor(frame).armed)
        frame, _, _ = link.exchange(encode_command(3, 215, CMD_ARM), 3, 215)
        armed = decode_motor(frame)
        self.assertTrue(armed.armed)
        self.assertTrue(any(command > 0 for command in armed.commands))

        frame, _, _ = link.exchange(encode_sync(4, 216), 4, 216)
        synced = decode_motor(frame)
        self.assertFalse(synced.armed)
        self.assertEqual(synced.commands, (0, 0, 0, 0))


if __name__ == "__main__":
    unittest.main()
