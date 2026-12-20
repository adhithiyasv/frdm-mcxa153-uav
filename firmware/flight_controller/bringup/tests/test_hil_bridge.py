import contextlib
import csv
import io
import queue
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

from hil_bridge import (
    HIL_LOG_HEADER,
    HILTimingMonitor,
    MockMcuSerial,
    ReconnectingSerial,
    _ShutdownDisarmContext,
    WebControllerFailsafe,
    _mcu_stale_reason,
    _parse_cli_throttle,
    _sensor_tx_allowed,
    _unexpected_mcu_disarm,
    _web_arm_gate_reason,
    _web_estop_reset_gate_reason,
    _log_writer_loop,
    _queue_serial_write,
    run_hil,
    _serial_read_loop,
    _serial_write_loop,
    main,
)
from hil_protocol import (
    CMD_ARM,
    CMD_DISARM,
    FrameDecoder,
    MotorTelemetry,
    PilotSetpoint,
    VirtualImuMeasurement,
    decode,
    decode_motor,
    encode_command,
    encode_pilot,
    encode_sync,
    encode_virtual_imu,
    PILOT_SETPOINT,
    VIRTUAL_IMU,
)
from simulation.vehicle import VirtualQuadcopter


class _FakeSerial:
    def __init__(self, chunks=()):
        self.chunks = list(chunks)
        self.read_sizes = []
        self._remaining = b""
        self.writes = []

    def read(self, size):
        self.read_sizes.append(size)
        if self._remaining:
            data, self._remaining = self._remaining[:size], self._remaining[size:]
            return data
        if self.chunks:
            chunk = self.chunks.pop(0)
            data, self._remaining = chunk[:size], chunk[size:]
            return data
        time.sleep(0.005)
        return b""

    def write(self, packet):
        self.writes.append(packet)
        return len(packet)


class HilBridgeTests(unittest.TestCase):
    def test_sensor_inflight_gate_bounds_frames_and_recovers_after_timeout(self):
        self.assertTrue(_sensor_tx_allowed(None, None, 1.0))
        self.assertFalse(_sensor_tx_allowed((7, 700), 1.0, 1.039))
        self.assertTrue(_sensor_tx_allowed((7, 700), 1.0, 1.040))
        self.assertFalse(_sensor_tx_allowed((7, 700), None, 1.040))

    def test_timing_monitor_reports_measured_rates_and_degradation(self):
        timing = HILTimingMonitor()
        timing.record_physics_step(0.0, 0.0005, 0.001)
        timing.record_physics_step(0.002, 0.0045, 0.0025)
        timing.record_uart_tx(0.001, sensor_frame=True)
        timing.record_uart_tx(0.011, sensor_frame=True)
        timing.record_uart_rx(0.002, 10)
        timing.record_uart_rx(0.012, 13)
        timing.record_round_trip(4.0, 0.008)
        timing.record_round_trip(8.0, 0.010)

        snapshot = timing.snapshot(0.012)
        self.assertAlmostEqual(snapshot["physics_hz"], 250.0, places=3)
        self.assertAlmostEqual(snapshot["sensor_tx_hz"], 100.0, places=3)
        self.assertAlmostEqual(snapshot["uart_tx_hz"], 100.0, places=3)
        self.assertAlmostEqual(snapshot["uart_rx_hz"], 100.0, places=3)
        self.assertEqual(snapshot["packet_loss_count"], 2)
        self.assertEqual(snapshot["physics_overruns"], 1)
        self.assertEqual(snapshot["deadline_misses"], 1)
        self.assertTrue(snapshot["degraded"])
        self.assertEqual(snapshot["round_trip_mean_ms"], 6.0)
        self.assertEqual(snapshot["round_trip_p95_ms"], 8.0)

    def test_timing_monitor_marks_rates_unavailable_until_measurable(self):
        timing = HILTimingMonitor()
        timing.record_physics_step(0.0, 0.0, 0.001)
        timing.record_sensor_tx(0.0)

        snapshot = timing.snapshot(0.0)

        self.assertIsNone(snapshot["physics_hz"])
        self.assertIsNone(snapshot["sensor_tx_hz"])
        self.assertIsNone(snapshot["uart_tx_hz"])
        self.assertIsNone(snapshot["uart_rx_hz"])

    def test_timing_monitor_reports_scheduler_loss_and_latency_distribution(self):
        timing = HILTimingMonitor()
        timing.record_physics_step(10.0, 10.0, 0.001)
        timing.record_physics_step(10.002, 10.0025, 0.003)
        timing.record_physics_step(10.003, 10.006, 0.001)
        for timestamp in (10.0, 10.01, 10.02):
            timing.record_sensor_tx(timestamp)
        for index, latency_ms in enumerate((2.0, 4.0, 8.0)):
            timing.record_round_trip(latency_ms, 10.02 + index / 1000)
        timing.record_scheduler_reset(3)

        snapshot = timing.snapshot(10.025)
        self.assertAlmostEqual(snapshot["physics_hz"], 333.333, places=2)
        self.assertAlmostEqual(snapshot["sensor_tx_hz"], 100.0, places=3)
        self.assertAlmostEqual(snapshot["physics_jitter_max_ms"], 1.5, places=3)
        self.assertEqual(snapshot["physics_overruns"], 1)
        self.assertEqual(snapshot["deadline_misses"], 1)
        self.assertEqual(snapshot["scheduler_resets"], 1)
        self.assertEqual(snapshot["scheduler_skipped_steps"], 3)
        self.assertAlmostEqual(snapshot["round_trip_mean_ms"], 14.0 / 3.0)
        self.assertEqual(snapshot["round_trip_p95_ms"], 8.0)
        self.assertTrue(snapshot["degraded"])

    def test_packet_loss_counts_gaps_per_echoed_request_stream(self):
        timing = HILTimingMonitor()
        timing.record_uart_rx(0.000, 10, "sensor")
        timing.record_uart_rx(0.001, 40, "pilot")
        timing.record_uart_rx(0.010, 11, "sensor")
        timing.record_uart_rx(0.011, 41, "pilot")
        timing.record_uart_rx(0.020, 13, "sensor")
        snapshot = timing.snapshot(0.020)
        self.assertEqual(snapshot["packet_loss_count"], 1)
        self.assertEqual(snapshot["packet_loss_total"], 1)

    def test_web_controller_input_expires_at_250_ms(self):
        state = WebControllerFailsafe()
        command = {"throttle": 0.4, "roll": 0.1}
        state.update(command, 10.0)
        self.assertIs(state.current(10.249), command)
        self.assertIsNone(state.current(10.250))
        self.assertEqual(state.age_ms(10.250), 250.0)
        state.clear()
        self.assertIsNone(state.current(10.1))

    def test_cli_throttle_rejects_nonfinite_and_out_of_range_values(self):
        self.assertEqual(_parse_cli_throttle("/throttle 0.25"), 0.25)
        for command in ("/throttle nan", "/throttle 2.0", "/throttle -0.1"):
            with self.subTest(command=command), self.assertRaises(ValueError):
                _parse_cli_throttle(command)

    def test_arm_gate_reports_owner_uart_calibration_and_throttle_blockers(self):
        telemetry = MotorTelemetry(
            commands=(0, 0, 0, 0), armed=False, calibrated=False,
            attitude_deg=(0.0, 0.0, 0.0), angular_rate_rad_s=(0.0, 0.0, 0.0),
        )

        self.assertEqual(_web_arm_gate_reason(
            pilot_owner=False, estop_latched=False, arm_blocked=False,
            throttle=0.0, telemetry=None, telemetry_age_s=None,
        ), "OBSERVER_ONLY")
        self.assertEqual(_web_arm_gate_reason(
            pilot_owner=True, estop_latched=False, arm_blocked=False,
            throttle=0.0, telemetry=None, telemetry_age_s=None,
        ), "NO_MCU_UART_RX")
        self.assertEqual(_web_arm_gate_reason(
            pilot_owner=True, estop_latched=False, arm_blocked=False,
            throttle=0.0, telemetry=telemetry, telemetry_age_s=0.01,
            uart_connected=False,
        ), "NO_MCU_UART_RX")
        self.assertEqual(_web_arm_gate_reason(
            pilot_owner=True, estop_latched=False, arm_blocked=False,
            throttle=0.06, telemetry=None, telemetry_age_s=None,
        ), "THROTTLE_ABOVE_5_PERCENT")
        self.assertEqual(_web_arm_gate_reason(
            pilot_owner=True, estop_latched=False, arm_blocked=False,
            throttle=0.0, telemetry=telemetry, telemetry_age_s=0.01,
        ), "MCU_NOT_CALIBRATED")
        self.assertEqual(_web_arm_gate_reason(
            pilot_owner=True, estop_latched=True, arm_blocked=False,
            throttle=0.0, telemetry=telemetry, telemetry_age_s=0.01,
        ), "ESTOP_LATCHED")
        latched = MotorTelemetry(
            commands=(0, 0, 0, 0), armed=False, calibrated=True,
            attitude_deg=(0.0, 0.0, 0.0), angular_rate_rad_s=(0.0, 0.0, 0.0),
            failsafe_latched=True,
        )
        self.assertEqual(_web_arm_gate_reason(
            pilot_owner=True, estop_latched=False, arm_blocked=False,
            throttle=0.0, telemetry=latched, telemetry_age_s=0.01,
            sensor_age_s=0.01, pilot_age_s=0.01,
        ), "ESTOP_LATCHED")
        calibrated = MotorTelemetry(
            commands=(0, 0, 0, 0), armed=False, calibrated=True,
            attitude_deg=(0.0, 0.0, 0.0), angular_rate_rad_s=(0.0, 0.0, 0.0),
        )
        self.assertEqual(_web_arm_gate_reason(
            pilot_owner=True, estop_latched=False, arm_blocked=False,
            throttle=0.0, telemetry=calibrated, telemetry_age_s=0.01,
            sensor_age_s=0.01, pilot_age_s=0.01,
        ), "READY_TO_ARM")
        sensor_invalid = MotorTelemetry(
            commands=(0, 0, 0, 0), armed=False, calibrated=True,
            attitude_deg=(0.0, 0.0, 0.0), angular_rate_rad_s=(0.0, 0.0, 0.0),
            sensor_valid=False,
        )
        self.assertEqual(_web_arm_gate_reason(
            pilot_owner=True, estop_latched=False, arm_blocked=False,
            throttle=0.0, telemetry=sensor_invalid, telemetry_age_s=0.01,
            sensor_age_s=0.01, pilot_age_s=0.01,
        ), "MCU_SENSOR_INVALID")
        self.assertEqual(_web_arm_gate_reason(
            pilot_owner=True, estop_latched=False, arm_blocked=False,
            throttle=0.0, telemetry=calibrated, telemetry_age_s=0.2,
            sensor_age_s=0.01, pilot_age_s=0.01,
        ), "READY_TO_ARM")
        self.assertEqual(_web_arm_gate_reason(
            pilot_owner=True, estop_latched=False, arm_blocked=False,
            throttle=0.0, telemetry=calibrated, telemetry_age_s=0.3,
            sensor_age_s=0.01, pilot_age_s=0.01, mcu_timeout_s=0.25,
        ), "MCU_UART_STALE")
        self.assertEqual(_web_arm_gate_reason(
            pilot_owner=True, estop_latched=False, arm_blocked=False,
            throttle=0.0, telemetry=calibrated, telemetry_age_s=0.01,
            sensor_age_s=0.01, pilot_age_s=0.01,
            mcu_arm_not_confirmed=True,
        ), "MCU_ARM_NOT_CONFIRMED")
        armed = MotorTelemetry(
            commands=(200, 200, 200, 200), armed=True, calibrated=True,
            attitude_deg=(0.0, 0.0, 0.0), angular_rate_rad_s=(0.0, 0.0, 0.0),
        )
        self.assertEqual(_web_arm_gate_reason(
            pilot_owner=True, estop_latched=False, arm_blocked=False,
            throttle=0.35, telemetry=armed, telemetry_age_s=0.01,
            sensor_age_s=0.01, pilot_age_s=0.01, arm_requested=True,
        ), "ARMED")
        self.assertEqual(_web_arm_gate_reason(
            pilot_owner=True, estop_latched=False, arm_blocked=False,
            throttle=0.0, telemetry=calibrated, telemetry_age_s=0.01,
            sensor_age_s=0.2, pilot_age_s=0.01,
        ), "VIRTUAL_IMU_STALE")

    def test_estop_reset_gate_requires_zero_throttle_disarmed_mcu_and_fresh_sensors(self):
        telemetry = MotorTelemetry(
            commands=(0, 0, 0, 0), armed=False, calibrated=True,
            attitude_deg=(0.0, 0.0, 0.0), angular_rate_rad_s=(0.0, 0.0, 0.0),
            sensor_valid=True, failsafe_latched=True,
        )
        command = {"throttle": 0.0, "arm": False, "estop": False}
        arguments = {
            "pilot_owner": True,
            "command": command,
            "telemetry": telemetry,
            "telemetry_age_s": 0.01,
            "sensor_age_s": 0.01,
        }
        self.assertIsNone(_web_estop_reset_gate_reason(**arguments))
        self.assertEqual(_web_estop_reset_gate_reason(
            **{**arguments, "command": {**command, "throttle": 0.01}},
        ), "THROTTLE_ABOVE_0_PERCENT")
        self.assertEqual(_web_estop_reset_gate_reason(
            **{**arguments, "command": {**command, "arm": True}},
        ), "PILOT_NOT_DISARMED")
        self.assertEqual(_web_estop_reset_gate_reason(
            **{**arguments, "telemetry": MotorTelemetry(
                commands=(0, 0, 0, 0), armed=True, calibrated=True,
                attitude_deg=(0.0, 0.0, 0.0),
                angular_rate_rad_s=(0.0, 0.0, 0.0),
                sensor_valid=True, failsafe_latched=True,
            )},
        ), "MCU_ARMED")
        self.assertEqual(_web_estop_reset_gate_reason(
            **{**arguments, "sensor_age_s": 0.2},
        ), "VIRTUAL_IMU_STALE")

    def test_keyboard_interrupt_shutdown_transmits_disarm_and_main_exits_cleanly(self):
        class FakePortContext:
            def __init__(self):
                self.port = _FakeSerial()
                self.closed = False

            def __enter__(self):
                return self.port

            def __exit__(self, _exc_type, _exc, _traceback):
                self.closed = True
                return False

        port_context = FakePortContext()
        stop = threading.Event()
        with self.assertRaises(KeyboardInterrupt):
            with _ShutdownDisarmContext(
                port_context,
                stop,
                lambda: None,
                lambda: True,
                lambda: encode_command(5, 10, CMD_DISARM),
            ):
                raise KeyboardInterrupt
        self.assertTrue(stop.is_set())
        self.assertTrue(port_context.closed)
        self.assertEqual(len(port_context.port.writes), 1)
        self.assertEqual(decode(port_context.port.writes[0]).payload[0], CMD_DISARM)

        stderr = io.StringIO()
        with (
            mock.patch.object(sys, "argv", ["hil_bridge"]),
            mock.patch("hil_bridge.run_hil", side_effect=KeyboardInterrupt),
            mock.patch("hil_bridge.LOGGER.info") as log_info,
            contextlib.redirect_stderr(stderr),
        ):
            main()
        self.assertEqual(stderr.getvalue(), "")
        log_info.assert_called_once()

    def test_mcu_stale_reason_distinguishes_uart_failure_modes(self):
        self.assertEqual(_mcu_stale_reason({
            "connected": False, "last_error": "access denied",
        }, 10.0, 10.2), "SerialException: access denied")
        self.assertEqual(_mcu_stale_reason({
            "connected": True,
            "last_frame_error": "HIL_FRAME_CRC_ERROR",
            "last_frame_error_at": 10.1,
        }, 10.0, 10.2), "HIL_FRAME_CRC_ERROR")
        self.assertEqual(_mcu_stale_reason({
            "connected": True,
        }, 10.0, 10.2), "RX timeout: no valid MCU telemetry for 200 ms")

    def test_unexpected_mcu_disarm_requires_a_fresh_pilot_arm_cycle(self):
        self.assertTrue(_unexpected_mcu_disarm(
            was_armed=True, is_armed=False, arm_requested=True,
            arm_confirmation_pending=False,
        ))
        self.assertFalse(_unexpected_mcu_disarm(
            was_armed=True, is_armed=False, arm_requested=False,
            arm_confirmation_pending=False,
        ))
        self.assertFalse(_unexpected_mcu_disarm(
            was_armed=True, is_armed=False, arm_requested=True,
            arm_confirmation_pending=True,
        ))
        self.assertFalse(_unexpected_mcu_disarm(
            was_armed=False, is_armed=False, arm_requested=True,
            arm_confirmation_pending=False,
        ))

    def test_serial_link_reopens_after_transient_disconnect(self):
        class FakeSerialException(Exception):
            pass

        class FakePort:
            def __init__(self):
                self.is_open = True
                self.writes = []
                self.fail_read = False

            def write(self, packet):
                self.writes.append(packet)
                return len(packet)

            def read(self, size):
                if self.fail_read:
                    self.fail_read = False
                    raise FakeSerialException("USB UART unplugged")
                return b""

            def close(self):
                self.is_open = False

        class FakeSerialModule:
            SerialException = FakeSerialException

            def __init__(self):
                self.ports = []

            def Serial(self, *args, **kwargs):
                port = FakePort()
                self.ports.append(port)
                return port

        serial_module = FakeSerialModule()
        link_state = {
            "connected": False, "generation": 0, "last_error": None,
            "dropped_frames": 0,
        }
        port = ReconnectingSerial(
            serial_module, "COM5", 115200, link_state, reconnect_delay_s=0.001,
        )
        with port:
            self.assertTrue(link_state["connected"])
            self.assertEqual(link_state["generation"], 1)
            self.assertEqual(decode(serial_module.ports[0].writes[0]).packet_type, 1)
            serial_module.ports[0].fail_read = True
            self.assertEqual(port.read(32), b"")
            self.assertFalse(link_state["connected"])
            deadline = time.monotonic() + 1
            while link_state["generation"] < 2 and time.monotonic() < deadline:
                port.read(1)
                time.sleep(0.005)
            packet = encode_sync(7, 9)
            self.assertEqual(port.write(packet), len(packet))
            self.assertTrue(link_state["connected"])
            self.assertEqual(link_state["generation"], 2)
            self.assertEqual(decode(serial_module.ports[1].writes[0]).packet_type, 1)

    def test_run_hil_teardown_closes_waiter_and_does_not_reopen_uart(self):
        class FakeSerialException(Exception):
            pass

        class FakePort:
            instances = []

            def __init__(self, *args, **kwargs):
                self.is_open = True
                self.close_count = 0
                self.writes = []
                type(self).instances.append(self)

            def read(self, size):
                time.sleep(0.001)
                return b""

            def write(self, packet):
                self.writes.append(packet)
                return len(packet)

            def close(self):
                self.is_open = False
                self.close_count += 1
                time.sleep(0.02)

        class FakeDashboard:
            http_running = False
            websocket_running = False
            dashboard_url = "http://127.0.0.1:8766"

            def __init__(self, *args, **kwargs):
                self.stopped = False

            def start(self):
                pass

            def stop(self):
                self.stopped = True

            def get_pilot_message(self):
                return None

            def get_action(self):
                return None

        class FakeWaiter:
            instances = []

            def __init__(self):
                self.closed = False
                type(self).instances.append(self)

            def wait(self, stop, timeout):
                raise RuntimeError("controlled teardown")

            def close(self):
                self.closed = True

        serial_module = mock.Mock(
            Serial=FakePort,
            SerialException=FakeSerialException,
        )
        FakePort.instances.clear()
        FakeWaiter.instances.clear()

        with tempfile.TemporaryDirectory() as temp_dir:
            with (
                mock.patch.dict(sys.modules, {"serial": serial_module}),
                mock.patch("hil_bridge.DashboardService", FakeDashboard),
                mock.patch("hil_bridge.HighResolutionWait", FakeWaiter),
                mock.patch("hil_bridge._command_input", return_value=None),
            ):
                with self.assertRaisesRegex(RuntimeError, "controlled teardown"):
                    run_hil(
                        "COM5", 115200, "",
                        log_path=Path(temp_dir) / "run.csv",
                    )

        self.assertEqual(len(FakePort.instances), 1)
        self.assertEqual(FakePort.instances[0].close_count, 1)
        self.assertTrue(FakeWaiter.instances[0].closed)

    def test_run_hil_mock_mcu_closed_loop_writes_csv(self):
        class RecordingMockMcu(MockMcuSerial):
            instances = []
            sent_packet_types = []
            generated_feedback = 0

            def __init__(self, *args, **kwargs):
                super().__init__(*args, **kwargs)
                type(self).instances.append(self)
                type(self).generated_feedback = 0

            def write(self, packet):
                frame = decode(packet)
                type(self).sent_packet_types.append(frame.packet_type)
                if frame.packet_type == VIRTUAL_IMU:
                    self._stable_imu_samples = 10
                    self._calibrated = True
                result = super().write(packet)
                self._responses.put_nowait(self._telemetry_frame(frame))
                type(self).generated_feedback += 1
                return result

        class FakeDashboard:
            http_running = False
            websocket_running = False
            dashboard_url = "http://127.0.0.1:8766"
            published = []

            def __init__(self, *args, **kwargs):
                type(self).published = []
                self.started = time.monotonic()
                self.last_command_at = 0.0
                self.sequence = 0

            def start(self):
                pass

            def stop(self):
                pass

            def get_pilot_message(self):
                now = time.monotonic()
                if not getattr(self, "connect_sent", False):
                    self.connect_sent = True
                    return {"event": "connect"}
                if now - self.last_command_at < 0.015:
                    return None
                self.last_command_at = now
                elapsed = now - self.started
                self.sequence += 1
                return {
                    "event": "command",
                    "sequence": self.sequence,
                    "client_timestamp_ms": int(elapsed * 1000),
                    "throttle": 0.3 if elapsed >= 0.3 else 0.0,
                    "roll": 0.0,
                    "pitch": 0.0,
                    "yaw": 0.0,
                    "arm": elapsed >= 0.15,
                    "estop": False,
                    "received_at": now,
                }

            def get_pilot_rtt_ms(self):
                return None

            def publish_simulation_state(self, payload):
                type(self).published.append(payload)
                return True

            def publish_telemetry(self, packet, kind):
                return True

        class TimedWaiter:
            def __init__(self):
                self.started = time.monotonic()
                self.closed = False

            def wait(self, stop, timeout):
                time.sleep(min(timeout, 0.002))
                if time.monotonic() - self.started >= 0.5:
                    raise RuntimeError("closed-loop smoke complete")

            def close(self):
                self.closed = True

        with tempfile.TemporaryDirectory() as temp_dir:
            log_path = Path(temp_dir) / "closed-loop.csv"
            applied_motor_commands = []
            original_step = VirtualQuadcopter.step

            def record_motor_feedback(vehicle, motor_commands=None, **kwargs):
                if motor_commands is not None:
                    applied_motor_commands.append(tuple(motor_commands))
                return original_step(vehicle, motor_commands, **kwargs)

            with (
                mock.patch("hil_bridge.DashboardService", FakeDashboard),
                mock.patch("hil_bridge.HighResolutionWait", TimedWaiter),
                mock.patch("hil_bridge._command_input", return_value=None),
                mock.patch("hil_bridge.MockMcuSerial", RecordingMockMcu),
                mock.patch.object(
                    VirtualQuadcopter, "step", record_motor_feedback,
                ),
            ):
                with self.assertRaisesRegex(RuntimeError, "closed-loop smoke complete"):
                    run_hil(
                        "COM5",
                        115200,
                        mock_mcu=True,
                        log_path=log_path,
                    )

            self.assertTrue(log_path.exists())
            with log_path.open("r", newline="", encoding="utf-8") as log_file:
                rows = list(csv.reader(log_file))
            self.assertGreater(len(rows), 2)
            events = {row[1] for row in rows[1:] if len(row) > 1}
            self.assertIn("VIRTUAL_IMU_TX", events)
            self.assertIn("MCU_MOTOR_TELEMETRY", events)
            self.assertIn(VIRTUAL_IMU, RecordingMockMcu.sent_packet_types)
            self.assertIn(PILOT_SETPOINT, RecordingMockMcu.sent_packet_types)
            self.assertTrue(RecordingMockMcu.instances)
            self.assertGreater(
                RecordingMockMcu.generated_feedback,
                0,
                "mock MCU did not generate motor telemetry feedback",
            )
            self.assertTrue(
                any(
                    payload.get("mcu")
                    and payload["mcu"].get("commands") is not None
                    and payload["link"]["mcu_connected"]
                    for payload in FakeDashboard.published
                ),
                "run_hil did not decode MCU telemetry into dashboard state",
            )
            self.assertTrue(
                any(any(value > 0 for value in commands)
                    for commands in applied_motor_commands),
                "decoded MCU motor feedback was not applied to VirtualQuadcopter.step",
            )
            header = rows[0]
            pilot_rows = [row for row in rows[1:] if row[1] == "PILOT_SETPOINT_TX"]
            sequence_index = header.index("pilot_frame_sequence")
            timestamp_index = header.index("pilot_frame_timestamp_ms")
            self.assertTrue(pilot_rows)
            self.assertTrue(all(row[sequence_index] for row in pilot_rows))
            self.assertTrue(all(row[timestamp_index] for row in pilot_rows))

            sensor_sequence_index = header.index("sensor_frame_sequence")
            mcu_sequence_index = header.index("mcu_frame_sequence")
            pending_sensor = None
            max_pending_sensors = 0
            for row in rows[1:]:
                if row[1] == "VIRTUAL_IMU_TX" and row[sensor_sequence_index]:
                    self.assertIsNone(
                        pending_sensor,
                        "run_hil queued a second VIRTUAL_IMU frame before the first MCU echo",
                    )
                    pending_sensor = int(row[sensor_sequence_index])
                    max_pending_sensors = max(max_pending_sensors, 1)
                if row[1] == "MCU_MOTOR_TELEMETRY" and row[mcu_sequence_index]:
                    acknowledged = int(row[mcu_sequence_index])
                    if pending_sensor == acknowledged:
                        pending_sensor = None
            self.assertLessEqual(max_pending_sensors, 1)

    def test_mock_mcu_quad_x_differential_signs(self):
        mcu = MockMcuSerial()
        mcu._calibrated = True
        mcu._armed = True
        mcu._estop = False
        mcu._pilot = (100.0, 0.0, 0.0, 500.0, 0)
        mcu._update_motors()
        roll = mcu._motors
        mcu._pilot = (0.0, 100.0, 0.0, 500.0, 0)
        mcu._update_motors()
        pitch = mcu._motors
        mcu._pilot = (0.0, 0.0, 100.0, 500.0, 0)
        mcu._update_motors()
        yaw = mcu._motors

        self.assertGreater(roll[0], roll[1])
        self.assertGreater(roll[3], roll[2])
        self.assertGreater(pitch[0], pitch[2])
        self.assertGreater(pitch[1], pitch[3])
        self.assertGreater(yaw[0], yaw[1])
        self.assertGreater(yaw[2], yaw[3])

    def test_mock_mcu_calibrates_arms_and_returns_nonzero_motor_telemetry(self):
        mcu = MockMcuSerial()
        mcu.write(encode_sync(0, 0))
        decode_motor(decode(mcu.read(512)))
        for sequence in range(10):
            mcu.write(encode_virtual_imu(
                sequence, 10 + sequence * 10,
                VirtualImuMeasurement(
                    (0.0, 0.0, -9.80665), (0.0, 0.0, 0.0), 101325.0,
                ),
            ))
            telemetry = decode_motor(decode(mcu.read(512)))
        self.assertTrue(telemetry.calibrated)

        idle = PilotSetpoint(0.0, 0.0, 0.0, 0.0)
        mcu.write(encode_pilot(0, 110, idle))
        self.assertTrue(mcu._responses.empty())
        mcu.write(encode_command(1, 120, CMD_ARM))
        telemetry = decode_motor(decode(mcu.read(512)))
        self.assertTrue(telemetry.armed)
        self.assertTrue(telemetry.calibrated)

        mcu.write(encode_pilot(1, 130, PilotSetpoint(
            roll_deg=20.0, pitch_deg=15.0, yaw_rate_rad_s=1.0, throttle=0.35,
        )))
        mcu.write(encode_virtual_imu(
            10, 140,
            VirtualImuMeasurement(
                (0.0, 0.0, -9.80665), (0.0, 0.0, 0.0), 101325.0,
            ),
        ))
        telemetry = decode_motor(decode(mcu.read(512)))
        self.assertTrue(any(value > 0 for value in telemetry.commands))
        self.assertGreater(len(set(telemetry.commands)), 1)

    def test_uart_reader_decodes_frames_without_blocking_the_caller(self):
        encoded = encode_sync(7, 120)
        port = _FakeSerial((encoded[:4], encoded[4:]))
        incoming = queue.Queue(maxsize=4)
        stop = threading.Event()
        errors = {"error": None}
        diagnostics = {"invalid_frames": 0}
        reader = threading.Thread(
            target=_serial_read_loop, args=(port, incoming, stop, errors, diagnostics)
        )
        reader.start()
        try:
            received_at, received = incoming.get(timeout=1)
            self.assertEqual((received.packet_type, received.sequence), (1, 7))
            self.assertGreater(received_at, 0)
            self.assertTrue(port.read_sizes)
            self.assertEqual(set(port.read_sizes), {1})
            self.assertIsNone(errors["error"])
        finally:
            stop.set()
            reader.join(timeout=1)
        self.assertFalse(reader.is_alive())

    def test_uart_ascii_error_is_recorded_once_across_split_reads(self):
        port = _FakeSerial((b"ERROR,uart,OVER", b"RUN\r\nlater line\n"))
        incoming = queue.Queue(maxsize=4)
        stop = threading.Event()
        errors = {"error": None}
        diagnostics = {"invalid_frames": 0}
        link_state = {
            "connected": True,
            "last_frame_error": None,
            "last_frame_error_at": None,
        }
        reader = threading.Thread(
            target=_serial_read_loop,
            args=(port, incoming, stop, errors, diagnostics),
            kwargs={"link_state": link_state},
        )
        reader.start()
        try:
            deadline = time.monotonic() + 1
            while link_state["last_frame_error"] is None and time.monotonic() < deadline:
                time.sleep(0.001)
            self.assertEqual(link_state["last_frame_error"], "MCU_UART_OVERRUN")
            recorded_at = link_state["last_frame_error_at"]
            time.sleep(0.02)
            self.assertEqual(link_state["last_frame_error_at"], recorded_at)
            self.assertIsNone(errors["error"])
        finally:
            stop.set()
            reader.join(timeout=1)
        self.assertFalse(reader.is_alive())

    def test_uart_writer_sends_queued_packets_and_rejects_overflow(self):
        port = _FakeSerial()
        outgoing = queue.Queue(maxsize=1)
        stop = threading.Event()
        errors = {"error": None}
        writer = threading.Thread(
            target=_serial_write_loop, args=(port, outgoing, stop, errors)
        )
        writer.start()
        packet = encode_sync(1, 2)
        try:
            _queue_serial_write(outgoing, packet)
            deadline = time.monotonic() + 1
            while not port.writes and time.monotonic() < deadline:
                time.sleep(0.005)
            self.assertEqual(port.writes, [packet])
            self.assertIsNone(errors["error"])
            full_queue = queue.Queue(maxsize=1)
            full_queue.put_nowait(b"queued")
            diagnostics = {"dropped_frames": 0}
            self.assertFalse(_queue_serial_write(
                full_queue, b"overflow", diagnostics=diagnostics,
            ))
            self.assertEqual(diagnostics["dropped_frames"], 1)
            self.assertTrue(_queue_serial_write(
                full_queue, b"safety", priority=True,
            ))
            self.assertEqual(full_queue.get_nowait(), b"safety")
        finally:
            stop.set()
            writer.join(timeout=1)
        self.assertFalse(writer.is_alive())

    def test_sensor_write_timestamps_are_captured_at_uart_transmit(self):
        port = _FakeSerial()
        outgoing = queue.Queue(maxsize=1)
        stop = threading.Event()
        errors = {"error": None}
        timing = HILTimingMonitor()
        sent_at = {}
        sent_at_lock = threading.Lock()
        packet = encode_virtual_imu(
            3, 42,
            VirtualImuMeasurement((0.0, 0.0, -9.81), (0.0, 0.0, 0.0), 101325.0),
        )
        outgoing.put_nowait(packet)
        writer = threading.Thread(
            target=_serial_write_loop,
            args=(port, outgoing, stop, errors, timing, sent_at, sent_at_lock),
        )
        writer.start()
        try:
            deadline = time.monotonic() + 1
            while not sent_at and time.monotonic() < deadline:
                time.sleep(0.005)
            self.assertEqual(len(port.writes), 1)
            self.assertIn((3, 42), sent_at)
            self.assertIsNone(errors["error"])
        finally:
            stop.set()
            writer.join(timeout=1)
        self.assertFalse(writer.is_alive())

    def test_log_writer_rejects_mismatched_existing_schema(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "old.csv"
            path.write_text("old,header\n", encoding="utf-8")
            entries = queue.Queue()
            entries.put(None)
            errors = {"error": None}
            with path.open("a+", newline="", encoding="utf-8") as log_file:
                _log_writer_loop(log_file, entries, errors)
            self.assertTrue({
                "mcu_sensor_valid", "mcu_failsafe_reason", "mcu_failsafe_latched",
                "pilot_frame_sequence", "sensor_frame_sequence",
                "mcu_receive_cycles", "mcu_control_period_p99_us",
                "mcu_control_duration_p99_us",
            }.issubset(HIL_LOG_HEADER))
            self.assertIn("schema mismatch", errors["error"])






if __name__ == "__main__":
    unittest.main()
