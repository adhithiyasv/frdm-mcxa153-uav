import unittest

from hil_protocol import (
    CMD_ARM,
    FLAG_ALTITUDE_HOLD,
    FLAG_ARMED,
    FLAG_CALIBRATED,
    FLAG_FAILSAFE_LATCHED,
    FLAG_SENSOR_VALID,
    Frame,
    FrameDecoder,
    MOTOR_BASE_FORMAT,
    MOTOR_DIAGNOSTICS_FORMAT,
    MOTOR_FORMAT,
    MOTOR_STATUS_FORMAT,
    MOTOR_TELEMETRY,
    MockMcuSerial,
    MotorTelemetry,
    IMU_FORMAT,
    PilotSetpoint,
    VirtualImuMeasurement,
    decode,
    decode_motor,
    encode,
    encode_command,
    encode_pilot,
    encode_sync,
    encode_virtual_imu,
)
from run_hil_acceptance import SerialHIL


class HilProtocolTests(unittest.TestCase):
    def test_ccitt_crc_known_vector(self):
        from hil_protocol import crc16

        self.assertEqual(crc16(b"123456789"), 0x29B1)

    def test_sync_and_command_frames_round_trip(self):
        sync = decode(encode_sync(65535, 123456))
        self.assertEqual(sync, Frame(1, 65535, 123456))
        command = decode(encode_command(4, 321, CMD_ARM))
        self.assertEqual(command.packet_type, 4)
        self.assertEqual(command.payload, bytes((CMD_ARM,)))

    def test_mock_sync_preserves_calibration_and_estop_latch(self):
        mcu = MockMcuSerial()
        mcu.calibrated = True
        mcu.estop_latched = True
        mcu.reason = 3

        frame, _, _ = SerialHIL(mcu).exchange(encode_sync(1, 10), 1, 10)
        telemetry = decode_motor(frame)

        self.assertTrue(mcu.calibrated)
        self.assertTrue(mcu.estop_latched)
        self.assertFalse(mcu.data_valid)
        self.assertFalse(mcu.have_sensor_sequence)
        self.assertFalse(mcu.have_pilot_sequence)
        self.assertEqual(telemetry.failsafe_reason, "EMERGENCY_STOP")
        self.assertTrue(telemetry.failsafe_latched)

    def test_pilot_sensor_and_mcu_motor_round_trip(self):
        pilot = PilotSetpoint(12.34, -9.87, 1.234, 0.6)
        pilot_frame = decode(encode_pilot(7, 100, pilot))
        self.assertEqual(pilot_frame.packet_type, 2)
        self.assertEqual(len(pilot_frame.payload), 9)

        sensor = VirtualImuMeasurement(
            (0.123, -0.456, -9.806), (0.1, -0.2, 0.3), 101_325.0
        )
        sensor_frame = decode(encode_virtual_imu(8, 110, sensor))
        self.assertEqual(sensor_frame.packet_type, 3)
        self.assertEqual(len(sensor_frame.payload), 28)
        self.assertEqual(
            IMU_FORMAT.unpack(sensor_frame.payload),
            (123, -456, -9806, 10000, -20000, 30000, 101325),
        )

        from hil_protocol import MOTOR_FORMAT, MOTOR_TELEMETRY

        payload = MOTOR_FORMAT.pack(
            100, 200, 300, 400, FLAG_ARMED | FLAG_CALIBRATED |
            FLAG_ALTITUDE_HOLD, 1234, -200, 4500, 100, -200, 300, 275, -12
        )
        motor = decode_motor(decode(encode(Frame(MOTOR_TELEMETRY, 9, 120, payload))))
        self.assertEqual(motor.commands, (100, 200, 300, 400))
        self.assertTrue(motor.armed)
        self.assertTrue(motor.calibrated)
        self.assertEqual(motor.attitude_deg, (12.34, -2.0, 45.0))
        self.assertEqual(motor.angular_rate_rad_s, (0.1, -0.2, 0.3))
        self.assertEqual(motor.altitude_m, 2.75)
        self.assertEqual(motor.vertical_velocity_m_s, -0.12)
        self.assertTrue(motor.altitude_hold)

    def test_pilot_altitude_hold_uses_target_centimeters_and_flag(self):
        frame = decode(encode_pilot(
            1, 25, PilotSetpoint(1.0, -2.0, 0.5, 0.0, True, 1.25)
        ))
        self.assertEqual(frame.payload[6:8], bytes((125, 0)))
        self.assertEqual(frame.payload[8], 1)

        with self.assertRaises(ValueError):
            encode_pilot(2, 30, PilotSetpoint(0, 0, 0, 0, True, 20.01))

    def test_legacy_motor_telemetry_remains_decodable(self):
        payload = MOTOR_BASE_FORMAT.pack(
            100, 200, 300, 400, FLAG_ARMED, 1234, -200, 4500, 100, -200, 300
        )
        motor = decode_motor(decode(encode(Frame(0x81, 1, 25, payload))))
        self.assertEqual(motor.altitude_m, None)
        self.assertFalse(motor.altitude_hold)

    def test_extended_motor_telemetry_reports_sensor_and_failsafe_status(self):
        payload = MOTOR_STATUS_FORMAT.pack(
            100, 200, 300, 400,
            FLAG_ARMED | FLAG_CALIBRATED | FLAG_SENSOR_VALID |
            FLAG_FAILSAFE_LATCHED,
            1234, -200, 4500, 100, -200, 300, 275, -12, 2,
        )
        motor = decode_motor(decode(encode(Frame(MOTOR_TELEMETRY, 9, 120, payload))))
        self.assertTrue(motor.sensor_valid)
        self.assertTrue(motor.failsafe_latched)
        self.assertEqual(motor.failsafe_reason, "INVALID_INPUT")

        invalid_reason = bytearray(payload)
        invalid_reason[-1] = 255
        with self.assertRaisesRegex(ValueError, "failsafe reason"):
            decode_motor(decode(encode(Frame(
                MOTOR_TELEMETRY, 9, 120, bytes(invalid_reason)
            ))))

    def test_timing_diagnostics_are_decoded_with_legacy_telemetry_compatibility(self):
        status = MOTOR_STATUS_FORMAT.pack(
            100, 200, 300, 400,
            FLAG_ARMED | FLAG_CALIBRATED | FLAG_SENSOR_VALID,
            0, 0, 0, 0, 0, 0, 0, 0, 0,
        )
        diagnostics = MOTOR_DIAGNOSTICS_FORMAT.pack(
            0x12345678, 96000000, 10000, 125, 3, 1
        )
        measured = decode_motor(decode(encode(Frame(
            MOTOR_TELEMETRY, 9, 120, status + diagnostics
        ))))
        self.assertEqual(measured.mcu_receive_cycles, 0x12345678)
        self.assertEqual(measured.mcu_clock_hz, 96000000)
        self.assertEqual(measured.control_period_us, 10000)
        self.assertEqual(measured.control_duration_us, 125)
        self.assertEqual(measured.control_deadline_misses, 3)
        self.assertEqual(measured.failsafe_count, 1)

        legacy = decode_motor(decode(encode(Frame(
            MOTOR_TELEMETRY, 10, 130, status
        ))))
        self.assertIsNone(legacy.mcu_receive_cycles)
        self.assertIsNone(legacy.control_period_us)

    def test_decoder_handles_fragmentation_noise_and_multiple_frames(self):
        first = encode_sync(1, 10)
        second = encode_command(2, 20, CMD_ARM)
        decoder = FrameDecoder()
        self.assertEqual(decoder.feed(b"noise" + first[:4]), [])
        frames = decoder.feed(first[4:] + second)
        self.assertEqual([frame.sequence for frame in frames], [1, 2])

    def test_decoder_rejects_bad_crc_and_recovers(self):
        damaged = bytearray(encode_sync(1, 1))
        damaged[-1] ^= 0x80
        valid = encode_sync(2, 2)
        decoder = FrameDecoder()
        frames = decoder.feed(bytes(damaged) + valid)
        self.assertEqual([frame.sequence for frame in frames], [2])
        self.assertEqual(decoder.invalid_frames, 1)
        self.assertEqual(decoder.crc_errors, 1)
        self.assertEqual(decoder.malformed_frames, 0)

    def test_decoder_rejects_single_bit_corruption_in_every_frame_byte(self):
        frame = encode_virtual_imu(
            4, 321,
            VirtualImuMeasurement(
                (0.0, 0.0, -9.80665), (0.0, 0.0, 0.0), 101325.0,
            ),
        )
        for index in range(len(frame)):
            for bit in range(8):
                damaged = bytearray(frame)
                damaged[index] ^= 1 << bit
                with self.subTest(byte=index, bit=bit):
                    self.assertEqual(FrameDecoder().feed(damaged), [])

    def test_mock_handles_batched_frames_and_emits_full_telemetry(self):
        mcu = MockMcuSerial()
        mcu.write(encode_sync(1, 0))
        sync_response = mcu.read(512)
        sync_telemetry = decode(sync_response)
        self.assertEqual(len(sync_telemetry.payload), 42)
        self.assertEqual(decode_motor(sync_telemetry).commands, (0, 0, 0, 0))

        pilot = PilotSetpoint(0.0, 0.0, 0.0, 0.0)
        sensor = VirtualImuMeasurement(
            (0.0, 0.0, -9.80665), (0.0, 0.0, 0.0), 101325.0
        )
        imu_frames = b"".join(
            encode_virtual_imu(sequence, 20 + sequence * 10, sensor)
            for sequence in range(10)
        )
        mcu.write(encode_pilot(1, 10, pilot) + imu_frames)

        telemetry_frames = [decode(mcu.read(512)) for _ in range(10)]
        for telemetry_frame in telemetry_frames:
            self.assertEqual(len(telemetry_frame.payload), 42)
        self.assertEqual(telemetry_frames[-1].sequence, 9)
        telemetry = decode_motor(telemetry_frames[-1])
        self.assertTrue(telemetry.sensor_valid)
        self.assertTrue(telemetry.calibrated)

    def test_decoder_finds_frame_embedded_in_bad_candidate(self):
        oversized_candidate = bytearray(encode_virtual_imu(
            1, 123,
            VirtualImuMeasurement(
                (0.0, 0.0, -9.80665), (0.0, 0.0, 0.0), 101325.0,
            ),
        ))
        oversized_candidate[10] = 40
        valid = encode_sync(9, 456)
        decoder = FrameDecoder()

        frames = decoder.feed(bytes(oversized_candidate) + valid)

        self.assertEqual(frames, [Frame(1, 9, 456)])
        self.assertGreater(decoder.invalid_frames, 0)

    def test_truncated_frame_then_valid_frame_recovers(self):
        valid = encode_sync(2, 2)
        decoder = FrameDecoder()
        frames = decoder.feed(valid[:8])
        self.assertEqual(frames, [])
        frames = decoder.feed(valid[8:])
        self.assertEqual([frame.sequence for frame in frames], [2])
        self.assertEqual(decoder.invalid_frames, 0)

    def test_encode_rejects_out_of_range_values(self):
        with self.assertRaises(ValueError):
            encode_pilot(1, 1, PilotSetpoint(61, 0, 0, 0))
        with self.assertRaises(ValueError):
            encode_virtual_imu(
                1, 1, VirtualImuMeasurement((0, 0, 200), (0, 0, 0), 101_325)
            )
        with self.assertRaises(ValueError):
            encode(Frame(4, 0, 0, b"\x04\x05"))


if __name__ == "__main__":
    unittest.main()
