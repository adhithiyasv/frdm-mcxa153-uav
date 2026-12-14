import math
import unittest

from dashboard_server import validate_pilot_cmd
from hil_bridge import (
    WebControllerFailsafe,
    _web_controller_setpoint,
)
from hil_protocol import (
    CMD_ARM,
    CMD_DISARM,
    CMD_ESTOP,
    COMMAND,
    PILOT_FORMAT,
    PILOT_SETPOINT,
    PilotSetpoint,
    VIRTUAL_IMU,
    VirtualImuMeasurement,
    decode,
    encode_command,
    encode_pilot,
    encode_virtual_imu,
)
from simulation.vehicle import VirtualQuadcopter


def pilot_message(**overrides):
    message = {
        "type": "pilot_cmd",
        "sequence": 1,
        "client_timestamp_ms": 100.0,
        "throttle": 0.0,
        "roll": 0.0,
        "pitch": 0.0,
        "yaw": 0.0,
        "arm": False,
        "estop": False,
    }
    return {**message, **overrides}


class MockMcu:
    def __init__(self):
        self.armed = False
        self.estop = False

    def handle_command(self, packet):
        frame = decode(packet)
        if frame.packet_type != COMMAND:
            raise ValueError("expected an MCU command frame")
        command = frame.payload[0]
        if command == CMD_ARM and not self.estop:
            self.armed = True
        elif command == CMD_DISARM:
            self.armed = False
        elif command == CMD_ESTOP:
            self.armed = False
            self.estop = True

    def mix_pilot(self, packet):
        frame = decode(packet)
        if frame.packet_type != PILOT_SETPOINT:
            raise ValueError("expected a pilot setpoint frame")
        roll, pitch, yaw, throttle, _flags = PILOT_FORMAT.unpack(frame.payload)
        if not self.armed or self.estop:
            return (0, 0, 0, 0)
        collective = throttle
        roll_delta = roll * 0.04
        pitch_delta = pitch * 0.04
        yaw_delta = yaw * 0.02
        values = (
            collective + roll_delta + pitch_delta + yaw_delta,
            collective - roll_delta + pitch_delta - yaw_delta,
            collective - roll_delta - pitch_delta + yaw_delta,
            collective + roll_delta - pitch_delta - yaw_delta,
        )
        return tuple(max(0, min(1000, round(value))) for value in values)


class HILEndToEndTests(unittest.TestCase):
    def test_mock_mcu_quad_x_differential_signs_match_firmware(self):
        mcu = MockMcu()
        mcu.armed = True
        roll = mcu.mix_pilot(encode_pilot(
            1, 1, PilotSetpoint(
                roll_deg=25.0, pitch_deg=0.0, yaw_rate_rad_s=0.0, throttle=0.5,
            )
        ))
        pitch = mcu.mix_pilot(encode_pilot(
            2, 2, PilotSetpoint(
                roll_deg=0.0, pitch_deg=25.0, yaw_rate_rad_s=0.0, throttle=0.5,
            )
        ))
        yaw = mcu.mix_pilot(encode_pilot(
            3, 3, PilotSetpoint(
                roll_deg=0.0, pitch_deg=0.0, yaw_rate_rad_s=1.0, throttle=0.5,
            )
        ))
        self.assertGreater(roll[0], roll[1])
        self.assertGreater(roll[3], roll[2])
        self.assertGreater(pitch[0], pitch[2])
        self.assertGreater(pitch[1], pitch[3])
        self.assertGreater(yaw[2], yaw[3])

    def test_web_stick_signs_and_limits_reach_mcu_pilot_packet(self):
        positive = validate_pilot_cmd(pilot_message(
            sequence=2, throttle=1.0, roll=1.0, pitch=1.0, yaw=1.0,
        ))
        setpoint = _web_controller_setpoint(positive)
        self.assertEqual(
            (setpoint.roll_deg, setpoint.pitch_deg, setpoint.yaw_rate_rad_s,
             setpoint.throttle),
            (25.0, -25.0, 2.0, 1.0),
        )
        packet = encode_pilot(7, 120, setpoint)
        frame = decode(packet)
        self.assertEqual(frame.sequence, 7)
        self.assertEqual(frame.timestamp_ms, 120)
        self.assertEqual(PILOT_FORMAT.unpack(frame.payload), (2500, -2500, 2000, 1000, 0))

        negative = validate_pilot_cmd(pilot_message(
            sequence=3, throttle=0.0, roll=-1.0, pitch=-1.0, yaw=-1.0,
        ))
        reverse = _web_controller_setpoint(negative)
        self.assertEqual(
            (reverse.roll_deg, reverse.pitch_deg, reverse.yaw_rate_rad_s,
             reverse.throttle),
            (-25.0, 25.0, -2.0, 0.0),
        )

    def test_armed_web_pilot_drives_mock_mcu_and_virtual_imu_feedback(self):
        mcu = MockMcu()
        vehicle = VirtualQuadcopter(sensor_sample_rate_hz=100)
        self.assertTrue(vehicle.arm())
        mcu.handle_command(encode_command(0, 0, CMD_ARM))

        idle = validate_pilot_cmd(pilot_message(arm=True))
        arm_setpoint = _web_controller_setpoint(idle)
        arm_packet = encode_pilot(0, 0, arm_setpoint)
        self.assertEqual(decode(arm_packet).packet_type, PILOT_SETPOINT)

        command = validate_pilot_cmd(pilot_message(
            sequence=2, client_timestamp_ms=133.0, throttle=0.35,
            roll=1.0, pitch=1.0, yaw=1.0, arm=True,
        ))
        setpoint = _web_controller_setpoint(command)
        pilot_packet = encode_pilot(1, 20, setpoint)
        motor_commands = mcu.mix_pilot(pilot_packet)
        self.assertTrue(all(value > 0 for value in motor_commands))
        self.assertGreater(len(set(motor_commands)), 1)

        state = None
        for _ in range(120):
            state = vehicle.step(motor_commands)
        self.assertIsNotNone(state)
        self.assertTrue(any(abs(value) > 0.01 for value in state.physics.roll_pitch_yaw_rad))
        self.assertTrue(any(value > 0 for value in state.thrusts_n))
        self.assertTrue(any(
            abs(value) > 0.01 for value in state.sensors.gyroscope_frd_rad_s
        ))

        sensor = state.sensors
        imu_packet = encode_virtual_imu(
            1, int(state.timestamp_s * 1000),
            VirtualImuMeasurement(
                sensor.accelerometer_frd_m_s2,
                sensor.gyroscope_frd_rad_s,
                sensor.barometric_pressure_pa,
            ),
        )
        imu_frame = decode(imu_packet)
        self.assertEqual(imu_frame.packet_type, VIRTUAL_IMU)
        self.assertTrue(all(
            math.isfinite(value) for value in sensor.accelerometer_frd_m_s2
        ))
        self.assertGreater(state.altitude_m, 0.0)

    def test_estop_timeout_and_invalid_payload_each_zero_mock_motor_outputs(self):
        for fault in ("estop", "heartbeat_timeout", "invalid_payload"):
            with self.subTest(fault=fault):
                mcu = MockMcu()
                vehicle = VirtualQuadcopter()
                vehicle.arm()
                mcu.handle_command(encode_command(0, 0, CMD_ARM))
                running = validate_pilot_cmd(pilot_message(
                    throttle=0.6, roll=0.2, arm=True,
                ))
                command = _web_controller_setpoint(running)
                self.assertTrue(any(mcu.mix_pilot(encode_pilot(1, 1, command))))

                if fault == "estop":
                    estop = validate_pilot_cmd(pilot_message(
                        sequence=2, estop=True,
                    ))
                    self.assertTrue(estop["estop"])
                    mcu.handle_command(encode_command(2, 2, CMD_ESTOP))
                    vehicle.emergency_stop()
                elif fault == "heartbeat_timeout":
                    heartbeat = WebControllerFailsafe()
                    heartbeat.update(running, 1.0)
                    self.assertIsNone(heartbeat.current(1.250))
                    mcu.handle_command(encode_command(2, 2, CMD_DISARM))
                    vehicle.disarm()
                else:
                    with self.assertRaises(ValueError):
                        validate_pilot_cmd(pilot_message(throttle=float("nan")))
                    mcu.handle_command(encode_command(2, 2, CMD_DISARM))
                    vehicle.disarm()

                self.assertEqual(mcu.mix_pilot(encode_pilot(
                    3, 3, _web_controller_setpoint(pilot_message())
                )), (0, 0, 0, 0))
                state = vehicle.step((0, 0, 0, 0))
                self.assertTrue(all(motor.command == 0 for motor in state.escs))
                self.assertFalse(vehicle.armed)


if __name__ == "__main__":
    unittest.main()
