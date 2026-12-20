from collections import deque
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


class FirmwarePidMirror:
    def __init__(self, kp, ki, kd, output_min, output_max):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_min = output_min
        self.output_max = output_max
        self.integral = 0.0
        self.previous_measurement = 0.0
        self.initialized = False

    def reset(self):
        self.integral = 0.0
        self.previous_measurement = 0.0
        self.initialized = False

    def update(self, setpoint, measurement, dt):
        error = setpoint - measurement
        derivative = (
            -(measurement - self.previous_measurement) / dt
            if self.initialized else 0.0
        )
        candidate = self.integral + error * dt if self.ki else self.integral
        if self.ki:
            candidate = max(
                self.output_min / self.ki,
                min(self.output_max / self.ki, candidate),
            )
        raw = self.kp * error + self.ki * candidate + self.kd * derivative
        output = max(self.output_min, min(self.output_max, raw))
        if raw == output or (
            raw > output and error < 0.0
        ) or (
            raw < output and error > 0.0
        ):
            if self.ki:
                self.integral = candidate
        self.previous_measurement = measurement
        self.initialized = True
        return output


class FirmwareHilLoopMirror:
    def __init__(self):
        self.attitude = [0.0, 0.0, 0.0]
        self.attitude_pids = [
            FirmwarePidMirror(0.06, 0.0, 0.0, -3.0, 3.0),
            FirmwarePidMirror(0.06, 0.0, 0.0, -3.0, 3.0),
        ]
        self.rate_pids = [
            FirmwarePidMirror(0.12, 0.0, 0.006, -1.0, 1.0),
            FirmwarePidMirror(0.12, 0.0, 0.006, -1.0, 1.0),
            FirmwarePidMirror(1.50, 0.05, 0.0, -1.0, 1.0),
        ]

    @staticmethod
    def _wrap_degrees(value):
        wrapped = math.fmod(value + 180.0, 360.0)
        if wrapped < 0.0:
            wrapped += 360.0
        return wrapped - 180.0

    def update(self, sensor, setpoint, dt):
        ax, ay, az = (
            -value for value in sensor.accelerometer_frd_m_s2
        )
        gx, gy, gz = sensor.gyroscope_frd_rad_s
        accel_roll = math.degrees(math.atan2(ay, az))
        accel_pitch = math.degrees(math.atan2(-ax, math.hypot(ay, az)))
        roll_rad, pitch_rad = map(math.radians, self.attitude[:2])
        sin_roll = math.sin(roll_rad)
        cos_roll = math.cos(roll_rad)
        cos_pitch = math.cos(pitch_rad)
        body_rate_coupling = gy * sin_roll + gz * cos_roll
        roll_rate = gx + math.tan(pitch_rad) * body_rate_coupling
        pitch_rate = gy * cos_roll - gz * sin_roll
        yaw_rate = body_rate_coupling / cos_pitch
        self.attitude[0] = self._wrap_degrees(
            self.attitude[0] + math.degrees(roll_rate * dt)
        )
        self.attitude[1] = self._wrap_degrees(
            self.attitude[1] + math.degrees(pitch_rate * dt)
        )
        self.attitude[2] = self._wrap_degrees(
            self.attitude[2] + math.degrees(yaw_rate * dt)
        )
        accel_magnitude = math.sqrt(ax * ax + ay * ay + az * az)
        if 0.95 * 9.80665 < accel_magnitude < 1.05 * 9.80665:
            alpha = 0.5 / (0.5 + dt)
            self.attitude[0] = self._wrap_degrees(
                self.attitude[0] + (1.0 - alpha) *
                self._wrap_degrees(accel_roll - self.attitude[0])
            )
            self.attitude[1] = self._wrap_degrees(
                self.attitude[1] + (1.0 - alpha) *
                self._wrap_degrees(accel_pitch - self.attitude[1])
            )

        if setpoint[3] <= 0.01:
            for pid in (*self.attitude_pids, *self.rate_pids):
                pid.reset()
            return (0, 0, 0, 0)

        desired_roll_rate = self.attitude_pids[0].update(
            setpoint[0], self.attitude[0], dt,
        )
        desired_pitch_rate = self.attitude_pids[1].update(
            setpoint[1], self.attitude[1], dt,
        )
        axes = (
            self.rate_pids[0].update(desired_roll_rate, gx, dt),
            self.rate_pids[1].update(desired_pitch_rate, gy, dt),
            self.rate_pids[2].update(setpoint[2], gz, dt),
        )
        collective = setpoint[3] * 1000.0
        motors = [
            collective + 250.0 * (axes[0] + axes[1] + axes[2]),
            collective + 250.0 * (-axes[0] + axes[1] - axes[2]),
            collective + 250.0 * (-axes[0] - axes[1] + axes[2]),
            collective + 250.0 * (axes[0] - axes[1] - axes[2]),
        ]
        differential_span = max(motors) - min(motors)
        if differential_span > 1000.0:
            motors = [
                collective + (value - collective) * 1000.0 / differential_span
                for value in motors
            ]
        maximum = max(motors)
        minimum = min(motors)
        shift = (
            maximum - 1000.0 if maximum > 1000.0 else
            minimum if minimum < 0.0 else 0.0
        )
        return tuple(
            max(0, min(1000, int(value - shift + 0.5)))
            for value in motors
        )


def run_delayed_firmware_loop(period_s, delay_s):
    vehicle = VirtualQuadcopter(
        fixed_timestep_s=0.001,
        sensor_sample_rate_hz=100,
    )
    if not vehicle.arm():
        raise AssertionError("virtual vehicle did not arm")
    controller = FirmwareHilLoopMirror()
    sensor_queue = deque([(0.0, vehicle.state().sensors)])
    delayed_sensor = None
    pending_motors = deque()
    applied_motors = (0, 0, 0, 0)
    next_control_time = delay_s
    last_sensor_timestamp_ms = None
    max_roll = 0.0
    max_pitch = 0.0
    saturated_ticks = 0
    powered_ticks = 0
    zero_throttle_cutout = False
    positive_roll_differential = False
    negative_pitch_differential = False
    yaw_heading = 0.0
    previous_yaw = 0.0
    headings = {}
    settled_attitude = None
    disturbance_peak = 0.0
    recovery_rolls = []
    duration_s = 16.5

    def pilot_setpoint(time_s):
        throttle = (
            0.0 if time_s < 0.5 else
            0.45 * (time_s - 0.5) if time_s < 1.5 else 0.45
        )
        roll = pitch = yaw_rate = 0.0
        if 2.5 <= time_s < 3.0:
            roll = 12.0
        elif 3.0 <= time_s < 3.5:
            roll = -12.0
        elif 3.5 <= time_s < 4.0:
            pitch = 10.0
        elif 4.0 <= time_s < 4.5:
            pitch = -10.0
        elif 4.5 <= time_s < 7.0:
            yaw_rate = 1.0
        elif 8.5 <= time_s < 11.0:
            yaw_rate = -1.0
        if time_s >= 14.5:
            throttle = 0.0
        return roll, pitch, yaw_rate, throttle

    while vehicle.time_s < duration_s:
        time_s = vehicle.time_s
        sensor = vehicle.state().sensors
        if (
            not sensor_queue
            or sensor.timestamp_s != sensor_queue[-1][0]
        ):
            sensor_queue.append((sensor.timestamp_s, sensor))
        cutoff_s = time_s - delay_s
        while sensor_queue and sensor_queue[0][0] <= cutoff_s + 1e-9:
            _, delayed_sensor = sensor_queue.popleft()

        if time_s + 1e-9 >= next_control_time and delayed_sensor is not None:
            timestamp_ms = int(delayed_sensor.timestamp_s * 1000.0)
            dt = (
                0.01 if last_sensor_timestamp_ms is None else
                (timestamp_ms - last_sensor_timestamp_ms) * 0.001
            )
            if dt > 0.0:
                last_sensor_timestamp_ms = timestamp_ms
                setpoint = pilot_setpoint(time_s)
                commands = controller.update(delayed_sensor, setpoint, dt)
                pending_motors.append((time_s + delay_s, commands))
                if setpoint[3] > 0.01:
                    powered_ticks += 1
                    saturated_ticks += int(
                        any(value in (0, 1000) for value in commands)
                    )
                if 2.5 <= time_s < 3.0:
                    positive_roll_differential = (
                        positive_roll_differential or
                        commands[0] + commands[3] >
                        commands[1] + commands[2] + 5
                    )
                if 4.0 <= time_s < 4.5:
                    negative_pitch_differential = (
                        negative_pitch_differential or
                        commands[0] + commands[1] <
                        commands[2] + commands[3] - 5
                    )
                if time_s >= 14.5:
                    zero_throttle_cutout = (
                        zero_throttle_cutout and commands == (0, 0, 0, 0)
                    ) if zero_throttle_cutout else commands == (0, 0, 0, 0)
                next_control_time += period_s

        while pending_motors and pending_motors[0][0] <= time_s + 1e-9:
            applied_motors = pending_motors.popleft()[1]
        disturbance = (
            (0.002, 0.0, 0.0)
            if 12.0 <= time_s < 12.5 else (0.0, 0.0, 0.0)
        )
        state = vehicle.step(
            applied_motors,
            disturbance_torque_body_nm=disturbance,
        )
        roll, pitch, yaw = state.physics.roll_pitch_yaw_rad
        max_roll = max(max_roll, abs(math.degrees(roll)))
        max_pitch = max(max_pitch, abs(math.degrees(pitch)))
        if 12.0 <= time_s < 12.5:
            disturbance_peak = max(
                disturbance_peak, abs(math.degrees(roll)),
            )
        if 14.3 <= time_s < 14.5:
            recovery_rolls.append(abs(math.degrees(roll)))
        yaw_heading += (yaw - previous_yaw + math.pi) % (2.0 * math.pi) - math.pi
        previous_yaw = yaw
        if 4.5 <= time_s < 4.502:
            headings["yaw_start"] = yaw_heading
        elif 7.0 <= time_s < 7.002:
            headings["yaw_after_positive"] = yaw_heading
        elif 8.5 <= time_s < 8.502:
            headings["yaw_before_negative"] = yaw_heading
        elif 11.0 <= time_s < 11.002:
            headings["yaw_after_negative"] = yaw_heading
        if 14.4 <= time_s < 14.402:
            settled_attitude = (math.degrees(roll), math.degrees(pitch))

    return {
        "max_roll": max_roll,
        "max_pitch": max_pitch,
        "settled_attitude": settled_attitude,
        "positive_roll_differential": positive_roll_differential,
        "negative_pitch_differential": negative_pitch_differential,
        "positive_yaw_delta": (
            headings["yaw_after_positive"] - headings["yaw_start"]
        ),
        "negative_yaw_delta": (
            headings["yaw_after_negative"] - headings["yaw_before_negative"]
        ),
        "zero_throttle_cutout": zero_throttle_cutout,
        "disturbance_peak": disturbance_peak,
        "disturbance_recovery_roll": (
            sum(recovery_rolls) / len(recovery_rolls) if recovery_rolls else None
        ),
        "saturation_ratio": (
            saturated_ticks / powered_ticks if powered_ticks else 0.0
        ),
    }


def run_delayed_hover_acceptance(period_s, delay_s):
    vehicle = VirtualQuadcopter(
        fixed_timestep_s=0.001,
        sensor_sample_rate_hz=100,
    )
    if not vehicle.arm():
        raise AssertionError("virtual vehicle did not arm")
    controller = FirmwareHilLoopMirror()
    sensor_queue = deque([(0.0, vehicle.state().sensors)])
    delayed_sensor = None
    pending_motors = deque()
    applied_motors = (0, 0, 0, 0)
    next_control_time = delay_s
    last_sensor_timestamp_ms = None
    altitude_reference_pa = None
    altitude_estimate_m = 0.0
    vertical_velocity_estimate_mps = 0.0
    final_states = []
    max_tilt = 0.0
    duration_s = 8.0

    while vehicle.time_s < duration_s:
        time_s = vehicle.time_s
        sensor = vehicle.state().sensors
        if (
            not sensor_queue
            or sensor.timestamp_s != sensor_queue[-1][0]
        ):
            sensor_queue.append((sensor.timestamp_s, sensor))
        cutoff_s = time_s - delay_s
        while sensor_queue and sensor_queue[0][0] <= cutoff_s + 1e-9:
            _, delayed_sensor = sensor_queue.popleft()

        if time_s + 1e-9 >= next_control_time and delayed_sensor is not None:
            timestamp_ms = int(delayed_sensor.timestamp_s * 1000.0)
            dt = (
                0.01 if last_sensor_timestamp_ms is None else
                (timestamp_ms - last_sensor_timestamp_ms) * 0.001
            )
            if dt > 0.0:
                last_sensor_timestamp_ms = timestamp_ms
                pressure_pa = delayed_sensor.barometric_pressure_pa
                if altitude_reference_pa is None:
                    altitude_reference_pa = pressure_pa
                    altitude_estimate_m = 0.0
                    vertical_velocity_estimate_mps = 0.0
                else:
                    measured_altitude_m = -8434.5 * math.log(
                        pressure_pa / altitude_reference_pa
                    )
                    measured_velocity_mps = (
                        measured_altitude_m - altitude_estimate_m
                    ) / dt
                    velocity_alpha = dt / (0.20 + dt)
                    altitude_estimate_m = measured_altitude_m
                    vertical_velocity_estimate_mps += velocity_alpha * (
                        measured_velocity_mps - vertical_velocity_estimate_mps
                    )
                throttle = max(
                    0.0,
                    min(
                        0.70,
                        0.395 + 0.045 * (0.3 - altitude_estimate_m)
                        - 0.050 * vertical_velocity_estimate_mps,
                    ),
                )
                commands = controller.update(
                    delayed_sensor, (0.0, 0.0, 0.0, throttle), dt,
                )
                pending_motors.append((time_s + delay_s, commands))
                next_control_time += period_s

        while pending_motors and pending_motors[0][0] <= time_s + 1e-9:
            applied_motors = pending_motors.popleft()[1]
        state = vehicle.step(applied_motors)
        roll, pitch, _ = state.physics.roll_pitch_yaw_rad
        max_tilt = max(
            max_tilt, abs(math.degrees(roll)), abs(math.degrees(pitch)),
        )
        if time_s >= duration_s - 0.25:
            final_states.append(
                (state.altitude_m, -state.physics.velocity_ned_m_s[2])
            )

    return {
        "altitude_m": sum(item[0] for item in final_states) / len(final_states),
        "vertical_speed_mps": (
            sum(item[1] for item in final_states) / len(final_states)
        ),
        "max_tilt_deg": max_tilt,
    }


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
    def test_delayed_firmware_loop_stays_stable_at_both_hil_rates(self):
        for period_s, delay_s in ((0.020, 0.020), (0.025, 0.030)):
            with self.subTest(period_s=period_s, delay_s=delay_s):
                result = run_delayed_firmware_loop(period_s, delay_s)
                self.assertLess(result["max_roll"], 25.0, result)
                self.assertLess(result["max_pitch"], 25.0, result)
                self.assertLess(
                    abs(result["settled_attitude"][0]), 2.5, result,
                )
                self.assertLess(
                    abs(result["settled_attitude"][1]), 2.5, result,
                )
                self.assertTrue(
                    result["positive_roll_differential"], result,
                )
                self.assertTrue(
                    result["negative_pitch_differential"], result,
                )
                self.assertGreater(result["positive_yaw_delta"], 0.05, result)
                self.assertLess(result["negative_yaw_delta"], -0.05, result)
                self.assertTrue(result["zero_throttle_cutout"], result)
                self.assertLess(
                    result["disturbance_recovery_roll"],
                    result["disturbance_peak"],
                    result,
                )

    def test_delayed_altitude_hold_meets_hil_hover_acceptance_limits(self):
        for period_s, delay_s in ((0.020, 0.020), (0.025, 0.030)):
            with self.subTest(period_s=period_s, delay_s=delay_s):
                result = run_delayed_hover_acceptance(period_s, delay_s)
                self.assertLessEqual(
                    abs(result["altitude_m"] - 0.3), 0.15, result,
                )
                self.assertLess(abs(result["vertical_speed_mps"]), 0.25, result)
                self.assertLess(result["max_tilt_deg"], 5.0, result)

    def test_frd_accel_sign_and_manual_closed_loop_remain_sensor_valid(self):
        vehicle = VirtualQuadcopter(sensor_sample_rate_hz=500)
        self.assertTrue(vehicle.arm())
        motors = (0, 0, 0, 0)

        class TestPid:
            def __init__(self, kp, ki, kd, output_min, output_max):
                self.kp = kp
                self.ki = ki
                self.kd = kd
                self.output_min = output_min
                self.output_max = output_max
                self.integral = 0.0
                self.previous = 0.0
                self.initialized = False

            def update(self, setpoint, measurement, dt):
                error = setpoint - measurement
                derivative = (
                    -(measurement - self.previous) / dt
                    if self.initialized else 0.0
                )
                candidate = self.integral + error * dt if self.ki else self.integral
                if self.ki:
                    candidate = max(
                        self.output_min / self.ki,
                        min(self.output_max / self.ki, candidate),
                    )
                raw = self.kp * error + self.ki * candidate + self.kd * derivative
                output = max(self.output_min, min(self.output_max, raw))
                if raw == output or (
                    raw > output and error < 0.0
                ) or (
                    raw < output and error > 0.0
                ):
                    self.integral = candidate
                self.previous = measurement
                self.initialized = True
                return output

        attitude_roll = TestPid(0.08, 0.0, 0.0, -3.0, 3.0)
        attitude_pitch = TestPid(0.08, 0.0, 0.0, -3.0, 3.0)
        rate_roll = TestPid(0.35, 0.08, 0.002, -1.0, 1.0)
        rate_pitch = TestPid(0.35, 0.08, 0.002, -1.0, 1.0)
        rate_yaw = TestPid(0.30, 0.05, 0.0, -1.0, 1.0)
        max_roll_deg = 0.0
        max_pitch_deg = 0.0

        for step in range(3000):
            state = vehicle.step(motors)
            sensor = state.sensors
            dt = 0.002
            t = step * dt

            if 1.0 <= t < 1.4:
                roll_setpoint = 10.0
                pitch_setpoint = 5.0
            elif 1.8 <= t < 2.2:
                roll_setpoint = -10.0
                pitch_setpoint = -5.0
            else:
                roll_setpoint = 0.0
                pitch_setpoint = 0.0

            ax, ay, az = sensor.accelerometer_frd_m_s2
            roll_accel = math.degrees(math.atan2(-ay, -az))
            pitch_accel = math.degrees(math.atan2(ax, math.hypot(ay, az)))
            desired_roll_rate = attitude_roll.update(
                roll_setpoint, roll_accel, dt,
            )
            desired_pitch_rate = attitude_pitch.update(
                pitch_setpoint, pitch_accel, dt,
            )
            gx, gy, gz = sensor.gyroscope_frd_rad_s
            roll_axis = rate_roll.update(desired_roll_rate, gx, dt)
            pitch_axis = rate_pitch.update(desired_pitch_rate, gy, dt)
            yaw_axis = rate_yaw.update(0.0, gz, dt)

            throttle = 0.41 if t < 2.0 else 0.50
            collective = round(throttle * 1000)
            mixed = (
                collective + 250 * (roll_axis + pitch_axis + yaw_axis),
                collective + 250 * (-roll_axis + pitch_axis - yaw_axis),
                collective + 250 * (-roll_axis - pitch_axis + yaw_axis),
                collective + 250 * (roll_axis - pitch_axis - yaw_axis),
            )
            span = max(mixed) - min(mixed)
            if span > 1000:
                mixed = tuple(
                    collective + (value - collective) * 1000 / span
                    for value in mixed
                )
            maximum = max(mixed)
            minimum = min(mixed)
            shift = maximum - 1000 if maximum > 1000 else (
                minimum if minimum < 0 else 0
            )
            mixed = tuple(value - shift for value in mixed)
            motors = tuple(max(0, min(1000, round(value))) for value in mixed)

            imu_packet = encode_virtual_imu(
                step,
                step * 2,
                VirtualImuMeasurement(
                    sensor.accelerometer_frd_m_s2,
                    sensor.gyroscope_frd_rad_s,
                    sensor.barometric_pressure_pa,
                ),
            )
            self.assertEqual(decode(imu_packet).packet_type, VIRTUAL_IMU)
            magnitude = math.sqrt(ax * ax + ay * ay + az * az)
            self.assertLess(magnitude, 40.0)
            self.assertTrue(math.isfinite(roll_accel))
            self.assertTrue(math.isfinite(pitch_accel))
            max_roll_deg = max(
                max_roll_deg,
                abs(math.degrees(state.physics.roll_pitch_yaw_rad[0])),
            )
            max_pitch_deg = max(
                max_pitch_deg,
                abs(math.degrees(state.physics.roll_pitch_yaw_rad[1])),
            )

        self.assertLess(max_roll_deg, 70.0)
        self.assertLess(max_pitch_deg, 30.0)
        self.assertGreater(state.altitude_m, 0.0)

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
        negative_yaw = mcu.mix_pilot(encode_pilot(
            4, 4, PilotSetpoint(
                roll_deg=0.0, pitch_deg=0.0, yaw_rate_rad_s=-1.0, throttle=0.5,
            )
        ))
        self.assertLess(negative_yaw[2], negative_yaw[3])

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
            sequence=2, client_timestamp_ms=133.0, throttle=0.50,
            roll=1.0, pitch=1.0, yaw=1.0, arm=True,
        ))
        setpoint = _web_controller_setpoint(command)
        pilot_packet = encode_pilot(1, 20, setpoint)
        motor_commands = mcu.mix_pilot(pilot_packet)
        self.assertTrue(all(value > 0 for value in motor_commands))
        self.assertGreater(len(set(motor_commands)), 1)

        state = None
        for _ in range(300):
            state = vehicle.step(motor_commands)
        self.assertIsNotNone(state)
        self.assertTrue(any(abs(value) > 0.001 for value in state.physics.roll_pitch_yaw_rad))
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
