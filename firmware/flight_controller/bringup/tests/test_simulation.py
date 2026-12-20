import json
import math
import tempfile
import unittest
from pathlib import Path

from simulation.esc import ESCStatus, VirtualESC
from simulation.motor import VirtualBLDCMotor
from simulation.parameters import (
    BatteryConfig,
    ESCConfig,
    PropellerConfig,
    SensorConfig,
    VehicleConfig,
)
from simulation.power import (
    VirtualBattery,
    VirtualPowerDistributionBoard,
    VirtualRegulator,
)
from simulation.propeller import VirtualPropeller
from simulation.replay import (
    encode_replay_step,
    replay_file,
    write_replay_header,
)
from simulation.rigid_body import GRAVITY_M_S2, RigidBody
from simulation.sensors import VirtualIMU
from simulation.vehicle import VirtualQuadcopter


class ElectricalModelTests(unittest.TestCase):
    def test_non_finite_model_parameters_are_rejected(self):
        with self.assertRaises(ValueError):
            VehicleConfig(mass_kg=float("nan"))

    def test_battery_voltage_sags_and_energy_tracks_load(self):
        battery = VirtualBattery(BatteryConfig(internal_resistance_ohm=0.05))
        unloaded_voltage = battery.voltage_v
        loaded = battery.update(20.0, 1.0)
        self.assertAlmostEqual(loaded.voltage_v, unloaded_voltage - 1.0, places=6)
        self.assertGreater(loaded.energy_consumed_wh, 0.0)
        self.assertLess(loaded.state_of_charge, 1.0)

    def test_battery_depletes_and_reports_critical_cell_voltage(self):
        battery = VirtualBattery(BatteryConfig(capacity_ah=0.01), initial_charge=0.01)
        state = battery.update(10.0, 60.0)
        self.assertEqual(state.state_of_charge, 0.0)
        self.assertTrue(state.critical_voltage)

    def test_power_distribution_and_regulator_obey_power_relations(self):
        regulator = VirtualRegulator()
        state = regulator.update(16.0, 0.2, 0.01)
        expected_input = 5.0 * 0.2 / (16.0 * 0.88)
        self.assertAlmostEqual(state.input_current_a, expected_input)
        self.assertAlmostEqual(
            state.power_loss_w,
            5.0 * 0.2 * (1.0 / 0.88 - 1.0),
        )
        self.assertFalse(state.current_limited)
        self.assertTrue(regulator.update(16.0, 1.0, 0.01).current_limited)
        unpowered = regulator.update(0.0, 0.2, 0.01)
        self.assertEqual(unpowered.output_current_a, 0.0)
        self.assertTrue(unpowered.current_limited)

        pdb = VirtualPowerDistributionBoard(branch_resistance_ohm=0.01)
        distribution = pdb.distribute(16.0, (1.0, 2.0, 3.0, 4.0), 0.5)
        self.assertEqual(distribution.total_current_a, 10.5)
        self.assertAlmostEqual(distribution.esc_branch_voltages_v[3], 15.96)
        self.assertAlmostEqual(distribution.pdb_loss_w, 0.3025)
        self.assertAlmostEqual(distribution.total_power_w, 168.0)


class PropulsionModelTests(unittest.TestCase):
    def test_esc_is_disarmed_by_default_requires_arm_and_times_out(self):
        esc = VirtualESC(ESCConfig(command_timeout_s=0.1, throttle_slew_per_s=10.0))
        self.assertEqual(esc.status, ESCStatus.DISARMED)
        with self.assertRaises(RuntimeError):
            esc.set_command(500, 0.0)
        self.assertTrue(esc.arm(0.0))
        esc.set_command(500, 0.0)
        running = esc.update(0.05, 0.05, 2.0, 15.0)
        self.assertEqual(running.status, ESCStatus.ARMED)
        self.assertGreater(running.duty_cycle, 0)
        stale = esc.update(0.11, 0.06, 2.0, 15.0)
        self.assertEqual(stale.status, ESCStatus.FAILSAFE)
        self.assertEqual(stale.command, 0)
        self.assertEqual(stale.duty_cycle, 0.0)

    def test_esc_emergency_stop_latches_until_explicit_reset(self):
        esc = VirtualESC()
        esc.arm(0.0)
        esc.emergency_stop()
        self.assertFalse(esc.arm(0.1))
        self.assertEqual(esc.status, ESCStatus.ESTOP)
        esc.reset_estop()
        self.assertEqual(esc.status, ESCStatus.DISARMED)
        self.assertTrue(esc.arm(0.2))
        esc.disarm()
        self.assertEqual(esc.update(0.21, 0.01, 2.0, 15.0).duty_cycle, 0.0)

    def test_motor_current_and_rpm_emerge_from_electrical_mechanical_model(self):
        motor = VirtualBLDCMotor()
        initial = motor.update(0.0, 16.0, 0.0, 0.002)
        powered = motor.update(0.25, 16.0, 0.01, 0.002)
        self.assertGreater(powered.winding_current_a, initial.winding_current_a)
        self.assertGreater(powered.current_a, initial.current_a)
        self.assertAlmostEqual(
            powered.electrical_power_w,
            powered.voltage_v * powered.winding_current_a,
        )
        self.assertGreater(powered.electromagnetic_torque_nm, 0)
        self.assertGreater(powered.rpm, 0)
        self.assertLessEqual(powered.current_a, motor.config.max_current_a)
        self.assertGreaterEqual(powered.efficiency, 0.0)
        self.assertLessEqual(powered.efficiency, 1.0)

    def test_propeller_thrust_scales_with_speed_squared_and_density(self):
        propeller = VirtualPropeller(PropellerConfig())
        speed = 400.0
        base = propeller.thrust_n(speed, 1.2)
        self.assertAlmostEqual(propeller.thrust_n(speed * 2, 1.2), base * 4)
        self.assertAlmostEqual(propeller.thrust_n(speed, 1.8), base * 1.5)
        self.assertLess(propeller.thrust_n(speed, 1.2, 20.0), base)
        self.assertGreater(propeller.reaction_torque_nm(speed, 1.2), 0)


class FlightPhysicsTests(unittest.TestCase):
    def test_axial_inflow_uses_body_z_not_horizontal_velocity(self):
        vehicle = VirtualQuadcopter()
        axial_values = []
        originals = [prop.thrust_n for prop in vehicle.props]

        def recording_thrust(prop_index):
            def wrapped(speed_rad_s, air_density, axial_velocity_m_s=0.0):
                axial_values.append((prop_index, axial_velocity_m_s))
                return originals[prop_index](speed_rad_s, air_density, axial_velocity_m_s)
            return wrapped

        for index, prop in enumerate(vehicle.props):
            prop.thrust_n = recording_thrust(index)

        vehicle.physics.velocity = (10.0, 0.0, 0.0)
        vehicle.step((500, 500, 500, 500))
        horizontal_axial = [value for _, value in axial_values]

        axial_values.clear()
        vehicle.physics.velocity = (0.0, 0.0, -5.0)
        vehicle.step((500, 500, 500, 500))
        vertical_axial = [value for _, value in axial_values]

        self.assertTrue(horizontal_axial)
        self.assertTrue(vertical_axial)
        self.assertTrue(all(abs(value) == 0.0 for value in horizontal_axial))
        self.assertTrue(all(value == -5.0 for value in vertical_axial))

    def test_ground_truth_and_sensor_measurements_are_separate(self):
        state = VirtualQuadcopter(sensor_sample_rate_hz=100.0).state().to_dict()
        self.assertIn("ground_truth", state)
        self.assertIn("sensor_measurements", state)
        self.assertAlmostEqual(
            state["ground_truth"]["altitude_m"],
            state["sensor_measurements"]["barometric_altitude_m"],
            delta=0.1,
        )
        self.assertEqual(state["sensor_measurements"]["sample_rate_hz"], 100.0)

    def test_barometer_pressure_is_generated_from_simulated_position(self):
        vehicle = VirtualQuadcopter(
            sensor_config=SensorConfig(
                barometer_time_constant_s=0.0,
                barometer_pressure_lsb_pa=0.01,
            ),
            sensor_sample_rate_hz=100.0,
        )
        vehicle.physics.position = (0.0, 0.0, -1.0)
        for _ in range(5):
            state = vehicle.step()

        payload = state.to_dict()
        truth = payload["ground_truth"]
        measurements = payload["sensor_measurements"]
        expected_pressure = 101_325.0 * math.exp(
            -truth["altitude_m"] / 8434.5
        )
        self.assertGreater(truth["altitude_m"], 0.99)
        self.assertLess(measurements["barometric_pressure_pa"], 101_325.0)
        self.assertAlmostEqual(
            measurements["barometric_pressure_pa"], expected_pressure, places=2
        )
        self.assertAlmostEqual(
            measurements["barometric_altitude_m"], truth["altitude_m"], places=2
        )

    def test_recorded_motor_timeline_replays_deterministically(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            recording = root / "flight.jsonl"
            with recording.open("w", encoding="utf-8") as stream:
                write_replay_header(stream, 0.002, sensor_sample_rate_hz=100.0)
                stream.write(encode_replay_step(0, 0.002, True, (300, 300, 300, 300)))
                stream.write(encode_replay_step(1, 0.004, True, None))
                stream.write(encode_replay_step(2, 0.006, False, None))

            first_output = root / "first.csv"
            second_output = root / "second.csv"
            first_count, first_state = replay_file(recording, first_output)
            second_count, second_state = replay_file(recording, second_output)

            self.assertEqual(first_count, 3)
            self.assertEqual(second_count, 3)
            self.assertEqual(first_state, second_state)
            self.assertEqual(first_output.read_bytes(), second_output.read_bytes())

    def test_replay_rejects_nonsequential_steps(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            recording = root / "invalid.jsonl"
            with recording.open("w", encoding="utf-8") as stream:
                write_replay_header(stream, 0.002)
                stream.write(encode_replay_step(1, 0.002, False, None))
            with self.assertRaisesRegex(ValueError, "sequential"):
                replay_file(recording, root / "output.csv")

    def test_replay_rejects_noninteger_step_indices(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            recording = root / "invalid.jsonl"
            with recording.open("w", encoding="utf-8") as stream:
                write_replay_header(stream, 0.002)
                stream.write(
                    '{"type":"step","index":0.0,"timestamp_s":0.002,'
                    '"armed":false,"motor_commands":null}\n'
                )
            with self.assertRaisesRegex(ValueError, "sequential"):
                replay_file(recording, root / "output.csv")
        with self.assertRaisesRegex(ValueError, "nonnegative integer"):
            encode_replay_step(0.0, 0.002, False, None)

    def test_gravity_ground_contact_and_hover_equilibrium(self):
        config = VehicleConfig()
        body = RigidBody(config)
        empty = (0.0, 0.0, 0.0, 0.0)
        directions = (-1, 1, -1, 1)
        inertias = (2e-5, 2e-5, 2e-5, 2e-5)
        state = body.step(empty, empty, empty, directions, inertias, 0.01)
        self.assertTrue(state.on_ground)
        self.assertEqual(state.position_ned_m[2], 0.0)

        body.position = (0.0, 0.0, -1.0)
        hover_per_motor = config.mass_kg * GRAVITY_M_S2 / 4.0
        thrusts = (hover_per_motor,) * 4
        for _ in range(100):
            state = body.step(thrusts, empty, empty, directions, inertias, 0.01)
        self.assertAlmostEqual(state.position_ned_m[2], -1.0, places=6)
        self.assertAlmostEqual(state.velocity_ned_m_s[2], 0.0, places=6)

    def test_takeoff_and_quad_x_torque_signs_match_frd_geometry(self):
        body = RigidBody(VehicleConfig(linear_drag_n_per_m_s=0))
        directions = (-1, 1, -1, 1)
        inertias = (2e-5,) * 4
        no_torque = (0.0,) * 4
        thrust = (2.0, 2.0, 2.0, 2.0)
        takeoff = body.step(thrust, no_torque, no_torque, directions, inertias, 0.01)
        self.assertLess(takeoff.position_ned_m[2], 0.0)

        left_heavy = RigidBody()
        roll_thrusts = (3.0, 1.0, 1.0, 3.0)
        rolled = left_heavy.step(
            roll_thrusts, no_torque, no_torque, directions, inertias, 0.01
        )
        self.assertGreater(rolled.angular_rate_frd_rad_s[0], 0.0)

        front_heavy = RigidBody()
        pitch_thrusts = (3.0, 3.0, 1.0, 1.0)
        pitched = front_heavy.step(
            pitch_thrusts, no_torque, no_torque, directions, inertias, 0.01
        )
        self.assertGreater(pitched.angular_rate_frd_rad_s[1], 0.0)

        yaw_body = RigidBody()
        yawed = yaw_body.step(
            thrust, (0.0, 0.2, 0.0, 0.2), no_torque,
            directions, inertias, 0.01,
        )
        self.assertGreater(yawed.angular_rate_frd_rad_s[2], 0.0)

    def test_virtual_imu_measures_specific_force_and_quantizes(self):
        imu = VirtualIMU(
            SensorConfig(
                accel_lsb_m_s2=0.01,
                gyro_lsb_rad_s=0.001,
                barometer_time_constant_s=0,
            ),
            sample_rate_hz=100.0,
        )
        sample = imu.update(
            0.01, 0.01, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, -2.0),
        )
        self.assertAlmostEqual(sample.accelerometer_frd_m_s2[2], -9.81, places=2)
        self.assertAlmostEqual(sample.barometric_altitude_m, 2.0, delta=0.01)
        self.assertEqual(sample.sample_rate_hz, 100.0)
        self.assertEqual(sample.gyroscope_frd_rad_s, (0.0, 0.0, 0.0))

    def test_virtual_imu_frd_tilt_signs_match_body_axes(self):
        half_angle = math.radians(10.0) / 2.0
        cosine = math.cos(half_angle)
        sine = math.sin(half_angle)
        orientations = (
            ((cosine, sine, 0.0, 0.0), "roll"),
            ((cosine, 0.0, sine, 0.0), "pitch"),
        )

        for index, (quaternion, axis) in enumerate(orientations):
            with self.subTest(axis=axis):
                imu = VirtualIMU(
                    SensorConfig(barometer_time_constant_s=0.0),
                    sample_rate_hz=100.0,
                )
                sample = imu.update(
                    0.01,
                    0.01,
                    (0.0, 0.0, 0.0),
                    (0.0, 0.0, 0.0),
                    quaternion,
                    (0.0, 0.0, 0.0),
                )
                ax, ay, az = sample.accelerometer_frd_m_s2
                self.assertLess(az, 0.0)
                if axis == "roll":
                    self.assertLess(ay, 0.0)
                else:
                    self.assertGreater(ax, 0.0)

    def test_virtual_imu_applies_scale_factor_and_axis_misalignment(self):
        imu = VirtualIMU(
            SensorConfig(
                accel_scale_factor=(2.0, 1.0, 1.0),
                gyro_scale_factor=(2.0, 1.0, 1.0),
                accel_axis_misalignment=(
                    (1.0, 0.5, 0.0),
                    (0.0, 1.0, 0.0),
                    (0.0, 0.0, 1.0),
                ),
                gyro_axis_misalignment=(
                    (1.0, 0.5, 0.0),
                    (0.0, 1.0, 0.0),
                    (0.0, 0.0, 1.0),
                ),
                barometer_time_constant_s=0,
            ),
            sample_rate_hz=100.0,
        )
        sample = imu.update(
            0.01,
            0.01,
            (1.0, 0.0, GRAVITY_M_S2),
            (1.0, 2.0, 3.0),
            (1.0, 0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0),
        )
        self.assertEqual(sample.accelerometer_frd_m_s2, (2.0, 0.0, 0.0))
        self.assertEqual(sample.gyroscope_frd_rad_s, (3.0, 2.0, 3.0))

    def test_virtual_imu_bias_drift_and_noise_are_configurable(self):
        timestamp_s = 1.0 / (4.0 * 17.0)
        imu = VirtualIMU(
            SensorConfig(
                accel_bias_m_s2=(0.1, 0.0, 0.0),
                gyro_bias_rad_s=(0.0, 0.1, 0.0),
                accel_bias_drift_m_s2_per_s=(1.0, 0.0, 0.0),
                gyro_bias_drift_rad_s_per_s=(0.0, 2.0, 0.0),
                accel_noise_amplitude_m_s2=0.2,
                barometer_time_constant_s=0,
            ),
            sample_rate_hz=100.0,
        )
        sample = imu.update(
            timestamp_s,
            0.01,
            (0.0, 0.0, GRAVITY_M_S2),
            (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0),
        )
        self.assertAlmostEqual(sample.accelerometer_frd_m_s2[0], 0.31, places=6)
        self.assertAlmostEqual(sample.gyroscope_frd_rad_s[1], 0.12, places=6)

    def test_virtual_imu_saturates_accelerometer_and_gyroscope_ranges(self):
        imu = VirtualIMU(
            SensorConfig(
                accel_range_m_s2=2.0,
                gyro_range_rad_s=1.0,
                barometer_time_constant_s=0,
            ),
            sample_rate_hz=100.0,
        )
        sample = imu.update(
            0.01,
            0.01,
            (10.0, 0.0, GRAVITY_M_S2),
            (0.0, 0.0, 3.0),
            (1.0, 0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0),
        )
        self.assertEqual(sample.accelerometer_frd_m_s2, (2.0, 0.0, 0.0))
        self.assertEqual(sample.gyroscope_frd_rad_s, (0.0, 0.0, 1.0))

    def test_virtual_imu_returns_samples_after_configured_measurement_delay(self):
        imu = VirtualIMU(
            SensorConfig(measurement_delay_s=0.02, barometer_time_constant_s=0),
            sample_rate_hz=50.0,
        )
        initial = imu.update(
            0.0, 0.02, (0.0, 0.0, GRAVITY_M_S2), (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0),
        )
        imu.update(
            0.02, 0.02, (0.0, 0.0, GRAVITY_M_S2), (1.0, 0.0, 0.0),
            (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0),
        )
        delayed = imu.update(
            0.04, 0.02, (0.0, 0.0, GRAVITY_M_S2), (2.0, 0.0, 0.0),
            (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0),
        )
        self.assertEqual(initial.timestamp_s, 0.0)
        self.assertEqual(delayed.timestamp_s, 0.02)
        self.assertEqual(delayed.gyroscope_frd_rad_s, (1.0, 0.0, 0.0))

    def test_virtual_imu_rejects_delay_that_exceeds_bounded_queue_capacity(self):
        with self.assertRaises(ValueError):
            VirtualIMU(
                SensorConfig(measurement_delay_s=1.0),
                sample_rate_hz=1000.0,
            )

    def test_virtual_imu_rejects_repeated_or_out_of_order_timestamps(self):
        imu = VirtualIMU(sample_rate_hz=100.0)
        imu.update(
            0.01, 0.01, (0.0, 0.0, GRAVITY_M_S2), (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0),
        )
        with self.assertRaises(ValueError):
            imu.update(
                0.01, 0.01, (0.0, 0.0, GRAVITY_M_S2), (0.0, 0.0, 0.0),
                (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0),
            )

    def test_complete_vehicle_is_disarmed_until_explicit_arm_and_exports_simulation_state(self):
        vehicle = VirtualQuadcopter()
        before = vehicle.step((250, 250, 250, 250))
        self.assertTrue(all(esc.status is ESCStatus.DISARMED for esc in before.escs))
        with self.assertRaises(ValueError):
            vehicle.step((0, 1, 2))
        self.assertTrue(vehicle.arm())
        initial_charge = vehicle.battery_state.state_of_charge
        state = vehicle.state()
        for _ in range(300):
            state = vehicle.step((100, 100, 100, 100))
        self.assertGreater(state.motors[0].rpm, 0)
        self.assertGreater(state.battery.current_a, 0)
        self.assertLess(state.battery.state_of_charge, initial_charge)
        self.assertTrue(state.to_dict()["simulated"])
        self.assertEqual(len(state.to_dict()["motors"]), 4)
        self.assertTrue(all(math.isfinite(value) for value in state.physics.position_ned_m))

    def test_default_motor_propeller_map_is_monotonic_without_steady_current_limit(self):
        outputs = []
        for command in range(100, 901, 100):
            vehicle = VirtualQuadcopter()
            self.assertTrue(vehicle.arm())
            for _ in range(1000):
                state = vehicle.step((command,) * 4)
            motor = state.motors[0]
            self.assertEqual(state.escs[0].status, ESCStatus.ARMED)
            self.assertLess(motor.winding_current_a, vehicle.motors_model[0].config.max_current_a)
            outputs.append((
                motor.rpm,
                state.thrusts_n[0],
                state.propeller_torques_nm[0],
            ))

        for column in zip(*outputs):
            self.assertTrue(all(right > left for left, right in zip(column, column[1:])))

    def test_default_quad_x_rotor_layout_produces_each_axis_response(self):
        cases = (
            ((550, 450, 550, 450), 2),
            ((450, 550, 450, 550), 2),
            ((550, 450, 450, 550), 0),
            ((450, 550, 550, 450), 0),
            ((550, 550, 450, 450), 1),
            ((450, 450, 550, 550), 1),
        )
        states = []
        for commands, axis in cases:
            vehicle = VirtualQuadcopter()
            self.assertTrue(vehicle.arm())
            for _ in range(1000):
                state = vehicle.step(commands)
            rate = state.physics.angular_rate_frd_rad_s[axis]
            attitude = state.physics.roll_pitch_yaw_rad[axis]
            states.append((commands, rate, attitude, state))

        for axis, positive, negative in (
            (2, states[0], states[1]),
            (0, states[2], states[3]),
            (1, states[4], states[5]),
        ):
            self.assertGreater(positive[1], 0.0)
            self.assertLess(negative[1], 0.0)
            self.assertNotEqual(positive[2], 0.0)
            self.assertNotEqual(negative[2], 0.0)
            if axis == 2:
                self.assertGreater(positive[2], 0.0)
                self.assertLess(negative[2], 0.0)
            self.assertNotEqual(
                tuple(motor.speed_rad_s for motor in positive[3].motors),
                tuple(motor.speed_rad_s for motor in negative[3].motors),
            )

    def test_vehicle_estop_cannot_be_armed_before_reset(self):
        vehicle = VirtualQuadcopter()
        vehicle.emergency_stop()
        self.assertFalse(vehicle.arm())
        self.assertFalse(vehicle.armed)
        self.assertTrue(all(esc.status is ESCStatus.ESTOP for esc in vehicle.escs_model))
        vehicle.reset_emergency_stop()
        self.assertTrue(vehicle.arm())
        vehicle.disarm()
        self.assertFalse(vehicle._arm_requested)

    def test_vehicle_command_timeout_cuts_esc_power_but_rotors_coast(self):
        vehicle = VirtualQuadcopter()
        vehicle.step()
        self.assertTrue(vehicle.arm())
        for _ in range(10):
            state = vehicle.step((250, 250, 250, 250))
        rpm_before_timeout = state.motors[0].rpm
        self.assertGreater(rpm_before_timeout, 0)
        for _ in range(200):
            state = vehicle.step()
            if state.escs[0].status is ESCStatus.FAILSAFE:
                break
        self.assertEqual(state.escs[0].status, ESCStatus.FAILSAFE)
        self.assertEqual(state.escs[0].duty_cycle, 0.0)
        rpm_at_cut = state.motors[0].rpm
        self.assertGreater(rpm_at_cut, 0.0)
        self.assertGreater(rpm_at_cut, rpm_before_timeout)
        for _ in range(100):
            state = vehicle.step()
        self.assertLess(state.motors[0].rpm, rpm_at_cut)

    def test_virtual_vehicle_accepts_a_bounded_external_disturbance_wrench(self):
        baseline = VirtualQuadcopter()
        disturbed = VirtualQuadcopter()
        self.assertTrue(baseline.arm())
        self.assertTrue(disturbed.arm())
        baseline_state = baseline.step((100, 100, 100, 100))
        disturbed_state = disturbed.step(
            (100, 100, 100, 100),
            disturbance_torque_body_nm=(0.002, 0.0, 0.0),
        )
        self.assertNotEqual(
            baseline_state.physics.angular_rate_frd_rad_s,
            disturbed_state.physics.angular_rate_frd_rad_s,
        )
        with self.assertRaisesRegex(ValueError, "disturbance wrench"):
            disturbed.step(
                (100, 100, 100, 100),
                disturbance_force_ned_n=(float("nan"), 0.0, 0.0),
            )

    def test_identical_inputs_produce_deterministic_vehicle_state(self):
        vehicles = (VirtualQuadcopter(), VirtualQuadcopter())
        for vehicle in vehicles:
            vehicle.step()
            self.assertTrue(vehicle.arm())
        for command in ((100, 100, 100, 100), (120, 110, 110, 120)) * 20:
            states = [vehicle.step(command) for vehicle in vehicles]
            self.assertEqual(states[0], states[1])
        json.dumps(states[0].to_dict(), allow_nan=False)


if __name__ == "__main__":
    unittest.main()
