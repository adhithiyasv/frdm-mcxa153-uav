from __future__ import annotations

from dataclasses import dataclass, replace
import math
from typing import Any, Sequence

from .esc import ESCState, ESCStatus, VirtualESC
from .motor import MotorState, VirtualBLDCMotor
from .parameters import (
    BatteryConfig,
    ESCConfig,
    MotorConfig,
    PropellerConfig,
    RegulatorConfig,
    SensorConfig,
    VehicleConfig,
)
from .power import (
    BatteryState,
    PowerDistributionState,
    RegulatorState,
    VirtualBattery,
    VirtualPowerDistributionBoard,
    VirtualRegulator,
)
from .propeller import VirtualPropeller
from .rigid_body import RigidBody, RigidBodyState
from .sensors import VirtualIMU, VirtualSensorSample

MOTOR_SPIN_DIRECTIONS = (-1, 1, -1, 1)


@dataclass(frozen=True)
class VehicleState:
    timestamp_s: float
    physics: RigidBodyState
    sensors: VirtualSensorSample
    escs: tuple[ESCState, ...]
    motors: tuple[MotorState, ...]
    thrusts_n: tuple[float, ...]
    propeller_torques_nm: tuple[float, ...]
    battery: BatteryState
    power_distribution: PowerDistributionState
    regulator: RegulatorState

    @property
    def altitude_m(self) -> float:
        return max(0.0, -self.physics.position_ned_m[2])

    def to_dict(self) -> dict[str, Any]:
        roll, pitch, yaw = self.physics.roll_pitch_yaw_rad
        return {
            "simulated": True,
            "timestamp_s": self.timestamp_s,
            "ground_truth": {
                "position_ned_m": list(self.physics.position_ned_m),
                "velocity_ned_m_s": list(self.physics.velocity_ned_m_s),
                "acceleration_ned_m_s2": list(
                    self.physics.acceleration_ned_m_s2
                ),
                "attitude_deg": [
                    math.degrees(roll), math.degrees(pitch), math.degrees(yaw)
                ],
                "angular_rate_frd_rad_s": list(
                    self.physics.angular_rate_frd_rad_s
                ),
                "altitude_m": self.altitude_m,
                "on_ground": self.physics.on_ground,
            },
            "position_ned_m": list(self.physics.position_ned_m),
            "velocity_ned_m_s": list(self.physics.velocity_ned_m_s),
            "acceleration_ned_m_s2": list(self.physics.acceleration_ned_m_s2),
            "attitude_deg": [
                math.degrees(roll), math.degrees(pitch), math.degrees(yaw)
            ],
            "angular_rate_rad_s": list(self.physics.angular_rate_frd_rad_s),
            "altitude_m": self.altitude_m,
            "on_ground": self.physics.on_ground,
            "motors": [
                {
                    "command": esc.command,
                    "status": esc.status.value,
                    "duty_cycle": esc.duty_cycle,
                    "target_rpm": esc.target_rpm,
                    "rpm": motor.rpm,
                    "current_a": motor.current_a,
                    "winding_current_a": motor.winding_current_a,
                    "voltage_v": esc.voltage_v,
                    "power_w": motor.electrical_power_w,
                    "temperature_c": motor.winding_temperature_c,
                    "thrust_n": self.thrusts_n[index],
                    "propeller_torque_nm": self.propeller_torques_nm[index],
                }
                for index, (esc, motor) in enumerate(zip(self.escs, self.motors))
            ],
            "battery": {
                "voltage_v": self.battery.voltage_v,
                "current_a": self.battery.current_a,
                "power_w": self.battery.power_w,
                "state_of_charge": self.battery.state_of_charge,
                "energy_consumed_wh": self.battery.energy_consumed_wh,
                "temperature_c": self.battery.temperature_c,
                "low_voltage_warning": self.battery.low_voltage_warning,
                "critical_voltage": self.battery.critical_voltage,
            },
            "pdb": {
                "total_current_a": self.power_distribution.total_current_a,
                "total_power_w": self.power_distribution.total_power_w,
                "loss_w": self.power_distribution.pdb_loss_w,
                "branch_voltages_v": list(
                    self.power_distribution.esc_branch_voltages_v
                ),
            },
            "regulator": {
                "input_voltage_v": self.regulator.input_voltage_v,
                "output_voltage_v": self.regulator.output_voltage_v,
                "output_current_a": self.regulator.output_current_a,
                "power_loss_w": self.regulator.power_loss_w,
                "temperature_c": self.regulator.temperature_c,
                "current_limited": self.regulator.current_limited,
            },
            "sensor_measurements": {
                "accelerometer_frd_m_s2": list(
                    self.sensors.accelerometer_frd_m_s2
                ),
                "gyroscope_frd_rad_s": list(self.sensors.gyroscope_frd_rad_s),
                "barometric_pressure_pa": self.sensors.barometric_pressure_pa,
                "barometric_altitude_m": self.sensors.barometric_altitude_m,
                "sample_rate_hz": self.sensors.sample_rate_hz,
            },
            "sensors": {
                "accelerometer_frd_m_s2": list(
                    self.sensors.accelerometer_frd_m_s2
                ),
                "gyroscope_frd_rad_s": list(self.sensors.gyroscope_frd_rad_s),
                "barometric_pressure_pa": self.sensors.barometric_pressure_pa,
                "barometric_altitude_m": self.sensors.barometric_altitude_m,
                "sample_rate_hz": self.sensors.sample_rate_hz,
            },
        }


class VirtualQuadcopter:
    """Deterministic system-level model; no physical motor outputs are generated."""

    def __init__(
        self,
        vehicle_config: VehicleConfig = VehicleConfig(),
        battery_config: BatteryConfig = BatteryConfig(),
        motor_config: MotorConfig = MotorConfig(),
        esc_config: ESCConfig = ESCConfig(),
        regulator_config: RegulatorConfig = RegulatorConfig(),
        sensor_config: SensorConfig = SensorConfig(),
        propeller_configs: tuple[PropellerConfig, ...] | None = None,
        fixed_timestep_s: float = 0.002,
        initial_battery_charge: float = 1.0,
        sensor_sample_rate_hz: float = 200.0,
    ):
        if not math.isfinite(fixed_timestep_s) or not 0 < fixed_timestep_s <= 0.01:
            raise ValueError("fixed timestep must be in (0, 0.01] seconds")
        if propeller_configs is None:
            propeller_configs = tuple(
                PropellerConfig(spin_direction=direction)
                for direction in MOTOR_SPIN_DIRECTIONS
            )
        if len(propeller_configs) != 4:
            raise ValueError("quadrotor requires exactly four propeller configurations")

        self.config = vehicle_config
        self.fixed_timestep_s = fixed_timestep_s
        self.time_s = 0.0
        self.physics = RigidBody(vehicle_config)
        self.battery_model = VirtualBattery(battery_config, initial_battery_charge)
        self.regulator_model = VirtualRegulator(regulator_config)
        self.pdb_model = VirtualPowerDistributionBoard()
        self.motors_model = [
            VirtualBLDCMotor(motor_config) for _ in range(4)
        ]
        self.props = [VirtualPropeller(config) for config in propeller_configs]
        self.escs_model = [
            VirtualESC(esc_config, motor_config.max_rpm) for _ in range(4)
        ]
        self.imu = VirtualIMU(
            sensor_config, sample_rate_hz=sensor_sample_rate_hz
        )
        self._arm_requested = False
        self._emergency_stop_latched = False
        self._motor_states: tuple[MotorState, ...] = tuple(
            self._zero_motor_state() for _ in range(4)
        )
        self._esc_states: tuple[ESCState, ...] = tuple(
            esc.update(0.0, fixed_timestep_s, 0.0, self.battery_model.voltage_v)
            for esc in self.escs_model
        )
        self._thrusts_n = (0.0, 0.0, 0.0, 0.0)
        self._prop_torques_nm = (0.0, 0.0, 0.0, 0.0)
        self.regulator_state = self.regulator_model.update(
            self.battery_model.voltage_v, 0.15, fixed_timestep_s
        )
        self.pdb_state = self.pdb_model.distribute(
            self.battery_model.voltage_v, (0.0, 0.0, 0.0, 0.0),
            self.regulator_state.input_current_a,
        )
        self.battery_state = self.battery_model.update(
            self.pdb_state.total_current_a, fixed_timestep_s
        )
        self._sensor_state = self.imu.update(
            0.0, fixed_timestep_s, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0),
        )

    @property
    def armed(self) -> bool:
        return self._arm_requested

    @property
    def emergency_stop_latched(self) -> bool:
        return self._emergency_stop_latched

    def arm(self) -> bool:
        if self._emergency_stop_latched or self.battery_state.critical_voltage:
            return False
        for esc in self.escs_model:
            if esc.status is ESCStatus.DISARMED and not esc.arm(self.time_s):
                return False
        armed = all(esc.status is ESCStatus.ARMED for esc in self.escs_model)
        self._arm_requested = armed
        return armed

    def disarm(self) -> None:
        self._arm_requested = False
        for esc in self.escs_model:
            esc.disarm()

    def emergency_stop(self) -> None:
        self._emergency_stop_latched = True
        self._arm_requested = False
        for esc in self.escs_model:
            esc.emergency_stop()

    def reset_emergency_stop(self) -> None:
        self._emergency_stop_latched = False
        for esc in self.escs_model:
            esc.reset_estop()

    def step(
        self,
        motor_commands: Sequence[int] | None = None,
        *,
        disturbance_force_ned_n: tuple[float, float, float] = (0.0, 0.0, 0.0),
        disturbance_torque_body_nm: tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> VehicleState:
        if motor_commands is not None:
            if len(motor_commands) != 4:
                raise ValueError("quadrotor requires exactly four motor commands")
            for command in motor_commands:
                if isinstance(command, bool) or not isinstance(command, int) or not 0 <= command <= 1000:
                    raise ValueError("motor commands must be integers in [0, 1000]")
            if self._arm_requested:
                for esc, command in zip(self.escs_model, motor_commands):
                    esc.set_command(command, self.time_s)

        if self.battery_state.critical_voltage:
            self.disarm()
        dt_s = self.fixed_timestep_s
        self.time_s += dt_s
        pre_step_esc_states = tuple(
            esc.update(
                self.time_s,
                dt_s,
                self._motor_states[index].current_a,
                self.pdb_state.esc_branch_voltages_v[index],
            )
            for index, esc in enumerate(self.escs_model)
        )

        new_motor_states: list[MotorState] = []
        thrusts: list[float] = []
        prop_torques: list[float] = []
        axial_velocity = self.physics.body_velocity()[2]
        for index, motor in enumerate(self.motors_model):
            prop_load = self.props[index].load_torque_nm(
                motor.speed_rad_s, self.config.air_density_kg_per_m3
            )
            state = motor.update(
                pre_step_esc_states[index].duty_cycle,
                self.pdb_state.esc_branch_voltages_v[index],
                prop_load,
                dt_s,
            )
            new_motor_states.append(state)
            thrusts.append(
                self.props[index].thrust_n(
                    state.speed_rad_s,
                    self.config.air_density_kg_per_m3,
                    axial_velocity,
                )
            )
            prop_torques.append(
                self.props[index].reaction_torque_nm(
                    state.speed_rad_s, self.config.air_density_kg_per_m3
                )
            )

        self._motor_states = tuple(new_motor_states)
        self._thrusts_n = tuple(thrusts)
        self._prop_torques_nm = tuple(prop_torques)
        spin_directions = tuple(prop.config.spin_direction for prop in self.props)
        rotor_inertias = tuple(
            motor.config.rotor_inertia_kg_m2 + prop.config.rotational_inertia_kg_m2
            for motor, prop in zip(self.motors_model, self.props)
        )
        self.physics.step(
            self._thrusts_n,
            self._prop_torques_nm,
            tuple(motor.speed_rad_s for motor in self._motor_states),
            spin_directions,
            rotor_inertias,
            dt_s,
            disturbance_force_ned_n,
            disturbance_torque_body_nm,
        )

        motor_currents = tuple(motor.current_a for motor in self._motor_states)
        self.pdb_state = self.pdb_model.distribute(
            self.battery_model.voltage_v,
            motor_currents,
            self.regulator_state.input_current_a,
        )
        self.battery_state = self.battery_model.update(
            self.pdb_state.total_current_a, dt_s
        )
        self.regulator_state = self.regulator_model.update(
            self.battery_state.voltage_v, 0.15, dt_s
        )
        self.pdb_state = self.pdb_model.distribute(
            self.battery_state.voltage_v,
            motor_currents,
            self.regulator_state.input_current_a,
        )

        for index, esc_state in enumerate(pre_step_esc_states):
            self.escs_model[index].temperature_c = esc_state.temperature_c
        self._esc_states = tuple(
            replace(
                esc_state,
                current_a=motor_currents[index],
                voltage_v=self.pdb_state.esc_branch_voltages_v[index],
                power_w=motor_currents[index] * self.pdb_state.esc_branch_voltages_v[index],
            )
            for index, esc_state in enumerate(pre_step_esc_states)
        )
        physics_state = self.physics.state()
        self._sensor_state = self.imu.update(
            self.time_s,
            dt_s,
            physics_state.acceleration_ned_m_s2,
            physics_state.angular_rate_frd_rad_s,
            physics_state.attitude_quaternion_wxyz,
            physics_state.position_ned_m,
        )
        return self.state()

    def state(self) -> VehicleState:
        return VehicleState(
            timestamp_s=self.time_s,
            physics=self.physics.state(),
            sensors=self._sensor_state,
            escs=self._esc_states,
            motors=self._motor_states,
            thrusts_n=self._thrusts_n,
            propeller_torques_nm=self._prop_torques_nm,
            battery=self.battery_state,
            power_distribution=self.pdb_state,
            regulator=self.regulator_state,
        )

    @staticmethod
    def _zero_motor_state() -> MotorState:
        return MotorState(
            speed_rad_s=0.0,
            rpm=0.0,
            current_a=0.0,
            winding_current_a=0.0,
            voltage_v=0.0,
            electrical_power_w=0.0,
            mechanical_power_w=0.0,
            electromagnetic_torque_nm=0.0,
            load_torque_nm=0.0,
            efficiency=0.0,
            winding_temperature_c=25.0,
        )
