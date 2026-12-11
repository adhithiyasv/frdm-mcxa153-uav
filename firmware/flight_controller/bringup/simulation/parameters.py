from __future__ import annotations

from dataclasses import dataclass
import math


def _require_finite(values: tuple[float, ...], name: str) -> None:
    if not all(math.isfinite(value) for value in values):
        raise ValueError(f"{name} parameters must be finite")


@dataclass(frozen=True)
class BatteryConfig:
    cells: int = 4
    capacity_ah: float = 1.5
    internal_resistance_ohm: float = 0.045
    min_cell_voltage: float = 3.3
    nominal_cell_voltage: float = 3.7
    full_cell_voltage: float = 4.2
    thermal_capacity_j_per_k: float = 420.0
    thermal_resistance_k_per_w: float = 3.0

    def __post_init__(self) -> None:
        _require_finite(
            (
                self.capacity_ah,
                self.internal_resistance_ohm,
                self.min_cell_voltage,
                self.nominal_cell_voltage,
                self.full_cell_voltage,
                self.thermal_capacity_j_per_k,
                self.thermal_resistance_k_per_w,
            ),
            "battery",
        )
        if self.cells < 1 or self.capacity_ah <= 0:
            raise ValueError("battery cell count and capacity must be positive")
        if not (
            0 < self.min_cell_voltage < self.nominal_cell_voltage < self.full_cell_voltage
        ):
            raise ValueError("battery cell voltages must be positive and ordered")
        if min(
            self.internal_resistance_ohm,
            self.thermal_capacity_j_per_k,
            self.thermal_resistance_k_per_w,
        ) <= 0:
            raise ValueError("battery resistance and thermal parameters must be positive")


@dataclass(frozen=True)
class MotorConfig:
    kv_rpm_per_volt: float = 2200.0
    phase_resistance_ohm: float = 0.12
    phase_inductance_h: float = 0.00008
    rotor_inertia_kg_m2: float = 1.5e-5
    max_current_a: float = 22.0
    max_rpm: float = 36_960.0
    thermal_capacity_j_per_k: float = 55.0
    thermal_resistance_k_per_w: float = 1.8

    def __post_init__(self) -> None:
        values = (
            self.kv_rpm_per_volt,
            self.phase_resistance_ohm,
            self.phase_inductance_h,
            self.rotor_inertia_kg_m2,
            self.max_current_a,
            self.max_rpm,
            self.thermal_capacity_j_per_k,
            self.thermal_resistance_k_per_w,
        )
        _require_finite(values, "motor")
        if min(values) <= 0:
            raise ValueError("motor electrical and mechanical parameters must be positive")

    @property
    def torque_constant_nm_per_a(self) -> float:
        return 60.0 / (2.0 * math.pi * self.kv_rpm_per_volt)

    @property
    def back_emf_v_per_rad_s(self) -> float:
        return 1.0 / (self.kv_rpm_per_volt * 2.0 * math.pi / 60.0)


@dataclass(frozen=True)
class PropellerConfig:
    diameter_m: float = 0.254
    pitch_m: float = 0.1143
    blade_count: int = 2
    thrust_coefficient: float = 0.105
    torque_coefficient: float = 0.0065
    rotational_inertia_kg_m2: float = 2.0e-6
    spin_direction: int = -1

    def __post_init__(self) -> None:
        values = (
            self.diameter_m,
            self.pitch_m,
            self.thrust_coefficient,
            self.torque_coefficient,
            self.rotational_inertia_kg_m2,
        )
        _require_finite(values, "propeller")
        if min(values) <= 0:
            raise ValueError("propeller geometry and coefficients must be positive")
        if self.blade_count < 1 or self.spin_direction not in (-1, 1):
            raise ValueError("invalid propeller blade count or spin direction")


@dataclass(frozen=True)
class ESCConfig:
    command_timeout_s: float = 0.25
    throttle_slew_per_s: float = 5.0
    minimum_start_duty: float = 0.04
    thermal_capacity_j_per_k: float = 18.0
    thermal_resistance_k_per_w: float = 4.0

    def __post_init__(self) -> None:
        values = (
            self.command_timeout_s,
            self.throttle_slew_per_s,
            self.minimum_start_duty,
            self.thermal_capacity_j_per_k,
            self.thermal_resistance_k_per_w,
        )
        _require_finite(values, "ESC")
        if min(self.command_timeout_s, self.throttle_slew_per_s,
               self.thermal_capacity_j_per_k, self.thermal_resistance_k_per_w) <= 0:
            raise ValueError("ESC timeout and throttle slew must be positive")
        if not 0 <= self.minimum_start_duty < 1:
            raise ValueError("ESC minimum start duty must be in [0, 1)")


@dataclass(frozen=True)
class RegulatorConfig:
    output_voltage_v: float = 5.0
    output_current_a: float = 0.5
    efficiency: float = 0.88
    thermal_resistance_k_per_w: float = 8.0

    def __post_init__(self) -> None:
        _require_finite(
            (
                self.output_voltage_v,
                self.output_current_a,
                self.efficiency,
                self.thermal_resistance_k_per_w,
            ),
            "regulator",
        )
        if self.output_voltage_v <= 0 or self.output_current_a < 0:
            raise ValueError("regulator voltage must be positive and current nonnegative")
        if not 0 < self.efficiency <= 1:
            raise ValueError("regulator efficiency must be in (0, 1]")
        if self.thermal_resistance_k_per_w <= 0:
            raise ValueError("regulator thermal resistance must be positive")


@dataclass(frozen=True)
class VehicleConfig:
    mass_kg: float = 0.65
    arm_length_m: float = 0.23
    inertia_x_kg_m2: float = 0.030
    inertia_y_kg_m2: float = 0.030
    inertia_z_kg_m2: float = 0.050
    linear_drag_n_per_m_s: float = 0.12
    angular_drag_nm_per_rad_s: float = 0.002
    air_density_kg_per_m3: float = 1.225
    ground_contact_damping: float = 0.25

    def __post_init__(self) -> None:
        values = (
            self.mass_kg,
            self.arm_length_m,
            self.inertia_x_kg_m2,
            self.inertia_y_kg_m2,
            self.inertia_z_kg_m2,
            self.air_density_kg_per_m3,
            self.linear_drag_n_per_m_s,
            self.angular_drag_nm_per_rad_s,
            self.ground_contact_damping,
        )
        _require_finite(values, "vehicle")
        if min(values[:6]) <= 0:
            raise ValueError("vehicle mass, geometry, inertia, and air density must be positive")
        if self.linear_drag_n_per_m_s < 0 or self.angular_drag_nm_per_rad_s < 0:
            raise ValueError("drag coefficients cannot be negative")
        if not 0 <= self.ground_contact_damping <= 1:
            raise ValueError("ground contact damping must be in [0, 1]")


@dataclass(frozen=True)
class SensorConfig:
    accel_bias_m_s2: tuple[float, float, float] = (0.0, 0.0, 0.0)
    gyro_bias_rad_s: tuple[float, float, float] = (0.0, 0.0, 0.0)
    accel_bias_drift_m_s2_per_s: tuple[float, float, float] = (0.0, 0.0, 0.0)
    gyro_bias_drift_rad_s_per_s: tuple[float, float, float] = (0.0, 0.0, 0.0)
    accel_scale_factor: tuple[float, float, float] = (1.0, 1.0, 1.0)
    gyro_scale_factor: tuple[float, float, float] = (1.0, 1.0, 1.0)
    accel_axis_misalignment: tuple[
        tuple[float, float, float],
        tuple[float, float, float],
        tuple[float, float, float],
    ] = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    gyro_axis_misalignment: tuple[
        tuple[float, float, float],
        tuple[float, float, float],
        tuple[float, float, float],
    ] = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    accel_noise_amplitude_m_s2: float = 0.0
    gyro_noise_amplitude_rad_s: float = 0.0
    accel_lsb_m_s2: float = 0.0
    gyro_lsb_rad_s: float = 0.0
    accel_range_m_s2: float = 156.0
    gyro_range_rad_s: float = 35.0
    measurement_delay_s: float = 0.0
    barometer_time_constant_s: float = 0.08
    barometer_pressure_lsb_pa: float = 1.0

    def __post_init__(self) -> None:
        matrices = (self.accel_axis_misalignment, self.gyro_axis_misalignment)
        if any(
            len(matrix) != 3 or any(len(row) != 3 for row in matrix)
            for matrix in matrices
        ):
            raise ValueError("sensor misalignment matrices must be 3 by 3")
        values = (
            *self.accel_bias_m_s2,
            *self.gyro_bias_rad_s,
            *self.accel_bias_drift_m_s2_per_s,
            *self.gyro_bias_drift_rad_s_per_s,
            *self.accel_scale_factor,
            *self.gyro_scale_factor,
            *(value for matrix in matrices for row in matrix for value in row),
            self.accel_noise_amplitude_m_s2,
            self.gyro_noise_amplitude_rad_s,
            self.accel_lsb_m_s2,
            self.gyro_lsb_rad_s,
            self.accel_range_m_s2,
            self.gyro_range_rad_s,
            self.measurement_delay_s,
            self.barometer_time_constant_s,
            self.barometer_pressure_lsb_pa,
        )
        _require_finite(values, "sensor")
        if (
            len(self.accel_bias_m_s2) != 3
            or len(self.gyro_bias_rad_s) != 3
            or len(self.accel_bias_drift_m_s2_per_s) != 3
            or len(self.gyro_bias_drift_rad_s_per_s) != 3
            or len(self.accel_scale_factor) != 3
            or len(self.gyro_scale_factor) != 3
            or min(
                self.accel_noise_amplitude_m_s2,
                self.gyro_noise_amplitude_rad_s,
                self.accel_lsb_m_s2,
                self.gyro_lsb_rad_s,
                self.barometer_time_constant_s,
                self.measurement_delay_s,
            ) < 0
            or min(self.accel_scale_factor) <= 0
            or min(self.gyro_scale_factor) <= 0
            or self.accel_range_m_s2 <= 0
            or self.gyro_range_rad_s <= 0
            or self.barometer_pressure_lsb_pa <= 0
            or any(abs(_determinant(matrix)) < 1e-9 for matrix in matrices)
        ):
            raise ValueError("invalid sensor scale, range, misalignment, or nonnegative parameter")


def _determinant(matrix: tuple[tuple[float, float, float], ...]) -> float:
    a, b, c = matrix
    return (
        a[0] * (b[1] * c[2] - b[2] * c[1])
        - a[1] * (b[0] * c[2] - b[2] * c[0])
        + a[2] * (b[0] * c[1] - b[1] * c[0])
    )
