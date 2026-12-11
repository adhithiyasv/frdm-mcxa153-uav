from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math

from .parameters import SensorConfig
from .rigid_body import GRAVITY_M_S2, Quaternion, Vector3, _rotate

SEA_LEVEL_PRESSURE_PA = 101_325.0
AIR_SCALE_HEIGHT_M = 8434.5
MAX_DELAYED_SAMPLES = 512


@dataclass(frozen=True)
class VirtualSensorSample:
    timestamp_s: float
    accelerometer_frd_m_s2: Vector3
    gyroscope_frd_rad_s: Vector3
    barometric_pressure_pa: float
    barometric_altitude_m: float
    sample_rate_hz: float


class VirtualIMU:
    def __init__(
        self,
        config: SensorConfig = SensorConfig(),
        sample_rate_hz: float = 200.0,
    ):
        if not math.isfinite(sample_rate_hz) or sample_rate_hz <= 0:
            raise ValueError("sensor sample rate must be finite and positive")
        delayed_sample_count = config.measurement_delay_s * sample_rate_hz
        if (
            not math.isfinite(delayed_sample_count)
            or delayed_sample_count > MAX_DELAYED_SAMPLES - 2
        ):
            raise ValueError("sensor delay exceeds the bounded sample queue capacity")
        self.config = config
        self.sample_rate_hz = sample_rate_hz
        self.sample_interval_s = 1.0 / sample_rate_hz
        self._elapsed_s = 0.0
        self._last_input_timestamp_s: float | None = None
        self._last_sample: VirtualSensorSample | None = None
        self._sample_queue: deque[VirtualSensorSample] = deque(
            maxlen=math.ceil(delayed_sample_count) + 2
        )
        self._accel_bias_drift = [0.0, 0.0, 0.0]
        self._gyro_bias_drift = [0.0, 0.0, 0.0]
        self._filtered_pressure_pa = SEA_LEVEL_PRESSURE_PA

    def update(
        self,
        timestamp_s: float,
        dt_s: float,
        acceleration_ned_m_s2: Vector3,
        angular_rate_frd_rad_s: Vector3,
        attitude_quaternion_wxyz: Quaternion,
        position_ned_m: Vector3,
    ) -> VirtualSensorSample:
        if (
            not math.isfinite(timestamp_s)
            or timestamp_s < 0
            or not math.isfinite(dt_s)
            or dt_s <= 0
        ):
            raise ValueError(
                "sensor timestamp must be finite and nonnegative; timestep must be positive"
            )
        if (
            self._last_input_timestamp_s is not None
            and timestamp_s <= self._last_input_timestamp_s
        ):
            raise ValueError("sensor timestamp must increase monotonically")
        sensor_inputs = (
            *acceleration_ned_m_s2,
            *angular_rate_frd_rad_s,
            *attitude_quaternion_wxyz,
            *position_ned_m,
        )
        if not all(math.isfinite(value) for value in sensor_inputs):
            raise ValueError("virtual sensor inputs must be finite")
        self._last_input_timestamp_s = timestamp_s
        self._elapsed_s += dt_s
        if self._last_sample is not None and self._elapsed_s < self.sample_interval_s:
            return self._last_sample

        sample_dt_s = self._elapsed_s
        specific_force_ned = (
            acceleration_ned_m_s2[0],
            acceleration_ned_m_s2[1],
            acceleration_ned_m_s2[2] - GRAVITY_M_S2,
        )
        specific_force_frd = _rotate(
            _conjugate(attitude_quaternion_wxyz), specific_force_ned
        )
        for index in range(3):
            self._accel_bias_drift[index] += (
                self.config.accel_bias_drift_m_s2_per_s[index] * sample_dt_s
            )
            self._gyro_bias_drift[index] += (
                self.config.gyro_bias_drift_rad_s_per_s[index] * sample_dt_s
            )

        scaled_accel = tuple(
            specific_force_frd[index] * self.config.accel_scale_factor[index]
            for index in range(3)
        )
        scaled_gyro = tuple(
            angular_rate_frd_rad_s[index] * self.config.gyro_scale_factor[index]
            for index in range(3)
        )
        misaligned_accel = _apply_matrix(
            self.config.accel_axis_misalignment, scaled_accel
        )
        misaligned_gyro = _apply_matrix(
            self.config.gyro_axis_misalignment, scaled_gyro
        )
        accel = tuple(
            self._quantize_saturated(
                misaligned_accel[index]
                + self.config.accel_bias_m_s2[index]
                + self._accel_bias_drift[index]
                + self.config.accel_noise_amplitude_m_s2
                * math.sin(2.0 * math.pi * (index + 1) * timestamp_s * 17.0),
                self.config.accel_lsb_m_s2,
                self.config.accel_range_m_s2,
            )
            for index in range(3)
        )
        gyro = tuple(
            self._quantize_saturated(
                misaligned_gyro[index]
                + self.config.gyro_bias_rad_s[index]
                + self._gyro_bias_drift[index]
                + self.config.gyro_noise_amplitude_rad_s
                * math.sin(2.0 * math.pi * (index + 1) * timestamp_s * 23.0),
                self.config.gyro_lsb_rad_s,
                self.config.gyro_range_rad_s,
            )
            for index in range(3)
        )
        altitude_m = max(0.0, -position_ned_m[2])
        pressure = SEA_LEVEL_PRESSURE_PA * math.exp(-altitude_m / AIR_SCALE_HEIGHT_M)
        if self.config.barometer_time_constant_s == 0:
            self._filtered_pressure_pa = pressure
        else:
            alpha = sample_dt_s / (self.config.barometer_time_constant_s + sample_dt_s)
            self._filtered_pressure_pa += alpha * (
                pressure - self._filtered_pressure_pa
            )
        pressure = self._quantize(
            self._filtered_pressure_pa, self.config.barometer_pressure_lsb_pa
        )
        measured_altitude = -AIR_SCALE_HEIGHT_M * math.log(
            max(pressure, 1.0) / SEA_LEVEL_PRESSURE_PA
        )
        self._elapsed_s %= self.sample_interval_s
        sample = VirtualSensorSample(
            timestamp_s=timestamp_s,
            accelerometer_frd_m_s2=accel,
            gyroscope_frd_rad_s=gyro,
            barometric_pressure_pa=pressure,
            barometric_altitude_m=measured_altitude,
            sample_rate_hz=self.sample_rate_hz,
        )
        if self.config.measurement_delay_s == 0:
            self._last_sample = sample
        else:
            self._sample_queue.append(sample)
            cutoff_s = timestamp_s - self.config.measurement_delay_s
            delayed_sample = None
            while (
                self._sample_queue
                and self._sample_queue[0].timestamp_s <= cutoff_s
            ):
                delayed_sample = self._sample_queue.popleft()
            if delayed_sample is not None or self._last_sample is None:
                self._last_sample = delayed_sample or sample
        return self._last_sample

    @staticmethod
    def _quantize(value: float, lsb: float) -> float:
        return value if lsb == 0 else round(value / lsb) * lsb

    @classmethod
    def _quantize_saturated(cls, value: float, lsb: float, limit: float) -> float:
        saturated = max(-limit, min(limit, value))
        quantized = cls._quantize(saturated, lsb)
        return max(-limit, min(limit, quantized))


def _conjugate(quaternion: Quaternion) -> Quaternion:
    return quaternion[0], -quaternion[1], -quaternion[2], -quaternion[3]


def _apply_matrix(
    matrix: tuple[tuple[float, float, float], ...], vector: Vector3
) -> Vector3:
    return tuple(
        sum(matrix[row][column] * vector[column] for column in range(3))
        for row in range(3)
    )
