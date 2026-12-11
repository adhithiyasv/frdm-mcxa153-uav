from __future__ import annotations

import math

from .parameters import PropellerConfig


class VirtualPropeller:
    def __init__(self, config: PropellerConfig):
        self.config = config

    def thrust_n(
        self, speed_rad_s: float, air_density_kg_per_m3: float,
        axial_velocity_m_s: float = 0.0,
    ) -> float:
        self._validate(speed_rad_s, air_density_kg_per_m3, axial_velocity_m_s)
        revolutions_per_s = abs(speed_rad_s) / (2.0 * math.pi)
        if revolutions_per_s == 0:
            return 0.0
        advance_ratio = abs(axial_velocity_m_s) / (
            revolutions_per_s * self.config.diameter_m
        )
        forward_flight_factor = max(0.2, 1.0 - 0.3 * advance_ratio)
        return (
            self.config.thrust_coefficient
            * air_density_kg_per_m3
            * revolutions_per_s**2
            * self.config.diameter_m**4
            * forward_flight_factor
        )

    def load_torque_nm(self, speed_rad_s: float, air_density_kg_per_m3: float) -> float:
        self._validate(speed_rad_s, air_density_kg_per_m3, 0.0)
        revolutions_per_s = abs(speed_rad_s) / (2.0 * math.pi)
        return (
            self.config.torque_coefficient
            * air_density_kg_per_m3
            * revolutions_per_s**2
            * self.config.diameter_m**5
        )

    def reaction_torque_nm(self, speed_rad_s: float, air_density_kg_per_m3: float) -> float:
        return -self.config.spin_direction * self.load_torque_nm(
            speed_rad_s, air_density_kg_per_m3
        )

    @staticmethod
    def _validate(speed_rad_s: float, air_density_kg_per_m3: float, velocity_m_s: float) -> None:
        if not all(math.isfinite(value) for value in (speed_rad_s, air_density_kg_per_m3, velocity_m_s)):
            raise ValueError("propeller inputs must be finite")
        if air_density_kg_per_m3 <= 0:
            raise ValueError("air density must be positive")
