from __future__ import annotations

from dataclasses import dataclass
import math

from .parameters import MotorConfig


@dataclass(frozen=True)
class MotorState:
    speed_rad_s: float
    rpm: float
    current_a: float
    winding_current_a: float
    voltage_v: float
    electrical_power_w: float
    mechanical_power_w: float
    electromagnetic_torque_nm: float
    load_torque_nm: float
    efficiency: float
    winding_temperature_c: float


class VirtualBLDCMotor:
    def __init__(self, config: MotorConfig = MotorConfig()):
        self.config = config
        self.speed_rad_s = 0.0
        self.current_a = 0.0
        self.winding_temperature_c = 25.0

    def update(
        self,
        duty_cycle: float,
        bus_voltage_v: float,
        propeller_load_torque_nm: float,
        dt_s: float,
        ambient_c: float = 25.0,
    ) -> MotorState:
        values = (duty_cycle, bus_voltage_v, propeller_load_torque_nm, dt_s, ambient_c)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("motor inputs must be finite")
        if not 0 <= duty_cycle <= 1 or bus_voltage_v < 0 or propeller_load_torque_nm < 0:
            raise ValueError("motor duty, voltage, or load is outside its valid range")
        if dt_s <= 0:
            raise ValueError("motor timestep must be positive")

        resistance = self.config.phase_resistance_ohm * (
            1.0 + 0.00393 * (self.winding_temperature_c - 25.0)
        )
        applied_voltage = duty_cycle * bus_voltage_v
        back_emf = self.config.back_emf_v_per_rad_s * self.speed_rad_s
        steady_current = (applied_voltage - back_emf) / resistance
        current_decay = math.exp(
            -resistance * dt_s / self.config.phase_inductance_h
        )
        current = steady_current + (self.current_a - steady_current) * current_decay
        self.current_a = min(self.config.max_current_a, max(0.0, current))

        torque = self.config.torque_constant_nm_per_a * self.current_a
        friction = 2.0e-5 * self.speed_rad_s
        acceleration = (
            torque - propeller_load_torque_nm - friction
        ) / self.config.rotor_inertia_kg_m2
        self.speed_rad_s = min(
            self.config.max_rpm * 2.0 * math.pi / 60.0,
            max(0.0, self.speed_rad_s + acceleration * dt_s),
        )

        input_current = duty_cycle * self.current_a
        electrical_power = applied_voltage * self.current_a
        mechanical_power = torque * self.speed_rad_s
        efficiency = (
            min(1.0, mechanical_power / electrical_power)
            if electrical_power > 0 else 0.0
        )
        copper_loss = self.current_a**2 * resistance
        tau_s = (
            self.config.thermal_capacity_j_per_k
            * self.config.thermal_resistance_k_per_w
        )
        self.winding_temperature_c += (
            copper_loss * self.config.thermal_resistance_k_per_w
            - (self.winding_temperature_c - ambient_c)
        ) * dt_s / tau_s
        return MotorState(
            speed_rad_s=self.speed_rad_s,
            rpm=self.speed_rad_s * 60.0 / (2.0 * math.pi),
            current_a=input_current,
            winding_current_a=self.current_a,
            voltage_v=applied_voltage,
            electrical_power_w=electrical_power,
            mechanical_power_w=mechanical_power,
            electromagnetic_torque_nm=torque,
            load_torque_nm=propeller_load_torque_nm,
            efficiency=efficiency,
            winding_temperature_c=self.winding_temperature_c,
        )
