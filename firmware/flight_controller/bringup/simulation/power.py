from __future__ import annotations

from dataclasses import dataclass
import math

from .parameters import BatteryConfig, RegulatorConfig


@dataclass(frozen=True)
class BatteryState:
    voltage_v: float
    current_a: float
    power_w: float
    state_of_charge: float
    energy_consumed_wh: float
    temperature_c: float
    low_voltage_warning: bool
    critical_voltage: bool


class VirtualBattery:
    def __init__(self, config: BatteryConfig = BatteryConfig(), initial_charge: float = 1.0):
        if not 0 <= initial_charge <= 1:
            raise ValueError("initial battery charge must be in [0, 1]")
        self.config = config
        self.state_of_charge = initial_charge
        self.current_a = 0.0
        self.voltage_v = self.open_circuit_voltage_v
        self.energy_consumed_wh = 0.0
        self.temperature_c = 25.0

    @property
    def open_circuit_voltage_v(self) -> float:
        minimum = self.config.min_cell_voltage
        nominal = self.config.nominal_cell_voltage
        full = self.config.full_cell_voltage
        points = (
            (0.0, minimum),
            (0.05, minimum + 0.625 * (nominal - minimum)),
            (0.2, nominal),
            (0.5, nominal + 0.24 * (full - nominal)),
            (0.8, nominal + 0.60 * (full - nominal)),
            (1.0, full),
        )
        charge = self.state_of_charge
        for (lower_soc, lower_v), (upper_soc, upper_v) in zip(points, points[1:]):
            if charge <= upper_soc:
                ratio = (charge - lower_soc) / (upper_soc - lower_soc)
                return self.config.cells * (lower_v + ratio * (upper_v - lower_v))
        return self.config.cells * full

    def update(self, load_current_a: float, dt_s: float, ambient_c: float = 25.0) -> BatteryState:
        if (
            not all(math.isfinite(value) for value in (load_current_a, dt_s, ambient_c))
            or load_current_a < 0
        ):
            raise ValueError("battery load current must be finite and nonnegative")
        if dt_s <= 0:
            raise ValueError("battery timestep must be finite and positive")

        self.current_a = load_current_a
        self.voltage_v = max(
            0.0, self.open_circuit_voltage_v - load_current_a * self.config.internal_resistance_ohm
        )
        self.energy_consumed_wh += self.voltage_v * load_current_a * dt_s / 3600.0
        self.state_of_charge = max(
            0.0,
            self.state_of_charge - load_current_a * dt_s / (3600.0 * self.config.capacity_ah),
        )
        heat_w = load_current_a * load_current_a * self.config.internal_resistance_ohm
        thermal_tau_s = (
            self.config.thermal_capacity_j_per_k * self.config.thermal_resistance_k_per_w
        )
        self.temperature_c += (
            heat_w * self.config.thermal_resistance_k_per_w
            - (self.temperature_c - ambient_c)
        ) * dt_s / thermal_tau_s

        cell_voltage = self.voltage_v / self.config.cells
        return BatteryState(
            voltage_v=self.voltage_v,
            current_a=self.current_a,
            power_w=self.voltage_v * load_current_a,
            state_of_charge=self.state_of_charge,
            energy_consumed_wh=self.energy_consumed_wh,
            temperature_c=self.temperature_c,
            low_voltage_warning=cell_voltage <= self.config.nominal_cell_voltage,
            critical_voltage=cell_voltage <= self.config.min_cell_voltage,
        )


@dataclass(frozen=True)
class RegulatorState:
    input_voltage_v: float
    output_voltage_v: float
    output_current_a: float
    input_current_a: float
    efficiency: float
    power_loss_w: float
    temperature_c: float
    current_limited: bool


class VirtualRegulator:
    def __init__(self, config: RegulatorConfig = RegulatorConfig()):
        self.config = config
        self.temperature_c = 25.0

    def update(
        self, input_voltage_v: float, requested_output_current_a: float, dt_s: float
    ) -> RegulatorState:
        if not all(
            math.isfinite(value)
            for value in (input_voltage_v, requested_output_current_a, dt_s)
        ):
            raise ValueError("regulator inputs must be finite")
        if min(input_voltage_v, requested_output_current_a, dt_s) < 0 or dt_s == 0:
            raise ValueError("regulator voltage/current must be nonnegative and timestep positive")
        available_current = (
            self.config.output_current_a if input_voltage_v > 0 else 0.0
        )
        limited_current = min(requested_output_current_a, available_current)
        output_power = self.config.output_voltage_v * limited_current
        input_current = (
            output_power / (input_voltage_v * self.config.efficiency)
            if input_voltage_v > 0 else 0.0
        )
        loss = output_power * (1.0 / self.config.efficiency - 1.0)
        tau_s = max(1.0, self.config.thermal_resistance_k_per_w * 30.0)
        self.temperature_c += (
            loss * self.config.thermal_resistance_k_per_w
            - (self.temperature_c - 25.0)
        ) * dt_s / tau_s
        return RegulatorState(
            input_voltage_v=input_voltage_v,
            output_voltage_v=self.config.output_voltage_v,
            output_current_a=limited_current,
            input_current_a=input_current,
            efficiency=self.config.efficiency,
            power_loss_w=loss,
            temperature_c=self.temperature_c,
            current_limited=requested_output_current_a > limited_current,
        )


@dataclass(frozen=True)
class PowerDistributionState:
    battery_voltage_v: float
    esc_branch_voltages_v: tuple[float, ...]
    esc_branch_currents_a: tuple[float, ...]
    auxiliary_current_a: float
    total_current_a: float
    total_power_w: float
    pdb_loss_w: float


class VirtualPowerDistributionBoard:
    def __init__(self, branch_resistance_ohm: float = 0.004):
        if branch_resistance_ohm < 0:
            raise ValueError("PDB branch resistance cannot be negative")
        self.branch_resistance_ohm = branch_resistance_ohm

    def distribute(
        self,
        battery_voltage_v: float,
        esc_currents_a: tuple[float, ...],
        auxiliary_input_current_a: float,
    ) -> PowerDistributionState:
        currents = (*esc_currents_a, auxiliary_input_current_a)
        if len(esc_currents_a) != 4 or any(
            not math.isfinite(current) or current < 0 for current in currents
        ):
            raise ValueError("PDB requires four nonnegative ESC currents and auxiliary current")
        if not math.isfinite(battery_voltage_v) or battery_voltage_v < 0:
            raise ValueError("battery voltage must be finite and nonnegative")
        branch_voltages = tuple(
            max(0.0, battery_voltage_v - current * self.branch_resistance_ohm)
            for current in esc_currents_a
        )
        total_current = sum(currents)
        loss = self.branch_resistance_ohm * sum(current * current for current in currents)
        return PowerDistributionState(
            battery_voltage_v=battery_voltage_v,
            esc_branch_voltages_v=branch_voltages,
            esc_branch_currents_a=esc_currents_a,
            auxiliary_current_a=auxiliary_input_current_a,
            total_current_a=total_current,
            total_power_w=battery_voltage_v * total_current,
            pdb_loss_w=loss,
        )
