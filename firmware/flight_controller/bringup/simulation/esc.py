from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math

from .parameters import ESCConfig


class ESCStatus(str, Enum):
    DISARMED = "DISARMED"
    ARMED = "ARMED"
    FAILSAFE = "FAILSAFE"
    ESTOP = "ESTOP"


@dataclass(frozen=True)
class ESCState:
    status: ESCStatus
    command: int
    duty_cycle: float
    target_rpm: float
    current_a: float
    voltage_v: float
    power_w: float
    temperature_c: float


class VirtualESC:
    def __init__(self, config: ESCConfig = ESCConfig(), max_motor_rpm: float = 36_960.0):
        if not math.isfinite(max_motor_rpm) or max_motor_rpm <= 0:
            raise ValueError("maximum motor RPM must be finite and positive")
        self.config = config
        self.max_motor_rpm = max_motor_rpm
        self.status = ESCStatus.DISARMED
        self.command = 0
        self.duty_cycle = 0.0
        self._last_command_time_s: float | None = None
        self._estop_latched = False
        self.temperature_c = 25.0

    def arm(self, now_s: float) -> bool:
        self._check_time(now_s)
        if self._estop_latched:
            return False
        self.status = ESCStatus.ARMED
        self._last_command_time_s = now_s
        return True

    def disarm(self) -> None:
        if not self._estop_latched:
            self.status = ESCStatus.DISARMED
        self.command = 0

    def emergency_stop(self) -> None:
        self._estop_latched = True
        self.status = ESCStatus.ESTOP
        self.command = 0

    def reset_estop(self) -> None:
        self._estop_latched = False
        self.status = ESCStatus.DISARMED
        self.command = 0

    def set_command(self, command: int, now_s: float) -> None:
        self._check_time(now_s)
        if isinstance(command, bool) or not isinstance(command, int) or not 0 <= command <= 1000:
            raise ValueError("ESC command must be an integer in [0, 1000]")
        if self.status is not ESCStatus.ARMED:
            raise RuntimeError("ESC command requires an armed ESC")
        self.command = command
        self._last_command_time_s = now_s

    def update(
        self, now_s: float, dt_s: float, motor_current_a: float, bus_voltage_v: float
    ) -> ESCState:
        self._check_time(now_s)
        if dt_s <= 0 or not math.isfinite(dt_s):
            raise ValueError("ESC timestep must be finite and positive")
        if min(motor_current_a, bus_voltage_v) < 0 or not all(
            math.isfinite(value) for value in (motor_current_a, bus_voltage_v)
        ):
            raise ValueError("ESC current and voltage must be finite and nonnegative")

        target_duty = 0.0
        if self.status is ESCStatus.ARMED:
            if (
                self._last_command_time_s is None
                or now_s - self._last_command_time_s > self.config.command_timeout_s
            ):
                self.status = ESCStatus.FAILSAFE
                self.command = 0
            elif self.command > 0:
                target_duty = self.config.minimum_start_duty + (
                    1.0 - self.config.minimum_start_duty
                ) * self.command / 1000.0

        if self.status is not ESCStatus.ARMED:
            self.duty_cycle = 0.0
        else:
            max_delta = self.config.throttle_slew_per_s * dt_s
            self.duty_cycle += min(
                max(target_duty - self.duty_cycle, -max_delta), max_delta
            )
        power_w = bus_voltage_v * motor_current_a
        heat_w = max(0.0, power_w) * 0.025
        tau_s = (
            self.config.thermal_capacity_j_per_k
            * self.config.thermal_resistance_k_per_w
        )
        self.temperature_c += (
            heat_w * self.config.thermal_resistance_k_per_w
            - (self.temperature_c - 25.0)
        ) * dt_s / tau_s
        return ESCState(
            status=self.status,
            command=self.command,
            duty_cycle=self.duty_cycle,
            target_rpm=self.max_motor_rpm * target_duty,
            current_a=motor_current_a,
            voltage_v=bus_voltage_v,
            power_w=power_w,
            temperature_c=self.temperature_c,
        )

    @staticmethod
    def _check_time(now_s: float) -> None:
        if not math.isfinite(now_s) or now_s < 0:
            raise ValueError("ESC time must be finite and nonnegative")
