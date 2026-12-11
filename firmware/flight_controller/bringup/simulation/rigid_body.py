from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
import math

from .parameters import VehicleConfig

Vector3 = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]
GRAVITY_M_S2 = 9.80665


@dataclass(frozen=True)
class RigidBodyState:
    position_ned_m: Vector3
    velocity_ned_m_s: Vector3
    acceleration_ned_m_s2: Vector3
    attitude_quaternion_wxyz: Quaternion
    angular_rate_frd_rad_s: Vector3
    roll_pitch_yaw_rad: Vector3
    on_ground: bool


class RigidBody:
    """6-DoF rigid body using world NED and body FRD coordinates."""

    def __init__(self, config: VehicleConfig = VehicleConfig()):
        self.config = config
        self.position: Vector3 = (0.0, 0.0, 0.0)
        self.velocity: Vector3 = (0.0, 0.0, 0.0)
        self.acceleration: Vector3 = (0.0, 0.0, 0.0)
        self.quaternion: Quaternion = (1.0, 0.0, 0.0, 0.0)
        self.angular_rate: Vector3 = (0.0, 0.0, 0.0)
        self.on_ground = True

    def step(
        self,
        thrusts_n: Sequence[float],
        reaction_torques_nm: Sequence[float],
        rotor_speeds_rad_s: Sequence[float],
        rotor_spin_directions: Sequence[int],
        rotor_inertias_kg_m2: Sequence[float],
        dt_s: float,
        disturbance_force_ned_n: Vector3 = (0.0, 0.0, 0.0),
        disturbance_torque_body_nm: Vector3 = (0.0, 0.0, 0.0),
    ) -> RigidBodyState:
        if not math.isfinite(dt_s) or dt_s <= 0:
            raise ValueError("physics timestep must be finite and positive")
        if any(len(values) != 4 for values in (
            thrusts_n, reaction_torques_nm, rotor_speeds_rad_s,
            rotor_spin_directions, rotor_inertias_kg_m2,
        )):
            raise ValueError("quadrotor physics requires exactly four rotors")
        if any(not math.isfinite(value) for group in (
            thrusts_n, reaction_torques_nm, rotor_speeds_rad_s, rotor_inertias_kg_m2
        ) for value in group):
            raise ValueError("physics inputs must be finite")
        if any(len(values) != 3 for values in (
            disturbance_force_ned_n, disturbance_torque_body_nm,
        )) or not all(math.isfinite(value) for values in (
            disturbance_force_ned_n, disturbance_torque_body_nm,
        ) for value in values):
            raise ValueError("disturbance wrench must contain three finite values")

        positions = self._motor_positions()
        force_body = (0.0, 0.0, -sum(thrusts_n))
        torque_body = list(disturbance_torque_body_nm)
        for index, (x, y) in enumerate(positions):
            torque_body[0] += -y * thrusts_n[index]
            torque_body[1] += x * thrusts_n[index]
            torque_body[2] += reaction_torques_nm[index]

        force_world = _rotate(self.quaternion, force_body)
        drag = tuple(
            -self.config.linear_drag_n_per_m_s * component
            for component in self.velocity
        )
        total_force = (
            force_world[0] + drag[0] + disturbance_force_ned_n[0],
            force_world[1] + drag[1] + disturbance_force_ned_n[1],
            force_world[2] + drag[2] + disturbance_force_ned_n[2] +
            self.config.mass_kg * GRAVITY_M_S2,
        )
        self.acceleration = tuple(
            component / self.config.mass_kg for component in total_force
        )
        self.velocity = tuple(
            velocity + acceleration * dt_s
            for velocity, acceleration in zip(self.velocity, self.acceleration)
        )
        self.position = tuple(
            position + velocity * dt_s
            for position, velocity in zip(self.position, self.velocity)
        )
        if self.position[2] >= 0.0:
            self.position = (self.position[0], self.position[1], 0.0)
            vertical_velocity = self.velocity[2]
            contact_scale = 1.0 - self.config.ground_contact_damping
            self.velocity = (
                self.velocity[0] * contact_scale if vertical_velocity > 0 else self.velocity[0],
                self.velocity[1] * contact_scale if vertical_velocity > 0 else self.velocity[1],
                0.0 if vertical_velocity > 0 else vertical_velocity,
            )
            self.acceleration = (
                self.acceleration[0],
                self.acceleration[1],
                0.0 if vertical_velocity > 0 else self.acceleration[2],
            )
            self.on_ground = True
        else:
            self.on_ground = False

        inertia = (
            self.config.inertia_x_kg_m2,
            self.config.inertia_y_kg_m2,
            self.config.inertia_z_kg_m2,
        )
        angular_momentum = tuple(
            inertia[index] * self.angular_rate[index] for index in range(3)
        )
        gyroscopic_body_torque = _cross(self.angular_rate, angular_momentum)
        rotor_momentum_z = sum(
            direction * rotor_inertia * speed
            for direction, rotor_inertia, speed in zip(
                rotor_spin_directions, rotor_inertias_kg_m2, rotor_speeds_rad_s
            )
        )
        rotor_gyro_torque = _cross(self.angular_rate, (0.0, 0.0, rotor_momentum_z))
        angular_acceleration = tuple(
            (
                torque_body[index]
                - gyroscopic_body_torque[index]
                - rotor_gyro_torque[index]
                - self.config.angular_drag_nm_per_rad_s * self.angular_rate[index]
            ) / inertia[index]
            for index in range(3)
        )
        self.angular_rate = tuple(
            rate + angular_accel * dt_s
            for rate, angular_accel in zip(self.angular_rate, angular_acceleration)
        )
        self.quaternion = _integrate_quaternion(
            self.quaternion, self.angular_rate, dt_s
        )
        return self.state()

    def state(self) -> RigidBodyState:
        return RigidBodyState(
            position_ned_m=self.position,
            velocity_ned_m_s=self.velocity,
            acceleration_ned_m_s2=self.acceleration,
            attitude_quaternion_wxyz=self.quaternion,
            angular_rate_frd_rad_s=self.angular_rate,
            roll_pitch_yaw_rad=_euler(self.quaternion),
            on_ground=self.on_ground,
        )

    def body_velocity(self) -> Vector3:
        w, x, y, z = self.quaternion
        return _rotate((w, -x, -y, -z), self.velocity)

    def _motor_positions(self) -> tuple[tuple[float, float], ...]:
        diagonal = self.config.arm_length_m / math.sqrt(2.0)
        return (
            (diagonal, -diagonal),
            (diagonal, diagonal),
            (-diagonal, diagonal),
            (-diagonal, -diagonal),
        )


def _cross(a: Vector3, b: Vector3) -> Vector3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _rotate(quaternion: Quaternion, vector: Vector3) -> Vector3:
    w, x, y, z = quaternion
    qv = (x, y, z)
    first = _cross(qv, vector)
    second = _cross(qv, first)
    return tuple(
        vector[index] + 2.0 * (w * first[index] + second[index])
        for index in range(3)
    )


def _integrate_quaternion(
    quaternion: Quaternion, body_rate: Vector3, dt_s: float
) -> Quaternion:
    w, x, y, z = quaternion
    p, q, r = body_rate
    derivative = (
        -0.5 * (x * p + y * q + z * r),
        0.5 * (w * p + y * r - z * q),
        0.5 * (w * q + z * p - x * r),
        0.5 * (w * r + x * q - y * p),
    )
    updated = tuple(
        component + rate * dt_s
        for component, rate in zip(quaternion, derivative)
    )
    norm = math.sqrt(sum(component * component for component in updated))
    return tuple(component / norm for component in updated)


def _euler(quaternion: Quaternion) -> Vector3:
    w, x, y, z = quaternion
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sin_pitch = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sin_pitch)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw
