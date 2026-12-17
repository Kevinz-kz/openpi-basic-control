"""FR3 impedance parameters passed directly to the native torque controller."""

import math
from dataclasses import dataclass, fields


@dataclass(frozen=True)
class FR3ImpedanceParameters:
    """Joint arrays have seven entries; Cartesian gains use translation then rotation."""

    joint_stiffness: tuple[float, ...] = (40.0, 30.0, 50.0, 25.0, 35.0, 25.0, 10.0)
    joint_damping: tuple[float, ...] = (4.0, 6.0, 5.0, 5.0, 3.0, 2.0, 1.0)
    cartesian_stiffness: tuple[float, ...] = (400.0, 400.0, 400.0, 15.0, 15.0, 15.0)
    cartesian_damping: tuple[float, ...] = (37.0, 37.0, 37.0, 2.0, 2.0, 2.0)
    joint_lower: tuple[float, ...] = (-2.65, -1.68, -2.8, -2.95, -2.7, 0.45, -2.9)
    joint_upper: tuple[float, ...] = (2.65, 1.68, 2.8, -0.16, 2.7, 4.4, 2.9)
    joint_margin: float = 0.2
    joint_limit_stiffness: float = 50.0
    velocity_limit: tuple[float, ...] = (2.075, 2.075, 2.075, 2.075, 2.51, 2.51, 2.51)
    velocity_margin: float = 0.5
    velocity_limit_stiffness: float = 20.0
    elbow_velocity_limit: float = 2.075
    cartesian_lower: tuple[float, ...] = (-1.0, -1.0, -1.0)
    cartesian_upper: tuple[float, ...] = (1.0, 1.0, 1.0)
    cartesian_margin: float = 0.05
    cartesian_limit_stiffness: float = 200.0
    torque_limit: tuple[float, ...] = (86.0, 86.0, 86.0, 86.0, 11.5, 11.5, 11.5)
    torque_filter_cutoff_hz: float = 100.0
    torque_rate_limit: bool = True
    # Each new target ramps linearly over this time (s) from the reference in force;
    # 0 applies it at once.
    target_interpolation_s: float = 0.0
    collision_torque_thresholds: tuple[float, ...] = (40.0, 40.0, 40.0, 40.0, 40.0, 40.0, 40.0)
    collision_force_thresholds: tuple[float, ...] = (40.0, 40.0, 40.0, 40.0, 40.0, 40.0)

    def __post_init__(self) -> None:
        for field in fields(self):
            value = getattr(self, field.name)
            if isinstance(field.default, bool):
                if not isinstance(value, bool):
                    raise TypeError(f"{field.name} must be a boolean")
                continue
            if isinstance(field.default, tuple):
                if not isinstance(value, tuple) or len(value) != len(field.default):
                    raise ValueError(
                        f"{field.name} must be a tuple of {len(field.default)} numbers"
                    )
                numbers = value
            else:
                numbers = (value,)
            if any(
                isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                for v in numbers
            ):
                raise ValueError(f"{field.name} must contain finite numbers")
        for lower, upper in (
            (self.joint_lower, self.joint_upper),
            (self.cartesian_lower, self.cartesian_upper),
        ):
            if any(low >= high for low, high in zip(lower, upper, strict=True)):
                raise ValueError("lower bounds must be below upper bounds")
        positive = (
            self.velocity_limit
            + self.torque_limit
            + self.collision_torque_thresholds
            + self.collision_force_thresholds
            + (self.elbow_velocity_limit, self.torque_filter_cutoff_hz)
        )
        if any(value <= 0.0 for value in positive):
            raise ValueError(
                "velocity, torque, collision limits and filter cutoff must be positive"
            )
        if self.target_interpolation_s < 0.0:
            raise ValueError("target_interpolation_s must not be negative")
        if min(self.joint_margin, self.velocity_margin, self.cartesian_margin) < 0.0:
            raise ValueError("soft-limit margins must not be negative")
