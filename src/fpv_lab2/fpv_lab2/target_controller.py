import math
from dataclasses import dataclass


@dataclass
class VelocityCommand:
    """3D linear velocity setpoint in local NED frame."""

    vx: float
    vy: float
    vz: float
    distance_xy: float
    reached: bool


class TargetNavigationController:
    """Proportional velocity controller for point-to-point UAV navigation."""

    def __init__(
        self,
        delta_x: float = 5.8,
        delta_y: float = 1.1,
        target_altitude: float = 4.5,
        kp_xy: float = 0.85,
        kp_z: float = 0.85,
        max_speed: float = 1.0,
        min_speed: float = 0.12,
        tolerance: float = 0.20,
    ) -> None:
        self.delta_x = delta_x
        self.delta_y = delta_y
        self.target_altitude = target_altitude
        self.kp_xy = kp_xy
        self.kp_z = kp_z
        self.max_speed = max_speed
        self.min_speed = min_speed
        self.tolerance = tolerance

        self.start_x = 0.0
        self.start_y = 0.0
        self.target_x = 0.0
        self.target_y = 0.0

    def set_start_position(self, x0: float, y0: float) -> tuple[float, float]:
        """Compute target coordinates according to x_target = x0 - dx, y_target = y0 - dy."""
        self.start_x = float(x0)
        self.start_y = float(y0)
        self.target_x = self.start_x - self.delta_x
        self.target_y = self.start_y - self.delta_y
        return self.target_x, self.target_y

    def compute_error(self, x: float, y: float) -> float:
        """Calculate Euclidean horizontal positioning error."""
        return math.hypot(self.target_x - x, self.target_y - y)

    def compute_velocity(self, x: float, y: float, z: float) -> VelocityCommand:
        """Calculate proportional velocity command toward the target point."""
        dx = self.target_x - x
        dy = self.target_y - y
        dz = self.target_altitude - z
        distance = math.hypot(dx, dy)

        if distance <= self.tolerance:
            return VelocityCommand(0.0, 0.0, 0.0, distance, True)

        speed = min(self.max_speed, max(self.min_speed, self.kp_xy * distance))
        vx = (dx / distance) * speed
        vy = (dy / distance) * speed
        vz = max(-0.5, min(0.5, self.kp_z * dz))
        return VelocityCommand(vx, vy, vz, distance, False)
