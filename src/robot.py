from dataclasses import dataclass
from math import atan2, cos, radians, sin, tan


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    heading: float = 0.0


@dataclass(frozen=True)
class DifferentialDrive:
    wheel_radius: float = 0.09
    wheel_track: float = 0.42
    max_wheel_speed: float = 9.0

    def wheel_speeds(self, linear: float, angular: float) -> tuple[float, float]:
        turn = angular * self.wheel_track / 2
        left = (linear - turn) / self.wheel_radius
        right = (linear + turn) / self.wheel_radius
        scale = max(1.0, abs(left) / self.max_wheel_speed, abs(right) / self.max_wheel_speed)
        return left / scale, right / scale

    def advance(self, pose: Pose, left: float, right: float, dt: float) -> Pose:
        linear = self.wheel_radius * (left + right) / 2
        angular = self.wheel_radius * (right - left) / self.wheel_track
        return advance_pose(pose, linear, angular, dt)


@dataclass(frozen=True)
class AckermannDrive:
    """Kinematic bicycle model with the pose at the rear axle."""

    wheelbase: float = 0.24
    max_steering: float = radians(15)

    @property
    def min_turn_radius(self) -> float:
        return self.wheelbase / tan(self.max_steering)

    def advance(self, pose: Pose, speed: float, steering: float, dt: float) -> Pose:
        steering = max(-self.max_steering, min(self.max_steering, steering))
        angular = speed * tan(steering) / self.wheelbase
        return advance_pose(pose, speed, angular, dt)


WheelSpeeds = tuple[float, float, float, float]


@dataclass(frozen=True)
class MecanumDrive:
    """Four X-pattern wheels, with body x forward and y to the left."""

    wheel_radius: float = 0.09
    half_wheelbase: float = 0.15
    half_track: float = 0.15
    max_wheel_speed: float = 9.0

    def wheel_speeds(self, forward: float, lateral: float, angular: float) -> WheelSpeeds:
        turn = (self.half_wheelbase + self.half_track) * angular
        front_left = (forward - lateral - turn) / self.wheel_radius
        front_right = (forward + lateral + turn) / self.wheel_radius
        rear_left = (forward + lateral - turn) / self.wheel_radius
        rear_right = (forward - lateral + turn) / self.wheel_radius
        peak = max(abs(front_left), abs(front_right), abs(rear_left), abs(rear_right))
        scale = max(1.0, peak / self.max_wheel_speed)
        return front_left / scale, front_right / scale, rear_left / scale, rear_right / scale

    def advance(self, pose: Pose, wheels: WheelSpeeds, dt: float) -> Pose:
        front_left, front_right, rear_left, rear_right = wheels
        factor = self.wheel_radius / 4
        forward = factor * (front_left + front_right + rear_left + rear_right)
        lateral = factor * (-front_left + front_right + rear_left - rear_right)
        angular = factor * (-front_left + front_right - rear_left + rear_right) / (
            self.half_wheelbase + self.half_track
        )
        return advance_pose(pose, forward, angular, dt, lateral=lateral)


def advance_pose(pose: Pose, linear: float, angular: float, dt: float, *, lateral: float = 0.0) -> Pose:
    heading = pose.heading + angular * dt
    if abs(angular) < 1e-10:
        x = pose.x + linear * dt * cos(pose.heading) - lateral * dt * sin(pose.heading)
        y = pose.y + linear * dt * sin(pose.heading) + lateral * dt * cos(pose.heading)
    else:
        delta_sin = sin(heading) - sin(pose.heading)
        delta_cos = cos(heading) - cos(pose.heading)
        x = pose.x + linear / angular * delta_sin + lateral / angular * delta_cos
        y = pose.y - linear / angular * delta_cos + lateral / angular * delta_sin
    return Pose(x, y, atan2(sin(heading), cos(heading)))
