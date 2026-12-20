from dataclasses import dataclass, field
from math import isfinite, sqrt

from .robot import AckermannDrive, DifferentialDrive, MecanumDrive


DEFAULT_LOADS = (0.0, 10.0, 25.0)
DEFAULT_BATTERY_WH = 0.120
JOULES_PER_WH = 3600
BASE_MASS_KG = 18.0
GRAVITY = 9.81
ROLLING_COEFFICIENT = 0.035
ROLLING_FORCE_PER_KG = ROLLING_COEFFICIENT * GRAVITY
DRIVE_IDLE_W = 6.0
WHEEL_RADIUS_M = 0.09


@dataclass(frozen=True)
class MotionProfile:
    efficiency: float
    turning_m_per_rad: float
    lateral_multiplier: float = 1.0
    # Traction motors that share the drive force, and the drive train's assumed price.
    actuators: int = 2
    cost_usd: float = 0.0


PROFILES = {
    DifferentialDrive: MotionProfile(0.72, 0.21, actuators=2, cost_usd=1200.0),
    # One rear traction motor behind a differential, plus a steering servo that does not drive.
    AckermannDrive: MotionProfile(0.78, 0.05, actuators=1, cost_usd=1100.0),
    MecanumDrive: MotionProfile(0.60, 0.20, 1.4, actuators=4, cost_usd=1900.0),
}


def load_speed_factor(load_kg: float) -> float:
    return sqrt(BASE_MASS_KG / (BASE_MASS_KG + load_kg))


@dataclass
class EnergyBudget:
    payload_kg: float = 0.0
    battery_wh: float = DEFAULT_BATTERY_WH
    idle_w: float = DRIVE_IDLE_W
    # Sensors and their processor ride on the robot for the whole task.
    rig_mass_kg: float = 0.0
    motion_j: float = field(init=False, default=0.0)
    sensor_j: float = field(init=False, default=0.0)
    compute_j: float = field(init=False, default=0.0)
    peak_torque_nm: float = field(init=False, default=0.0)

    def __post_init__(self) -> None:
        if not isfinite(self.payload_kg) or self.payload_kg < 0:
            raise ValueError("Yük sonlu ve sıfır veya daha büyük olmalı (kg).")
        if not isfinite(self.battery_wh * JOULES_PER_WH) or self.battery_wh < 0:
            raise ValueError("Batarya bütçesi sonlu ve sıfır veya daha büyük olmalı (Wh).")
        if not isfinite(self.idle_w) or self.idle_w < 0:
            raise ValueError("Taban güç sonlu ve sıfır veya daha büyük olmalı (W).")
        if not isfinite(self.rig_mass_kg) or self.rig_mass_kg < 0:
            raise ValueError("Sensör kütlesi sonlu ve sıfır veya daha büyük olmalı (kg).")

    @property
    def remaining_j(self) -> float:
        return max(0.0, self.battery_wh * JOULES_PER_WH - self.motion_j - self.sensor_j - self.compute_j)

    def mass_kg(self, load_kg: float) -> float:
        return BASE_MASS_KG + self.rig_mass_kg + load_kg

    def pay_step(
        self, profile: MotionProfile, *, load_kg: float, distance_m: float,
        lateral_m: float, turn_rad: float, sensor_w: float, seconds: float,
        compute_w: float = 0.0, speed_before: float = 0.0, speed_after: float = 0.0,
    ) -> bool:
        mass = self.mass_kg(load_kg)
        equivalent_m = (
            distance_m + (profile.lateral_multiplier - 1) * lateral_m
            + profile.turning_m_per_rad * turn_rad
        )
        rolling_j = mass * ROLLING_FORCE_PER_KG * equivalent_m
        # Speeding up stores kinetic energy; braking returns none of it (no regeneration).
        accel_j = max(0.0, 0.5 * mass * (speed_after ** 2 - speed_before ** 2))
        drive_j = self.idle_w * seconds + (rolling_j + accel_j) / profile.efficiency
        sensor_j = sensor_w * seconds
        compute_j = compute_w * seconds
        if drive_j + sensor_j + compute_j > self.remaining_j:
            return False
        self.motion_j += drive_j
        self.sensor_j += sensor_j
        self.compute_j += compute_j
        # Wheel path of the step: travel, or the wheel arc of an in-place turn.
        path = max(distance_m, profile.turning_m_per_rad * turn_rad)
        if path > 0:
            force = (rolling_j + accel_j) / path
            torque = force * WHEEL_RADIUS_M / (profile.efficiency * profile.actuators)
            self.peak_torque_nm = max(self.peak_torque_nm, torque)
        return True

    def measurements(self) -> dict[str, float]:
        return {
            "motion_wh": round(self.motion_j / JOULES_PER_WH, 9),
            "sensor_wh": round(self.sensor_j / JOULES_PER_WH, 9),
            "compute_wh": round(self.compute_j / JOULES_PER_WH, 9),
            "battery_remaining_wh": round(self.remaining_j / JOULES_PER_WH, 9),
        }
