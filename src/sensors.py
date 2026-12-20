from dataclasses import dataclass
from math import atan2, cos, inf, pi, radians, sin

from .geometry import box_entry
from .robot import Pose
from .scenario import Point, Rectangle, Scenario


DEFAULT_SENSOR_W = 1.50
SENSOR_MASS_KG = 0.30
SENSOR_COST_USD = 180.0
# Onboard computer that fuses the sensor streams. It runs while any sensor is fitted.
PROCESSOR_BASE_W = 1.0
PROCESSOR_PER_SENSOR_W = 0.5
PROCESSOR_MASS_KG = 0.40
PROCESSOR_COST_USD = 120.0


@dataclass(frozen=True)
class Sensor:
    name: str
    bearing: float
    offset: float = 0.20
    reach: float = 2.50
    power_w: float = DEFAULT_SENSOR_W
    mass_kg: float = SENSOR_MASS_KG
    cost_usd: float = SENSOR_COST_USD


FRONT = Sensor("front", 0.0)
LEFT = Sensor("left", radians(90))
RIGHT = Sensor("right", radians(-90))
REAR = Sensor("rear", pi)
RIGS = {
    "front": (FRONT,),
    "front-rear": (FRONT, REAR),
    "front-sides": (FRONT, LEFT, RIGHT),
    "all-round": (FRONT, LEFT, RIGHT, REAR),
}
SENSOR_LABELS = {"front": "Ön", "left": "Sol", "right": "Sağ", "rear": "Arka"}
RIG_LABELS = {"front": "Ön", "front-rear": "Ön + arka", "front-sides": "Ön + yan", "all-round": "Dört yön"}


def processing_w(sensors: tuple[Sensor, ...]) -> float:
    return PROCESSOR_BASE_W + PROCESSOR_PER_SENSOR_W * len(sensors) if sensors else 0.0


def rig_mass_kg(sensors: tuple[Sensor, ...]) -> float:
    return sum(sensor.mass_kg for sensor in sensors) + (PROCESSOR_MASS_KG if sensors else 0.0)


def rig_cost_usd(sensors: tuple[Sensor, ...]) -> float:
    return sum(sensor.cost_usd for sensor in sensors) + (PROCESSOR_COST_USD if sensors else 0.0)


def sees_behind(sensors: tuple[Sensor, ...]) -> bool:
    """True when a sensor faces backwards, which reversing manoeuvres require."""
    return any(abs(atan2(sin(sensor.bearing), cos(sensor.bearing))) > radians(135) for sensor in sensors)


@dataclass(frozen=True)
class Scan:
    sensor: Sensor
    origin: Point
    endpoints: tuple[Point, ...]
    sees_obstacle: bool


def scan(sensor: Sensor, pose: Pose, scenario: Scenario, obstacle: Rectangle | None) -> Scan:
    heading = pose.heading + sensor.bearing
    x = pose.x + sensor.offset * cos(heading)
    y = pose.y + sensor.offset * sin(heading)
    endpoints = []
    seen = False
    # 91 rays over a 90 degree field, including both edges.
    for angle in range(-45, 46):
        direction = heading + radians(angle)
        dx, dy = cos(direction), sin(direction)
        edge = min(
            ((scenario.width if dx > 0 else 0) - x) / dx if dx else inf,
            ((scenario.height if dy > 0 else 0) - y) / dy if dy else inf,
        )
        for wall in scenario.obstacles:
            wall_hit = box_entry(x, y, dx, dy, wall, min(edge, sensor.reach))
            if wall_hit is not None:
                edge = wall_hit
        if obstacle is not None:
            obstacle_hit = box_entry(x, y, dx, dy, obstacle, min(edge, sensor.reach))
            if obstacle_hit is not None and obstacle_hit < edge:
                seen = True
                edge = obstacle_hit
        distance = min(edge, sensor.reach)
        endpoints.append((x + distance * dx, y + distance * dy))
    return Scan(sensor, (x, y), tuple(endpoints), seen)
