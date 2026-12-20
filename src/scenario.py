from dataclasses import dataclass
from math import isfinite

from .robot import Pose


Point = tuple[float, float]
Rectangle = tuple[float, float, float, float]


@dataclass(frozen=True)
class TimedObstacle:
    """An obstacle that appears at a set time; with a velocity it then moves for travel_s seconds."""

    bounds: Rectangle
    appears_at: float
    velocity: Point = (0.0, 0.0)
    travel_s: float = 0.0

    @property
    def moving(self) -> bool:
        return self.travel_s > 0 and self.velocity != (0.0, 0.0)

    def bounds_at(self, time: float) -> Rectangle:
        """Where the obstacle is at a given time after it has appeared."""
        moved = max(0.0, min(time - self.appears_at, self.travel_s)) if self.moving else 0.0
        dx, dy = self.velocity[0] * moved, self.velocity[1] * moved
        x1, y1, x2, y2 = self.bounds
        return x1 + dx, y1 + dy, x2 + dx, y2 + dy


@dataclass(frozen=True)
class Scenario:
    name: str
    start: Pose
    route: tuple[Point, ...]
    obstacles: tuple[Rectangle, ...]
    width: float = 10.0
    height: float = 7.0
    corridor_width: float | None = None
    timed_obstacle: TimedObstacle | None = None

    @property
    def pickup(self) -> Point:
        return self.route[0]

    @property
    def delivery(self) -> Point:
        return self.route[-1]


DEMO = Scenario(
    name="demo",
    start=Pose(1.0, 1.0),
    route=((2.0, 2.0), (2.0, 3.5), (8.7, 3.5), (8.7, 5.1)),
    obstacles=((3.4, 1.25, 6.6, 2.9), (3.4, 4.1, 6.6, 5.75)),
)

DEFAULT_WIDTHS = (0.50, 0.75, 0.90, 1.00, 1.30)
CORNER_X, CORNER_Y = 6.0, 2.4
DEFAULT_CORNER_OBSTACLE = TimedObstacle(
    bounds=(CORNER_X - 0.15, CORNER_Y + 1.15, CORNER_X + 0.15, CORNER_Y + 1.45),
    appears_at=6.5,
)


def corner(corridor_width: float, *, with_obstacle: bool = False) -> Scenario:
    """Make a 90-degree left turn with the same stations at every width."""
    if not isfinite(corridor_width) or not 0 < corridor_width <= 4.0:
        raise ValueError("Koridor genişliği 0 ile 4 m arasında olmalı (4 dahil).")

    center_x, center_y = CORNER_X, CORNER_Y
    half = corridor_width / 2
    return Scenario(
        name="corner",
        start=Pose(1.0, center_y),
        route=((2.0, center_y), (center_x, center_y), (center_x, 6.0)),
        obstacles=(
            (0.0, 0.0, 10.0, center_y - half),
            (0.0, center_y + half, center_x - half, 7.0),
            (center_x + half, center_y - half, 10.0, 7.0),
        ),
        corridor_width=corridor_width,
        timed_obstacle=DEFAULT_CORNER_OBSTACLE if with_obstacle else None,
    )


# S-corridor: a left turn, a short climb, then a right turn into the delivery corridor.
S_FIRST_X, S_LOW_Y, S_HIGH_Y = 5.5, 1.8, 5.2
DEFAULT_S_OBSTACLE = TimedObstacle(
    bounds=(S_FIRST_X + 1.35, S_HIGH_Y - 0.15, S_FIRST_X + 1.65, S_HIGH_Y + 0.15),
    appears_at=9.0,
)


def s_corridor(corridor_width: float, *, with_obstacle: bool = False) -> Scenario:
    """Two 90-degree turns, left then right, with the stations on the outer legs."""
    if not isfinite(corridor_width) or not 0 < corridor_width <= 2.0:
        raise ValueError("S-koridorda genişlik 0 ile 2 m arasında olmalı (2 dahil).")

    turn_x, low_y, high_y = S_FIRST_X, S_LOW_Y, S_HIGH_Y
    half = corridor_width / 2
    return Scenario(
        name="s_corridor",
        start=Pose(1.0, low_y),
        route=((2.0, low_y), (turn_x, low_y), (turn_x, high_y), (9.0, high_y)),
        obstacles=(
            (0.0, 0.0, 10.0, low_y - half),
            (0.0, low_y + half, turn_x - half, 7.0),
            (turn_x - half, high_y + half, 10.0, 7.0),
            (turn_x + half, low_y - half, 10.0, high_y - half),
        ),
        corridor_width=corridor_width,
        timed_obstacle=DEFAULT_S_OBSTACLE if with_obstacle else None,
    )


# T-junction: the corridor meets a cross aisle; the robot turns left and traffic can come up the right arm.
T_JUNCTION_X, T_JUNCTION_Y, T_DELIVERY_Y = 6.0, 3.4, 6.4
# Cross traffic: a cart rolls up the open right arm at 0,5 m/s, crosses the junction and leaves
# the map through the robot's own arm, so a robot that gave way can follow it afterwards.
T_TRAFFIC_START_Y, T_TRAFFIC_SPEED = 1.0, 0.5
DEFAULT_T_OBSTACLE = TimedObstacle(
    bounds=(T_JUNCTION_X - 0.15, T_TRAFFIC_START_Y - 0.15, T_JUNCTION_X + 0.15, T_TRAFFIC_START_Y + 0.15),
    appears_at=6.0,
    velocity=(0.0, T_TRAFFIC_SPEED),
    travel_s=(7.0 + 0.5 - T_TRAFFIC_START_Y) / T_TRAFFIC_SPEED,
)


def t_junction(corridor_width: float, *, with_obstacle: bool = False) -> Scenario:
    """A left turn at a T-junction whose other arm runs on to the bottom edge of the map."""
    if not isfinite(corridor_width) or not 0 < corridor_width <= 3.0:
        raise ValueError("T-kavşakta genişlik 0 ile 3 m arasında olmalı (3 dahil).")

    junction_x, junction_y = T_JUNCTION_X, T_JUNCTION_Y
    half = corridor_width / 2
    return Scenario(
        name="t_junction",
        start=Pose(1.0, junction_y),
        route=((2.0, junction_y), (junction_x, junction_y), (junction_x, T_DELIVERY_Y)),
        obstacles=(
            (0.0, 0.0, junction_x - half, junction_y - half),
            (0.0, junction_y + half, junction_x - half, 7.0),
            (junction_x + half, 0.0, 10.0, 7.0),
        ),
        corridor_width=corridor_width,
        timed_obstacle=DEFAULT_T_OBSTACLE if with_obstacle else None,
    )


LAYOUTS = {"corner": corner, "s_corridor": s_corridor, "t_junction": t_junction}
LAYOUT_LABELS = {"corner": "Tek köşe", "s_corridor": "S-koridor", "t_junction": "T-kavşak"}
DEFAULT_OBSTACLES = {"corner": DEFAULT_CORNER_OBSTACLE, "s_corridor": DEFAULT_S_OBSTACLE,
                     "t_junction": DEFAULT_T_OBSTACLE}
