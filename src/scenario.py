from dataclasses import dataclass
from math import isfinite

from .robot import Pose


Point = tuple[float, float]
Rectangle = tuple[float, float, float, float]


@dataclass(frozen=True)
class TimedObstacle:
    bounds: Rectangle
    appears_at: float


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
