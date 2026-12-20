from dataclasses import dataclass, field
from math import atan2, cos, hypot, pi, radians, sin, sqrt

from .energy import PROFILES, EnergyBudget, load_speed_factor
from .geometry import box_entry
from .robot import AckermannDrive, DifferentialDrive, MecanumDrive, Pose, WheelSpeeds
from .scenario import DEMO, Point, Rectangle, Scenario
from .sensors import Scan, Sensor, processing_w, rig_mass_kg, scan, sees_behind


DT = 0.05
SIMULATION_LIMIT_S = 60.0
BODY_RADIUS = 0.28
MAX_SPEED = 0.7
# A robot that gave way moves on once its sensors have been clear of the traffic for this long.
YIELD_CLEAR_S = 1.0
# Linear acceleration and braking limit. Robots stop at stations and wherever they change direction.
ACCELERATION = 0.5
# Steering swings at this rate while an Ackermann robot stands between manoeuvre moves.
STEER_RATE = radians(60)
# Planned manoeuvres keep this much clearance on top of the footprint.
MANEUVER_MARGIN = 0.02
MANEUVER_STEP = 0.01
# Where a multi-point turn may start, relative to the corner along the incoming leg (m), in order of preference.
TURN_SHIFTS = (0.0, *(sign * step / 20 for step in range(1, 11) for sign in (1, -1)))
TOLERANCE = 1e-8
STOPPED_WHEELS = (0.0, 0.0, 0.0, 0.0)
TERMINAL = {
    "delivered", "blocked", "collision", "timeout", "obstacle_detected", "battery_depleted",
    "needs_rear_sensor",
}


@dataclass(frozen=True)
class Move:
    """One Ackermann plan item: drive an arc or line, or stand while the steering swings."""

    length: float = 0.0
    steering: float = 0.0
    direction: int = 1
    pause: float = 0.0
    event: str = ""
    stop: bool = False


@dataclass
class Simulation:
    scenario: Scenario = DEMO
    drive: DifferentialDrive | AckermannDrive | MecanumDrive = field(default_factory=DifferentialDrive)
    pose: Pose = field(init=False)
    steps: int = 0
    distance: float = 0.0
    target_index: int = 0
    status: str = "to_pickup"
    event: str = "start"
    left: float = 0.0
    right: float = 0.0
    sensors: tuple[Sensor, ...] = ()
    energy: EnergyBudget | None = None
    capture_scans: bool = True
    trips: int = 1
    scans: tuple[Scan, ...] = field(init=False, default=())
    first_detection: float | None = field(init=False, default=None)
    detecting_sensors: tuple[str, ...] = field(init=False, default=())
    deliveries: int = field(init=False, default=0)
    carrying: bool = field(init=False, default=False)
    reversals: int = field(init=False, default=0)
    # Seconds spent standing still to let moving traffic pass.
    waited: float = field(init=False, default=0.0)
    _resume_status: str = field(init=False, default="")
    _clear_for: float = field(init=False, default=0.0)
    _waypoints: tuple[tuple[Point, str], ...] = field(init=False, default=())
    _moves: tuple[Move, ...] = field(init=False, default=())
    _leg_distance: float = field(init=False, default=0.0)
    _pause_left: float = field(init=False, default=0.0)
    _velocity: float = field(init=False, default=0.0)
    _speed: float = field(init=False, default=0.0)
    _steering: float = field(init=False, default=0.0)
    _mecanum_wheels: WheelSpeeds = field(init=False, default=STOPPED_WHEELS)

    def __post_init__(self) -> None:
        if not isinstance(self.trips, int) or self.trips < 1:
            raise ValueError("Tur sayısı 1 veya daha büyük bir tam sayı olmalı.")
        self.pose = self.scenario.start
        if self.energy is not None:
            self.energy.rig_mass_kg = rig_mass_kg(self.sensors)
        if isinstance(self.drive, AckermannDrive):
            self._moves = self.ackermann_plan(self.drive)
        else:
            self._waypoints = self.waypoint_plan()
        if collides(self.scenario, self.pose, self.pose):
            self.stop("blocked")
        elif self.energy is not None and not self.energy.remaining_j:
            self.stop("battery_depleted")
        if not self.done:
            self.update_sensors()

    # Planning -----------------------------------------------------------------

    def waypoint_plan(self) -> tuple[tuple[Point, str], ...]:
        route = self.scenario.route
        events = {0: "pickup", len(route) - 1: "delivery"}
        outbound = [(point, events.get(index, "")) for index, point in enumerate(route)]
        back = [(point, events.get(index, "")) for index, point in reversed(list(enumerate(route[:-1])))]
        plan = list(outbound)
        for _ in range(self.trips - 1):
            plan += back + outbound[1:]
        return tuple(plan)

    def legs(self) -> list[tuple[float, float, float]]:
        """Route legs as (unit x, unit y, length); Ackermann plans need straight, axis-aligned legs."""
        points = ((self.scenario.start.x, self.scenario.start.y), *self.scenario.route)
        legs = []
        for (ax, ay), (bx, by) in zip(points, points[1:]):
            length = hypot(bx - ax, by - ay)
            if length <= TOLERANCE or min(abs(bx - ax), abs(by - ay)) > TOLERANCE:
                raise ValueError("Ackermann modeli yalnız 90 derecelik köşelerden oluşan rotaları kullanır.")
            legs.append(((bx - ax) / length, (by - ay) / length, length))
        approach, *route_legs = legs
        if approach[:2] != route_legs[0][:2]:
            raise ValueError("Ackermann başlangıcı ilk koridorla aynı doğrultuda olmalı.")
        return legs

    @staticmethod
    def turn_sign(before: tuple[float, float, float], after: tuple[float, float, float]) -> int:
        """+1 for a left turn, -1 for a right turn between two legs."""
        cross = before[0] * after[1] - before[1] * after[0]
        if abs(cross) < 0.5:
            raise ValueError("Ackermann rotasında her köşe 90 derece olmalı.")
        return 1 if cross > 0 else -1

    def ackermann_plan(self, drive: AckermannDrive) -> tuple[Move, ...]:
        approach_leg, *legs = self.legs()
        radius = drive.min_turn_radius
        approach = Move(approach_leg[2], event="pickup")
        outbound = []
        for index, leg in enumerate(legs):
            length = leg[2] - radius * (index > 0) - radius * (index < len(legs) - 1)
            outbound.append(Move(length, event="delivery" if index == len(legs) - 1 else ""))
            if index < len(legs) - 1:
                sign = self.turn_sign(leg, legs[index + 1])
                outbound.append(Move(pi * radius / 2, sign * drive.max_steering))
        if any(move.length <= 0 for move in (approach, *outbound)):
            raise ValueError("İstasyonlar ile köşe arasında Ackermann dönüşü için yer yok.")
        if sees_behind(self.sensors) and not self.arc_fits(drive, outbound):
            outbound = self.multi_point_turn(drive) or outbound
        plan = [approach, *outbound]
        for _ in range(self.trips - 1):
            back = [replace_move(move, direction=-move.direction, event="") for move in reversed(outbound)]
            back[-1] = replace_move(back[-1], event="pickup")
            plan += back + outbound
        return finish_plan(plan)

    def arc_fits(self, drive: AckermannDrive, moves: list[Move]) -> bool:
        ux, uy, _ = self.legs()[1]
        pose = Pose(self.scenario.pickup[0], self.scenario.pickup[1], atan2(uy, ux))
        for move in moves:
            travelled = 0.0
            while travelled < move.length - TOLERANCE:
                step = min(MAX_SPEED * DT, move.length - travelled)
                candidate = drive.advance(pose, step, move.steering, 1.0)
                if collides(self.scenario, pose, candidate, BODY_RADIUS + arc_padding(drive, move, step)):
                    return False
                pose, travelled = candidate, travelled + step
        return True

    def multi_point_turn(self, drive: AckermannDrive) -> list[Move] | None:
        """At every corner: drive to it, then forward and reverse arcs until the robot faces the next leg.

        The arcs leave the robot off the next leg's centre line. When that offset would scrape a wall on
        the way out, the robot stops a little before or after the corner instead and turns from there.
        """
        _, *legs = self.legs()
        route = self.scenario.route
        clearance = BODY_RADIUS + MANEUVER_MARGIN
        pose = Pose(route[0][0], route[0][1], atan2(legs[0][1], legs[0][0]))
        moves = []
        for index, leg in enumerate(legs):
            ux, uy, _ = leg
            target_x, target_y = route[index + 1]
            if index == len(legs) - 1:
                along = (target_x - pose.x) * ux + (target_y - pose.y) * uy
                end = Pose(target_x if ux else pose.x, target_y if uy else pose.y, pose.heading)
                if along <= 0 or collides(self.scenario, pose, end, clearance):
                    return None
                moves.append(Move(along, event="delivery"))
                return moves
            following = legs[index + 1]
            next_x, next_y = route[index + 2]
            for shift in TURN_SHIFTS:
                stop_x, stop_y = target_x - shift * ux, target_y - shift * uy
                along = (stop_x - pose.x) * ux + (stop_y - pose.y) * uy
                corner = Pose(stop_x if ux else pose.x, stop_y if uy else pose.y, pose.heading)
                if along <= 0 or collides(self.scenario, pose, corner, clearance):
                    continue
                turned = self.turn_on_the_spot(drive, corner, self.turn_sign(leg, following),
                                               atan2(following[1], following[0]))
                if turned is None:
                    continue
                arcs, facing = turned
                ahead = Pose(next_x if following[0] else facing.x, next_y if following[1] else facing.y,
                             facing.heading)
                if collides(self.scenario, facing, ahead, clearance):
                    continue
                moves += [Move(along, stop=True), *arcs]
                pose = facing
                break
            else:
                return None
        return moves

    def turn_on_the_spot(self, drive: AckermannDrive, pose: Pose, sign: int,
                         target: float) -> tuple[list[Move], Pose] | None:
        """Alternate full-lock forward and reverse arcs until the heading reaches target."""
        radius = drive.min_turn_radius
        clearance = BODY_RADIUS + MANEUVER_MARGIN
        moves = []
        direction = 1
        for _ in range(60):
            remaining = sign * (target - pose.heading)
            if remaining < -pi:
                remaining += 2 * pi
            elif remaining > pi:
                remaining -= 2 * pi
            if remaining <= TOLERANCE:
                return moves, pose
            limit, length = radius * remaining, 0.0
            steering = sign * direction * drive.max_steering
            while length < limit - TOLERANCE:
                step = min(MANEUVER_STEP, limit - length)
                candidate = drive.advance(pose, direction * step, steering, 1.0)
                padding = 2 * radius * sin(step / (4 * radius)) ** 2
                if collides(self.scenario, pose, candidate, clearance + padding):
                    break
                pose, length = candidate, length + step
            if length <= TOLERANCE:
                return None
            moves.append(Move(length, steering, direction))
            direction = -direction
        return None

    # Stepping -----------------------------------------------------------------

    @property
    def done(self) -> bool:
        return self.status in TERMINAL

    @property
    def time(self) -> float:
        return self.steps * DT

    @property
    def time_limit(self) -> float:
        return SIMULATION_LIMIT_S * self.trips

    @property
    def carried_load_kg(self) -> float:
        if self.energy is not None and self.carrying:
            return self.energy.payload_kg
        return 0.0

    @property
    def load_waiting(self) -> bool:
        """The load stands at the pickup station."""
        return not self.carrying and self.status != "delivered"

    @property
    def speed_factor(self) -> float:
        return load_speed_factor(self.carried_load_kg)

    @property
    def sensor_power_w(self) -> float:
        return sum(sensor.power_w for sensor in self.sensors)

    @property
    def compute_power_w(self) -> float:
        return processing_w(self.sensors)

    @property
    def active_obstacle(self) -> Rectangle | None:
        obstacle = self.scenario.timed_obstacle
        if obstacle is not None and self.time >= obstacle.appears_at:
            x1, y1, x2, y2 = obstacle.bounds_at(self.time)
            # Moving traffic that has driven off the map is gone.
            if x2 <= 0 or y2 <= 0 or x1 >= self.scenario.width or y1 >= self.scenario.height:
                return None
            return x1, y1, x2, y2
        return None

    def step(self) -> None:
        if self.done:
            return
        self.steps += 1
        self.event = ""
        if self.time >= self.time_limit:
            if self.pay_motion(self.pose, 0.0, 0.0):
                self.stop("timeout")
            return

        if self.status == "yielding":
            self.step_yielding()
            return
        if isinstance(self.drive, AckermannDrive):
            self.step_ackermann(self.drive)
        else:
            self.step_waypoint(self.drive)
        if self.status != "battery_depleted":
            self.update_sensors()

    def step_yielding(self) -> None:
        """Stand still while moving traffic is in view; move on once no sensor sees it."""
        if not self.pay_motion(self.pose, 0.0, 0.0):
            return
        self.waited += DT
        if collides(self.scenario, self.pose, self.pose, extra=self.active_obstacle):
            self.stop("collision")
            return
        self.update_sensors()
        if self.status != "yielding":
            return
        if any(reading.sees_obstacle for reading in self.scans):
            self._clear_for = 0.0
        else:
            self._clear_for += DT
            if self._clear_for >= YIELD_CLEAR_S - TOLERANCE:
                self.status, self.event = self._resume_status, "resume"

    def update_sensors(self) -> None:
        if not self.sensors or (not self.capture_scans and self.scenario.timed_obstacle is None):
            return
        obstacle = self.active_obstacle
        self.scans = tuple(scan(sensor, self.pose, self.scenario, obstacle) for sensor in self.sensors)
        seen = tuple(reading.sensor.name for reading in self.scans if reading.sees_obstacle)
        if not seen or self.done:
            return
        if self.first_detection is None:
            self.first_detection = self.time
            self.detecting_sensors = seen
        if self.scenario.timed_obstacle.moving:
            # Traffic: give way and wait for it to pass instead of ending the run.
            if self.status != "yielding":
                self._resume_status = self.status
                self.status = self.event = "yielding"
                self._clear_for = 0.0
                self._velocity = self._speed = 0.0
                self.left = self.right = 0.0
                self._mecanum_wheels = STOPPED_WHEELS
        elif self.first_detection == self.time:
            self.stop("obstacle_detected")

    def next_speed(self, to_stop: float) -> float:
        """Speed for this step: accelerate, cruise, or brake so the robot stops after to_stop metres."""
        limit = MAX_SPEED * self.speed_factor
        return min(limit, self._velocity + ACCELERATION * DT, sqrt(2 * ACCELERATION * max(0.0, to_stop)))

    def step_waypoint(self, drive: DifferentialDrive | MecanumDrive) -> None:
        (target_x, target_y), _ = self._waypoints[self.target_index]
        dx, dy = target_x - self.pose.x, target_y - self.pose.y
        distance = hypot(dx, dy)

        if isinstance(drive, MecanumDrive):
            # Transform the world-space waypoint command into the robot frame.
            speed = self.next_speed(distance)
            scale = speed / max(distance, speed * DT, TOLERANCE)
            c, s = cos(self.pose.heading), sin(self.pose.heading)
            forward = (c * dx + s * dy) * scale
            lateral = (-s * dx + c * dy) * scale
            self._mecanum_wheels = drive.wheel_speeds(forward, lateral, 0.0)
            candidate = drive.advance(self.pose, self._mecanum_wheels, DT)
        else:
            candidate = self.advance_differential(drive, dx, dy, distance)

        travelled = hypot(candidate.x - self.pose.x, candidate.y - self.pose.y)
        if not self.apply_motion(candidate, travelled, travelled / DT):
            return

        if hypot(target_x - self.pose.x, target_y - self.pose.y) <= TOLERANCE:
            self._velocity = 0.0
            self.complete_leg()

    def advance_differential(self, drive: DifferentialDrive, dx: float, dy: float, distance: float) -> Pose:
        desired_heading = atan2(dy, dx)
        error = desired_heading - self.pose.heading
        error = atan2(sin(error), cos(error))
        if abs(error) > TOLERANCE and distance > TOLERANCE:
            linear = 0.0
            turn_limit = 1.8 * self.speed_factor
            angular = max(-turn_limit, min(turn_limit, error / DT))
        else:
            linear = min(self.next_speed(distance), distance / DT)
            angular = 0.0

        self.left, self.right = drive.wheel_speeds(linear, angular)
        return drive.advance(self.pose, self.left, self.right, DT)

    def distance_to_stop(self) -> float:
        move = self._moves[self.target_index]
        total = move.length - self._leg_distance
        index = self.target_index
        while not self._moves[index].stop and index + 1 < len(self._moves):
            index += 1
            total += self._moves[index].length
        return total

    def step_ackermann(self, drive: AckermannDrive) -> None:
        move = self._moves[self.target_index]
        if move.direction < 0 and not sees_behind(self.sensors):
            # Reversing without seeing behind the robot is not allowed in the facility.
            if self.pay_motion(self.pose, 0.0, 0.0):
                self.stop("needs_rear_sensor")
            return
        if move.pause:
            if not self.pay_motion(self.pose, 0.0, 0.0):
                return
            self._speed, self._steering = 0.0, move.steering
            self._pause_left -= DT
            if self._pause_left <= TOLERANCE:
                self.complete_leg()
            return

        speed = self.next_speed(self.distance_to_stop())
        distance = min(speed * DT, move.length - self._leg_distance)
        candidate = drive.advance(self.pose, move.direction * distance, move.steering, 1.0)
        padding = arc_padding(drive, move, distance)
        if not self.apply_motion(candidate, distance, distance / DT, BODY_RADIUS + padding):
            return

        self._speed, self._steering = move.direction * distance / DT, move.steering
        self._leg_distance += distance
        if self._leg_distance >= move.length - TOLERANCE:
            self._leg_distance = 0.0
            if move.stop:
                self._velocity = 0.0
            self.complete_leg()

    def apply_motion(self, candidate: Pose, distance: float, speed: float, radius: float = BODY_RADIUS) -> bool:
        if collides(self.scenario, self.pose, candidate, radius, extra=self.active_obstacle):
            if self.pay_motion(self.pose, 0.0, 0.0):
                self.stop("collision")
            return False
        if not self.pay_motion(candidate, distance, speed):
            return False
        self.distance += distance
        self.pose = candidate
        self._velocity = speed
        return True

    def pay_motion(self, candidate: Pose, distance: float, speed: float) -> bool:
        if self.energy is None:
            return True
        change = candidate.heading - self.pose.heading
        turn = abs(atan2(sin(change), cos(change)))
        lateral = abs(
            (candidate.y - self.pose.y) * cos(self.pose.heading)
            - (candidate.x - self.pose.x) * sin(self.pose.heading)
        )
        if self.energy.pay_step(
            PROFILES[type(self.drive)], load_kg=self.carried_load_kg, distance_m=distance,
            lateral_m=lateral, turn_rad=turn, sensor_w=self.sensor_power_w,
            compute_w=self.compute_power_w, seconds=DT,
            speed_before=self._velocity, speed_after=speed,
        ):
            return True
        # A step whose energy cannot be paid does not advance the clock or pose.
        self.steps -= 1
        self.stop("battery_depleted")
        return False

    def complete_leg(self) -> None:
        if self._moves:
            event = self._moves[self.target_index].event
            count = len(self._moves)
        else:
            _, event = self._waypoints[self.target_index]
            count = len(self._waypoints)
        self.target_index += 1
        if self._moves and self.target_index < count:
            following = self._moves[self.target_index]
            if following.pause:
                self._pause_left = following.pause
            if following.direction != self._moves[self.target_index - 1].direction:
                self.reversals += 1
        if event == "pickup":
            self.carrying = True
            self.status, self.event = "carrying", "pickup"
        elif event == "delivery":
            self.carrying = False
            self.deliveries += 1
            if self.deliveries == self.trips:
                self.status, self.event = "delivered", "delivery"
            else:
                self.status, self.event = "to_pickup", "delivery"
        if self.target_index == count and self.status != "delivered":
            self.status = self.event = "delivered"

    def stop(self, reason: str) -> None:
        self.status = self.event = reason
        self.left = self.right = 0.0
        self._velocity = self._speed = self._steering = 0.0
        self._mecanum_wheels = STOPPED_WHEELS

    def sample(self) -> dict[str, float | int | str]:
        if isinstance(self.drive, AckermannDrive):
            motion = {
                "speed_m_s": round(self._speed, 6),
                "steering_rad": round(self._steering, 6),
            }
        elif isinstance(self.drive, MecanumDrive):
            front_left, front_right, rear_left, rear_right = self._mecanum_wheels
            motion = {
                "front_left_rad_s": round(front_left, 6),
                "front_right_rad_s": round(front_right, 6),
                "rear_left_rad_s": round(rear_left, 6),
                "rear_right_rad_s": round(rear_right, 6),
            }
        else:
            motion = {
                "left_rad_s": round(self.left, 6),
                "right_rad_s": round(self.right, 6),
            }
        sample = {
            "step": self.steps,
            "time_s": round(self.time, 3),
            "x_m": round(self.pose.x, 6),
            "y_m": round(self.pose.y, 6),
            "heading_rad": round(self.pose.heading, 6),
            **motion,
            "distance_m": round(self.distance, 6),
            "status": self.status,
            "event": self.event,
        }
        if self.trips > 1:
            sample["deliveries"] = self.deliveries
        if self.sensors:
            sample.update({
                "obstacle_active": int(self.active_obstacle is not None),
                "detected_by": "+".join(self.detecting_sensors),
            })
        if self.energy is not None:
            sample.update({"carried_load_kg": self.carried_load_kg, **self.energy.measurements()})
        return sample


def replace_move(move: Move, **changes) -> Move:
    return Move(**{**move.__dict__, **changes})


def finish_plan(moves: list[Move]) -> tuple[Move, ...]:
    """Mark where the robot must stand still and add the steering swings made while it stands."""
    planned: list[Move] = []
    for index, move in enumerate(moves):
        following = moves[index + 1] if index + 1 < len(moves) else None
        stop = (move.stop or following is None or bool(move.event)
                or following.direction != move.direction)
        planned.append(replace_move(move, stop=stop))
        if stop and following is not None and following.steering != move.steering:
            swing = abs(following.steering - move.steering) / STEER_RATE
            planned.append(Move(pause=swing, steering=following.steering, direction=following.direction,
                                stop=True))
    return tuple(planned)


def arc_padding(drive: AckermannDrive, move: Move, distance: float) -> float:
    # A turn deviates from its chord by at most the sagitta. Include that
    # distance in the swept radius so the chord test covers the whole arc.
    if not move.steering:
        return 0.0
    radius = drive.min_turn_radius
    return 2 * radius * sin(distance / (4 * radius)) ** 2


def collides(
    scenario: Scenario, start: Pose, end: Pose, radius: float = BODY_RADIUS, *,
    extra: Rectangle | None = None,
) -> bool:
    for pose in (start, end):
        if not (radius < pose.x < scenario.width - radius
                and radius < pose.y < scenario.height - radius):
            return True

    dx, dy = end.x - start.x, end.y - start.y
    length_squared = dx * dx + dy * dy
    obstacles = scenario.obstacles if extra is None else (*scenario.obstacles, extra)
    for x1, y1, x2, y2 in obstacles:
        # A rectangle expanded by a disk is two crossing strips and four round corners.
        strips = ((x1 - radius, y1, x2 + radius, y2), (x1, y1 - radius, x2, y2 + radius))
        if any(box_entry(start.x, start.y, dx, dy, strip, 1.0) is not None for strip in strips):
            return True
        for x, y in ((x1, y1), (x1, y2), (x2, y1), (x2, y2)):
            fraction = 0.0
            if length_squared:
                projection = ((x - start.x) * dx + (y - start.y) * dy) / length_squared
                fraction = max(0.0, min(1.0, projection))
            if hypot(start.x + fraction * dx - x, start.y + fraction * dy - y) <= radius:
                return True
    return False
