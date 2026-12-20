import math
import unittest

from src.robot import AckermannDrive, DifferentialDrive, MecanumDrive, Pose
from src.scenario import DEFAULT_WIDTHS, Scenario, corner, s_corridor, t_junction
from src.sensors import RIGS
from src.simulator import ACCELERATION, DT, MAX_SPEED, Simulation


class DriveTests(unittest.TestCase):
    def test_ackermann_left_turn_ends_at_quarter_circle(self):
        drive = AckermannDrive()
        radius = drive.min_turn_radius
        pose = drive.advance(Pose(0, 0), 0.5, drive.max_steering, math.pi * radius)
        self.assertAlmostEqual(pose.x, radius)
        self.assertAlmostEqual(pose.y, radius)
        self.assertAlmostEqual(pose.heading, math.pi / 2)

    def test_mecanum_lateral_command_moves_in_robot_frame(self):
        drive = MecanumDrive()
        wheels = drive.wheel_speeds(0.0, 0.63, 0.0)
        for actual, expected in zip(wheels, (-7.0, 7.0, 7.0, -7.0)):
            self.assertAlmostEqual(actual, expected)
        pose = drive.advance(Pose(2.0, 3.0, math.pi / 2), wheels, 1.0)
        self.assertAlmostEqual(pose.x, 1.37)
        self.assertAlmostEqual(pose.y, 3.0)
        self.assertAlmostEqual(pose.heading, math.pi / 2)

    def test_mecanum_combined_command_respects_wheel_limit(self):
        drive = MecanumDrive()
        wheels = drive.wheel_speeds(0.7, 0.3, 0.5)
        self.assertAlmostEqual(max(map(abs, wheels)), drive.max_wheel_speed)
        # Saturation scales all wheel speeds equally and preserves the shape of the turn.
        pose = drive.advance(Pose(0, 0), wheels, (math.pi / 2) * (1.15 / 0.81) / 0.5)
        self.assertAlmostEqual(pose.x, (0.7 - 0.3) / 0.5)
        self.assertAlmostEqual(pose.y, (0.7 + 0.3) / 0.5)
        self.assertAlmostEqual(pose.heading, math.pi / 2)


class CornerTests(unittest.TestCase):
    def test_all_default_widths_and_drives(self):
        drives = (DifferentialDrive(), AckermannDrive(), MecanumDrive())
        expected = (
            ("blocked", "blocked", "blocked"),
            ("delivered", "collision", "delivered"),
            ("delivered", "collision", "delivered"),
            ("delivered", "delivered", "delivered"),
            ("delivered", "delivered", "delivered"),
        )
        for width, statuses in zip(DEFAULT_WIDTHS, expected):
            scenario = corner(width)
            for drive, status in zip(drives, statuses):
                with self.subTest(width=width, drive=type(drive).__name__):
                    sim = Simulation(scenario, drive)
                    events = []
                    while not sim.done:
                        sim.step()
                        if sim.event:
                            events.append(sim.event)
                    self.assertEqual(sim.status, status)
                    if status == "delivered":
                        self.assertEqual(events, ["pickup", "delivery"])
                        self.assertAlmostEqual(sim.pose.x, scenario.delivery[0])
                        self.assertAlmostEqual(sim.pose.y, scenario.delivery[1])
                    if isinstance(drive, MecanumDrive) and status == "delivered":
                        self.assertEqual(sim.pose.heading, scenario.start.heading)
                        self.assertAlmostEqual(sim.time, 16.15)
                        self.assertAlmostEqual(sim.distance, 8.6)


class ManoeuvreTests(unittest.TestCase):
    def drive_to_end(self, sim):
        samples = [sim.sample()]
        while not sim.done:
            sim.step()
            samples.append(sim.sample())
        return samples

    def test_ackermann_reverses_through_a_narrow_corner_only_with_a_rear_sensor(self):
        scenario = corner(0.75)
        blind = Simulation(scenario, AckermannDrive(), sensors=RIGS["front"], capture_scans=False)
        self.drive_to_end(blind)
        self.assertEqual(blind.status, "collision")
        seeing = Simulation(scenario, AckermannDrive(), sensors=RIGS["front-rear"], capture_scans=False)
        samples = self.drive_to_end(seeing)
        self.assertEqual(seeing.status, "delivered")
        self.assertEqual(seeing.reversals, 4)
        self.assertAlmostEqual(seeing.time, 23.9)
        self.assertTrue(any(row["speed_m_s"] < 0 for row in samples))
        self.assertAlmostEqual(seeing.pose.heading, math.pi / 2)

    def test_wide_corner_keeps_the_single_forward_arc(self):
        sim = Simulation(corner(1.0), AckermannDrive(), sensors=RIGS["front-rear"], capture_scans=False)
        self.drive_to_end(sim)
        self.assertEqual((sim.status, sim.reversals), ("delivered", 0))

    def test_speed_ramps_and_stops_at_stations(self):
        sim = Simulation(corner(1.0), DifferentialDrive())
        samples = self.drive_to_end(sim)
        speeds = [0.0] + [
            math.hypot(b["x_m"] - a["x_m"], b["y_m"] - a["y_m"]) / DT for a, b in zip(samples, samples[1:])
        ]
        self.assertLessEqual(max(speeds), MAX_SPEED + 1e-9)
        self.assertLessEqual(max(b - a for a, b in zip(speeds, speeds[1:])), ACCELERATION * DT + 1e-9)
        pickup = next(index for index, row in enumerate(samples) if row["event"] == "pickup")
        self.assertLess(speeds[pickup], 0.2)

    def test_round_trips_alternate_pickup_and_delivery(self):
        for drive in (DifferentialDrive(), MecanumDrive()):
            with self.subTest(drive=type(drive).__name__):
                sim = Simulation(corner(1.0), drive, trips=2)
                events = [row["event"] for row in self.drive_to_end(sim) if row["event"] not in ("", "start")]
                self.assertEqual(events, ["pickup", "delivery", "pickup", "delivery"])
                self.assertEqual((sim.status, sim.deliveries), ("delivered", 2))

    def test_ackermann_returns_backwards_and_needs_a_rear_sensor_for_it(self):
        blind = Simulation(corner(1.0), AckermannDrive(), sensors=RIGS["front"], capture_scans=False, trips=2)
        self.drive_to_end(blind)
        self.assertEqual((blind.status, blind.deliveries), ("needs_rear_sensor", 1))
        seeing = Simulation(corner(1.0), AckermannDrive(), sensors=RIGS["front-rear"], capture_scans=False,
                            trips=2)
        self.drive_to_end(seeing)
        self.assertEqual((seeing.status, seeing.deliveries), ("delivered", 2))
        self.assertAlmostEqual(seeing.pose.heading, math.pi / 2)


class SCorridorTests(unittest.TestCase):
    def run_to_end(self, drive, width, rig=()):
        sim = Simulation(s_corridor(width), drive, sensors=rig)
        while not sim.done:
            sim.step()
        return sim

    def test_ackermann_turns_left_then_right(self):
        sim = self.run_to_end(AckermannDrive(), 1.0)
        self.assertEqual(sim.status, "delivered")
        self.assertAlmostEqual(sim.pose.heading, 0.0, places=6)
        self.assertAlmostEqual(sim.pose.y, 5.2, places=6)

    def test_rear_sensor_reverses_through_both_narrow_corners(self):
        sim = self.run_to_end(AckermannDrive(), 0.75, RIGS["front-rear"])
        self.assertEqual(sim.status, "delivered")
        self.assertEqual(sim.reversals, 8)
        self.assertGreater(sim.pose.x, 8.9)

    def test_ackermann_rejects_a_route_that_is_not_square(self):
        diagonal = Scenario("diagonal", Pose(1.0, 1.0), ((2.0, 1.0), (4.0, 3.0)), ())
        with self.assertRaisesRegex(ValueError, "90 derecelik"):
            Simulation(diagonal, AckermannDrive())


class TJunctionTests(unittest.TestCase):
    def test_turn_shift_lets_ackermann_leave_a_junction_it_would_scrape(self):
        # Turning from the junction centre leaves the robot too far left for the 0,75 m arm;
        # the planner starts the manoeuvre a little earlier or later instead.
        sim = Simulation(t_junction(0.75), AckermannDrive(), sensors=RIGS["front-rear"])
        while not sim.done:
            sim.step()
        self.assertEqual(sim.status, "delivered")
        self.assertAlmostEqual(sim.pose.y, 6.4, places=6)

    def test_t_junction_width_is_checked(self):
        with self.assertRaisesRegex(ValueError, "T-kavşakta"):
            t_junction(3.5)


class MovingObstacleTests(unittest.TestCase):
    def test_obstacle_moves_after_it_appears_and_then_stops(self):
        from src.scenario import TimedObstacle
        cart = TimedObstacle((0.0, 0.0, 1.0, 1.0), 2.0, velocity=(0.5, 0.0), travel_s=4.0)
        self.assertEqual(cart.bounds_at(1.0), (0.0, 0.0, 1.0, 1.0))
        self.assertEqual(cart.bounds_at(4.0), (1.0, 0.0, 2.0, 1.0))
        self.assertEqual(cart.bounds_at(30.0), (2.0, 0.0, 3.0, 1.0))
        self.assertFalse(TimedObstacle((0.0, 0.0, 1.0, 1.0), 2.0).moving)


class YieldTests(unittest.TestCase):
    def test_static_obstacle_still_ends_the_run(self):
        sim = Simulation(corner(1.0, with_obstacle=True), DifferentialDrive(), sensors=RIGS["front-sides"])
        while not sim.done:
            sim.step()
        self.assertEqual(sim.status, "obstacle_detected")
        self.assertEqual(sim.waited, 0.0)

    def test_traffic_that_never_leaves_makes_the_robot_wait_until_the_time_limit(self):
        from dataclasses import replace
        from src.scenario import DEFAULT_T_OBSTACLE
        parked = replace(DEFAULT_T_OBSTACLE, travel_s=2.0)  # stops in the right arm, still in view
        scenario = replace(t_junction(1.0), timed_obstacle=parked)
        sim = Simulation(scenario, DifferentialDrive(), sensors=RIGS["front-sides"])
        while not sim.done:
            sim.step()
        self.assertEqual(sim.status, "timeout")
        self.assertGreater(sim.waited, 40.0)
