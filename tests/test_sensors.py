import unittest
from dataclasses import replace

from src.robot import MecanumDrive, Pose
from src.scenario import corner
from src.sensors import FRONT, RIGS, scan
from src.simulator import Simulation


class SensorTests(unittest.TestCase):
    def test_wall_clips_fan_and_occludes_obstacle(self):
        open_map = replace(corner(1.0), obstacles=())
        wall_map = replace(open_map, obstacles=((2.0, 1.0, 2.2, 3.0),))
        pose = Pose(1.0, 2.0)
        obstacle = (2.5, 1.9, 2.7, 2.1)
        clear = scan(FRONT, pose, open_map, obstacle)
        blocked = scan(FRONT, pose, wall_map, obstacle)
        self.assertTrue(clear.sees_obstacle)
        self.assertFalse(blocked.sees_obstacle)
        self.assertAlmostEqual(clear.endpoints[45][0], 2.5)
        self.assertAlmostEqual(blocked.endpoints[45][0], 2.0)

    def test_front_field_and_range_limit(self):
        scenario = replace(corner(1.0), obstacles=())
        pose = Pose(4.0, 3.0)
        beside = (3.9, 4.0, 4.1, 4.2)
        distant = (7.0, 2.9, 7.2, 3.1)
        self.assertFalse(scan(FRONT, pose, scenario, beside).sees_obstacle)
        self.assertFalse(scan(FRONT, pose, scenario, distant).sees_obstacle)
        self.assertTrue(scan(RIGS["front-sides"][1], pose, scenario, beside).sees_obstacle)

    def test_both_rigs_measure_the_same_spawn_event(self):
        scenario = corner(1.0, with_obstacle=True)
        for rig, first, sensor in (("front", 10.15, "front"), ("front-sides", 8.00, "left")):
            with self.subTest(rig=rig):
                sim = Simulation(scenario, sensors=RIGS[rig])
                while not sim.done:
                    sim.step()
                    if sim.time < 6.5:
                        self.assertIsNone(sim.active_obstacle)
                        self.assertIsNone(sim.first_detection)
                self.assertEqual(sim.status, "obstacle_detected")
                self.assertAlmostEqual(sim.first_detection, first)
                self.assertEqual(sim.detecting_sensors, (sensor,))
                self.assertEqual((sim.left, sim.right), (0.0, 0.0))

    def test_unseen_obstacle_still_stops_the_simulation_at_its_boundary(self):
        scenario = corner(1.0, with_obstacle=True)
        sim = Simulation(scenario, MecanumDrive(), sensors=RIGS["front"])
        while not sim.done:
            sim.step()
        self.assertEqual(sim.status, "collision")
        self.assertIsNone(sim.first_detection)
        self.assertLess(sim.pose.y + 0.28, scenario.timed_obstacle.bounds[1])


    def test_rig_costs_mass_and_rear_view(self):
        from src.sensors import processing_w, rig_cost_usd, rig_mass_kg, sees_behind

        self.assertEqual(processing_w(()), 0)
        self.assertEqual(processing_w(RIGS["all-round"]), 3.0)
        self.assertAlmostEqual(rig_mass_kg(RIGS["front-rear"]), 1.0)
        self.assertEqual(rig_cost_usd(RIGS["front-sides"]), 660)
        self.assertEqual([sees_behind(RIGS[key]) for key in RIGS], [False, True, False, True])
