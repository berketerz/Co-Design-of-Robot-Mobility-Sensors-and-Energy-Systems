import re
import unittest
from csv import DictReader
from dataclasses import replace

from simulation.showcase import PRESETS, Conditions
from src.robot import AckermannDrive
from src.simulator import BODY_RADIUS
from src.scenario import TimedObstacle


class ShowcaseTests(unittest.TestCase):
    @staticmethod
    def run_to_end(settings):
        sim = settings.create()
        while not sim.done:
            sim.step()
        return sim

    def test_widening_the_same_ackermann_run_changes_the_outcome(self):
        narrow = Conditions(AckermannDrive, 0.75)
        self.assertEqual(self.run_to_end(narrow).status, "collision")
        wide = self.run_to_end(replace(narrow, width=1.0))
        self.assertEqual(wide.status, "delivered")
        self.assertAlmostEqual(wide.time, 14.8)

    def test_obstacle_uses_custom_position_and_time(self):
        obstacle = TimedObstacle((5.85, 4.35, 6.15, 4.65), 7.25)
        settings = replace(PRESETS[3].conditions.on_layout("corner"), obstacle=obstacle)
        sim = self.run_to_end(settings)
        self.assertEqual(sim.scenario.timed_obstacle, obstacle)
        self.assertEqual(sim.detecting_sensors, ("left",))
        self.assertAlmostEqual(sim.first_detection, 8.2)

    def test_custom_obstacle_cannot_overlap_wall(self):
        obstacle = TimedObstacle((2.0, 4.0, 2.3, 4.3), 6.5)
        settings = replace(PRESETS[3].conditions.on_layout("corner"), obstacle=obstacle)
        with self.assertRaisesRegex(ValueError, "duvarla örtüşüyor"):
            settings.create()

    def test_changing_battery_does_not_change_the_original_preset(self):
        original = PRESETS[4].conditions
        increased = replace(original, battery_wh=0.12)
        self.assertEqual(self.run_to_end(original).status, "battery_depleted")
        self.assertEqual(self.run_to_end(increased).status, "delivered")
        self.assertEqual(original.create().energy.battery_wh, 0.1)

    def test_report_assumptions_are_the_default(self):
        for preset in PRESETS:
            self.assertEqual(preset.conditions.assumption_changes(), [])

    def test_lower_power_assumptions_change_the_energy_run(self):
        original = PRESETS[4].conditions
        frugal = replace(original, idle_w=3.0, sensor_w=0.5)
        self.assertEqual(frugal.assumption_changes(), ["taban 3 W", "sensör 0.5 W"])
        sim = self.run_to_end(frugal)
        self.assertEqual(sim.status, "delivered")
        self.assertAlmostEqual(sim.sensor_power_w, 1.5)
        self.assertAlmostEqual(sim.compute_power_w, 2.5)
        self.assertEqual(sim.energy.idle_w, 3.0)

    def test_negative_sensor_power_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "Sensör gücü"):
            replace(PRESETS[4].conditions, sensor_w=-1).create()

    def run_preset(self, preset):
        settings = [panel.conditions for panel in preset.panels] or [preset.conditions]
        return [self.run_to_end(item) for item in settings]

    def test_presets_end_as_presented(self):
        expected = (
            [("delivered", 17.05), ("collision", 8.90), ("delivered", 16.15)],
            [("delivered", 17.05), ("delivered", 14.80), ("delivered", 16.15)],
            [("battery_depleted", 19.80), ("delivered", 19.90), ("battery_depleted", 17.25)],
            [("collision", 9.95), ("delivered", 25.00)],
            [("delivered", 18.30), ("battery_depleted", 15.60)],
            [("collision", 8.90), ("delivered", 23.90)],
            [("delivered", 54.40), ("delivered", 42.85), ("delivered", 47.35)],
        )
        for preset, outcome in zip(PRESETS, expected, strict=True):
            runs = self.run_preset(preset)
            self.assertEqual([(sim.status, round(sim.time, 2)) for sim in runs], outcome, preset.label)

    def test_corner_lesson_figures_come_from_the_runs(self):
        # Times and energies quoted in a lesson must match its runs; other figures are listed here.
        given = {3: {"6,50", "2,15"}, 4: {"100", "4"}}
        for index, preset in enumerate(PRESETS):
            runs = self.run_preset_on(preset, "corner")
            known = {f"{sim.time:.2f}".replace(".", ",") for sim in runs}
            for sim in runs:
                if sim.energy is not None:
                    used = sim.energy.measurements()
                    total = used["motion_wh"] + used["sensor_wh"] + used["compute_wh"]
                    known.add(f"{total * 1000:.2f}".replace(".", ","))
                    known.add(f"{used['battery_remaining_wh'] * 1000:.2f}".replace(".", ","))
                    known.add(f"{sim.energy.peak_torque_nm:.2f}".replace(".", ","))
            quoted = set(re.findall(r"(\d+(?:,\d+)?) ?(?:s|mWh|W|N·m)\b", preset.lesson))
            self.assertLessEqual(quoted - known - given.get(index, set()), set(), preset.label)

    def run_preset_on_s(self, preset):
        return self.run_preset_on(preset, "s_corridor")

    def run_preset_on(self, preset, layout):
        return [self.run_to_end(panel.conditions.on_layout(layout)) for panel in preset.panels]

    def test_presets_on_t_junction_end_as_presented(self):
        expected = (
            [("delivered", 16.15), ("collision", 8.90), ("delivered", 15.25)],
            [("delivered", 16.15), ("delivered", 13.90), ("delivered", 15.25)],
            [("battery_depleted", 19.80), ("delivered", 18.55), ("battery_depleted", 17.25)],
            [("collision", 9.95), ("delivered", 25.00)],
            [("delivered", 17.20), ("battery_depleted", 15.60)],
            [("collision", 8.90), ("delivered", 23.75)],
            [("delivered", 51.30), ("delivered", 40.65), ("delivered", 44.25)],
        )
        for preset, outcome in zip(PRESETS, expected, strict=True):
            runs = self.run_preset_on(preset, "t_junction")
            self.assertEqual([(sim.status, round(sim.time, 2)) for sim in runs], outcome, preset.label)

    def test_t_lesson_figures_come_from_the_runs(self):
        given = {3: {"6,00"}, 5: {"23,90"}}
        for index, preset in enumerate(PRESETS):
            self.assertTrue(preset.t_lesson, preset.label)
            runs = self.run_preset_on(preset, "t_junction")
            known = {f"{value:.2f}".replace(".", ",") for sim in runs
                     for value in (sim.time, sim.waited, sim.first_detection or 0.0)}
            for sim in runs:
                if sim.energy is not None:
                    used = sim.energy.measurements()
                    total = used["motion_wh"] + used["sensor_wh"] + used["compute_wh"]
                    known.add(f"{total * 1000:.2f}".replace(".", ","))
                    known.add(f"{sim.energy.peak_torque_nm:.2f}".replace(".", ","))
            quoted = set(re.findall(r"(\d+(?:,\d+)?) ?(?:s|mWh|W|N·m)\b", preset.t_lesson))
            self.assertLessEqual(quoted - known - given.get(index, set()), set(), preset.label)

    def test_t_junction_cross_traffic_needs_the_right_sensor(self):
        front, sides = self.run_preset(PRESETS[3])
        self.assertEqual(front.scenario.name, "t_junction")
        self.assertEqual(sides.scenario.name, "t_junction")
        self.assertEqual(sides.detecting_sensors, ("right",))
        self.assertAlmostEqual(sides.first_detection, 8.05)
        self.assertAlmostEqual(sides.waited, 7.75)
        self.assertEqual(front.status, "collision")
        self.assertEqual(front.first_detection, None, "ön sensör yandan gelen arabayı görmemeli")
        # The cart was still rolling when it reached the robot, and it hit the robot's flank.
        obstacle = front.scenario.timed_obstacle
        self.assertLess(front.time, obstacle.appears_at + obstacle.travel_s)
        x1, y1, x2, y2 = front.active_obstacle
        self.assertLess(y2, front.pose.y)

    def test_robot_gives_way_and_moves_on_after_the_cart(self):
        settings = PRESETS[3].panels[1].conditions.on_layout("t_junction")
        sim = settings.create()
        events = []
        while not sim.done:
            sim.step()
            if sim.event in ("yielding", "resume"):
                events.append(sim.event)
            if sim.status == "yielding":
                self.assertIsNotNone(sim.active_obstacle, "robot yalnız araba haritadayken beklemeli")
        self.assertEqual(sim.status, "delivered")
        self.assertEqual(events[0], "yielding")
        self.assertEqual(events.count("yielding"), events.count("resume"))
        # Giving way kept it clear of the cart all the way to the delivery station.
        self.assertEqual(sim.deliveries, 1)

    def test_t_junction_reversing_swings_into_the_open_arm(self):
        sim = PRESETS[5].panels[1].conditions.on_layout("t_junction").create()
        lowest = sim.pose.y
        while not sim.done:
            sim.step()
            lowest = min(lowest, sim.pose.y)
        self.assertEqual(sim.reversals, 4)
        self.assertLess(lowest - BODY_RADIUS, 3.4 - 0.375, "gövde açık kola girmeli")

    def test_presets_on_s_corridor_end_as_presented(self):
        expected = (
            [("battery_depleted", 22.70), ("collision", 7.70), ("battery_depleted", 20.25)],
            [("battery_depleted", 22.70), ("delivered", 18.60), ("battery_depleted", 20.25)],
            [("battery_depleted", 19.80), ("battery_depleted", 19.45), ("battery_depleted", 17.05)],
            [("obstacle_detected", 16.50), ("obstacle_detected", 14.40)],
            [("battery_depleted", 18.90), ("battery_depleted", 15.45)],
            [("collision", 7.70), ("battery_depleted", 28.65)],
            [("battery_depleted", 61.60), ("delivered", 56.40), ("battery_depleted", 53.25)],
        )
        for preset, outcome in zip(PRESETS, expected, strict=True):
            runs = self.run_preset_on_s(preset)
            self.assertEqual([(sim.status, round(sim.time, 2)) for sim in runs], outcome, preset.label)

    def test_s_lesson_figures_come_from_the_runs(self):
        given = {2: {"120"}, 3: {"9,00", "2,10"}, 4: {"100", "3,45"}, 5: {"7"}, 6: {"300"}}
        for index, preset in enumerate(PRESETS):
            self.assertTrue(preset.s_lesson, preset.label)
            runs = self.run_preset_on_s(preset)
            known = {f"{sim.time:.2f}".replace(".", ",") for sim in runs}
            for sim in runs:
                if sim.energy is not None:
                    used = sim.energy.measurements()
                    total = used["motion_wh"] + used["sensor_wh"] + used["compute_wh"]
                    known.add(f"{total * 1000:.2f}".replace(".", ","))
            quoted = set(re.findall(r"(\d+(?:,\d+)?) ?(?:s|mWh|W|N·m)\b", preset.s_lesson))
            self.assertLessEqual(quoted - known - given.get(index, set()), set(), preset.label)

    def test_s_corridor_sensor_scene_is_won_by_the_right_sensor(self):
        front, sides = self.run_preset_on_s(PRESETS[3])
        self.assertEqual(sides.detecting_sensors, ("right",))
        self.assertAlmostEqual(front.first_detection - sides.first_detection, 2.10)

    def test_layout_switch_moves_only_the_default_obstacle(self):
        placed = Conditions(AckermannDrive, 1.0, obstacle=TimedObstacle((2.0, 2.2, 2.3, 2.5), 3.0))
        self.assertEqual(placed.on_layout("s_corridor").obstacle, placed.obstacle)
        default = PRESETS[3].conditions.on_layout("s_corridor")
        self.assertEqual(default.obstacle.appears_at, 9.0)
        self.assertEqual(default.on_layout("t_junction"), PRESETS[3].conditions)

    def test_heavy_preset_changes_only_payload_compared_with_wide_preset(self):
        unloaded = PRESETS[1].panels
        loaded = PRESETS[2].panels
        self.assertEqual(
            [replace(panel.conditions, payload_kg=25.0) for panel in unloaded],
            [panel.conditions for panel in loaded],
        )

    def test_wider_corridor_changes_the_winner(self):
        self.assertEqual(
            [replace(panel.conditions, width=1.0) for panel in PRESETS[0].panels],
            [panel.conditions for panel in PRESETS[1].panels],
        )
        narrow, wide = (self.run_preset(PRESETS[index]) for index in (0, 1))
        fastest = lambda runs: min((sim for sim in runs if sim.status == "delivered"), key=lambda sim: sim.time)
        self.assertEqual(type(fastest(narrow).drive).__name__, "MecanumDrive")
        self.assertEqual(type(fastest(wide).drive).__name__, "AckermannDrive")
        energy = [sim.energy.measurements()["motion_wh"] for sim in wide]
        self.assertEqual(min(range(3), key=energy.__getitem__), 1)


class MatrixPageTests(unittest.TestCase):
    def test_matrix_heading_matches_the_batch_results(self):
        from simulation import pages

        cells, widths, loads, blocked = pages.load_matrix()
        self.assertEqual(len(cells), 180)
        self.assertIn("Teslimatla biten: 90 / 180 koşu", pages.matrix_status(cells))
        self.assertEqual(blocked, ["0.5"])
        shown = len(pages.MATRIX_DRIVES) * len(pages.MATRIX_RIGS) * len(widths) * len(loads)
        self.assertEqual(shown + 36, len(cells))

    def test_pareto_page_reads_the_batch_results(self):
        from simulation import pages

        groups, widths, loads, total, delivered = pages.load_pareto()
        self.assertEqual((total, delivered), (540, 272))
        self.assertEqual(widths, ["0.75", "0.9", "1.0", "1.3"])
        front = {row["drive"] for row in groups["0.75", "0.0"] if row["pareto"] == "1"}
        self.assertEqual(front, {"differential", "mecanum"})

    def test_heavy_preset_battery_margin_matches_the_batch(self):
        from simulation import pages

        with pages.BATCH_CSV.open(encoding="utf-8", newline="") as handle:
            rows = list(DictReader(handle))
        heavy_delivery = next(row for row in rows if row["drive"] == "ackermann"
                              and row["corridor_width_m"] == "1.0"
                              and row["payload_kg"] == "25.0"
                              and row["sensor_layout"] == "front-sides"
                              and row["battery_initial_wh"] == "0.12"
                              and row["delivered"] == "1")
        remaining = f"{float(heavy_delivery['battery_remaining_wh']) * 1000:.2f}".replace(".", ",")
        self.assertIn(f"{remaining} mWh", PRESETS[2].lesson)
