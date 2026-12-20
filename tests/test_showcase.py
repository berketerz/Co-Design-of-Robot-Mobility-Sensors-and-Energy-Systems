import unittest
import re
from dataclasses import replace

from simulation.showcase import PRESETS, Conditions
from src.robot import AckermannDrive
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
        settings = replace(PRESETS[3].conditions, obstacle=obstacle)
        sim = self.run_to_end(settings)
        self.assertEqual(sim.scenario.timed_obstacle, obstacle)
        self.assertEqual(sim.detecting_sensors, ("left",))
        self.assertAlmostEqual(sim.first_detection, 8.2)

    def test_custom_obstacle_cannot_overlap_wall(self):
        obstacle = TimedObstacle((2.0, 4.0, 2.3, 4.3), 6.5)
        settings = replace(PRESETS[3].conditions, obstacle=obstacle)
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
            [("delivered", 22.45), ("delivered", 19.90), ("delivered", 21.10)],
            [("obstacle_detected", 10.15), ("obstacle_detected", 8.00)],
            [("delivered", 18.30), ("battery_depleted", 15.60)],
            [("collision", 8.90), ("delivered", 23.90)],
            [("delivered", 54.40), ("delivered", 42.85), ("delivered", 47.35)],
        )
        for preset, outcome in zip(PRESETS, expected, strict=True):
            runs = self.run_preset(preset)
            self.assertEqual([(sim.status, round(sim.time, 2)) for sim in runs], outcome, preset.label)

    def test_lesson_figures_come_from_the_runs(self):
        # Times and energies quoted in a lesson must match its runs; other figures are listed here.
        given = {3: {"6,50", "2,15"}, 4: {"100", "4"}}
        for index, preset in enumerate(PRESETS):
            runs = self.run_preset(preset)
            known = {f"{sim.time:.2f}".replace(".", ",") for sim in runs}
            for sim in runs:
                if sim.energy is not None:
                    used = sim.energy.measurements()
                    total = used["motion_wh"] + used["sensor_wh"] + used["compute_wh"]
                    known.add(f"{total * 1000:.2f}".replace(".", ","))
                    known.add(f"{sim.energy.peak_torque_nm:.2f}".replace(".", ","))
            quoted = set(re.findall(r"(\d+(?:,\d+)?) ?(?:s|mWh|W|N·m)\b", preset.lesson))
            self.assertLessEqual(quoted - known - given.get(index, set()), set(), preset.label)

    def test_heavy_preset_changes_only_payload_compared_with_wide_preset(self):
        unloaded = PRESETS[1].panels
        loaded = PRESETS[2].panels
        self.assertEqual(
            [replace(panel.conditions, payload_kg=25.0) for panel in unloaded],
            [panel.conditions for panel in loaded],
        )

    def test_wider_corridor_changes_the_winner(self):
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

    def test_summary_figures_match_the_batch(self):
        from simulation import pages

        rows = __import__("csv").DictReader(open(pages.BATCH_CSV, encoding="utf-8"))
        rows = list(rows)
        text = " ".join(" ".join(finding) for finding in pages.FINDINGS)
        delivered = sum(row["delivered"] == "1" for row in rows)
        codesign = sum(row["pareto_codesign"] == "1" for row in rows)
        self.assertIn(f"{len(rows)} koşunun {delivered}'si", text)
        self.assertIn(f"{codesign} tasarım", text)
