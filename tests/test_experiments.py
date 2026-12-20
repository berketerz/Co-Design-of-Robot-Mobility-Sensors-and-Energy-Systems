import unittest

from simulation.experiments import batch_runs, pareto_front, success_summary, task_groups, trip_runs


class ExperimentTests(unittest.TestCase):
    def test_pareto_excludes_failures_and_keeps_equal_alternatives(self):
        faster = {"delivered": 1, "time_s": 1, "total_wh": 0.3}
        efficient = {"delivered": 1, "time_s": 2, "total_wh": 0.2}
        equal = dict(efficient)
        dominated = {"delivered": 1, "time_s": 2, "total_wh": 0.3}
        failure = {"delivered": 0, "time_s": 0, "total_wh": 0}
        self.assertEqual(pareto_front([faster, efficient, equal, dominated, failure]), [faster, efficient, equal])

    def test_matrix_has_a_frontier_only_for_successful_tasks(self):
        rows = batch_runs((0.5, 0.75), (0,), ("front", "front-sides"), (0.12,))
        self.assertEqual(len(rows), 12)
        groups = task_groups(rows)
        self.assertFalse(any(row["pareto"] for row in groups[0.5, 0, 0.12]))
        frontier = [row for row in groups[0.75, 0, 0.12] if row["pareto"]]
        self.assertEqual({row["drive"] for row in frontier}, {"differential", "mecanum"})
        self.assertTrue(all(row["sensor_layout"] == "front" for row in frontier))
        total = [row for row in success_summary(rows) if row["factor"] == "all"]
        self.assertEqual(sum(row["runs"] for row in total), 12)
        self.assertEqual(sum(row["delivered"] for row in total), 4)

        # With price and blind angle as objectives, extra sensors join the co-design front.
        codesign = {row["sensor_layout"] for row in groups[0.75, 0, 0.12] if row["pareto_codesign"]}
        self.assertEqual(codesign, {"front", "front-sides"})

    def test_task_density_rewards_reversing_in_wide_corridors(self):
        rows = {(row["corridor_width_m"], row["sensor_layout"], row["drive"]): row for row in trip_runs()}
        wide = {drive: rows[1.0, "front-rear", drive]["deliveries"]
                for drive in ("differential", "ackermann", "mecanum")}
        self.assertEqual(wide, {"differential": 6, "ackermann": 8, "mecanum": 6})
        self.assertEqual(rows[1.0, "front", "ackermann"]["status"], "needs_rear_sensor")
        self.assertEqual(rows[0.75, "front-rear", "ackermann"]["deliveries"], 5)
