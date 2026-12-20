import unittest

from simulation import scene
from simulation.showcase import PRESETS
from src.scenario import corner


@unittest.skipUnless(scene.AVAILABLE, "Pillow kurulu değil")
class SceneTests(unittest.TestCase):
    def test_backdrop_matches_map_scale(self):
        image = scene.backdrop(corner(0.75), 40)
        self.assertEqual(image.size, (400, 280))

    def test_sensor_map_starts_unknown_and_fills_from_rays(self):
        sim = PRESETS[3].panels[1].conditions.create()
        eye = scene.SensorMap(sim.scenario)
        self.assertFalse(eye.explored)
        for _ in range(100):
            sim.step()
            eye.observe(sim.scans)
        self.assertTrue(eye.explored)
        self.assertIsNotNone(eye.occupied.getbbox(), "duvara çarpan ışınlar engel olarak işaretlenmeli")
        colors = {color for _, color in eye.image(250, 175).getcolors(maxcolors=10)}
        self.assertEqual(colors, {scene.UNKNOWN, scene.FREE, scene.OCCUPIED})


if __name__ == "__main__":
    unittest.main()
