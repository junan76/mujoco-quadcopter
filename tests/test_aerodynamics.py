from pathlib import Path
import unittest

import numpy as np

from dronesim.core.simulation import Simulation
from dronesim.dynamics.aerodynamics import BodyDrag

ROOT = Path(__file__).resolve().parents[1]


class AerodynamicsTests(unittest.TestCase):
    def test_force_opposes_relative_wind_and_scales_with_speed_squared(self):
        drag = BodyDrag(1.225, 0.01, [2, 0, 0])
        np.testing.assert_allclose(drag.force([2, 0, 0]), [0, 0, 0])
        np.testing.assert_allclose(drag.force([5, 0, 0]), [-0.055125, 0, 0])
        np.testing.assert_allclose(drag.force([-1, 0, 0]), [0.055125, 0, 0])
        self.assertAlmostEqual(np.linalg.norm(drag.force([8, 0, 0])),
                               4 * np.linalg.norm(drag.force([5, 0, 0])))

    def test_invalid_parameters(self):
        for density, area, wind in ((0, 1, [0, 0, 0]), (1, -1, [0, 0, 0]),
                                    (1, 1, [float("nan"), 0, 0])):
            with self.subTest(density=density, area=area, wind=wind), self.assertRaises(ValueError):
                BodyDrag(density, area, wind)

    def test_wind_force_is_applied_to_simulated_body(self):
        sim = Simulation(ROOT / "assets/vehicles/fpv5", ROOT / "assets/scenes/flat.xml",
                         wind_world=[1, 0, 0])
        sim.data.qvel[0] = 4
        sim.step([0, 0, 0, 0])
        np.testing.assert_allclose(sim.data.qfrc_applied[:3], [-0.055125, 0, 0], atol=1e-12)
        np.testing.assert_allclose(sim.data.qfrc_applied[3:], 0, atol=1e-12)


if __name__ == "__main__":
    unittest.main()
