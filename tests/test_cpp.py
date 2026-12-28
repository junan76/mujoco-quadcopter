import importlib
import math
from pathlib import Path
import sys
import unittest

import numpy as np
import yaml

from dronesim.control.hover import HoverController
from dronesim.control.mixer import QuadMixer
from dronesim.control.types import StateEstimate, Target
from dronesim.core.simulation import Simulation
from dronesim.sensors.ideal import GroundTruth

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "build"))
try:
    cpp_control = importlib.import_module("cpp_control")
except ImportError:
    if list((ROOT / "build").glob("cpp_control*.so")):
        raise
    cpp_control = None


@unittest.skipIf(cpp_control is None, "需要先安装 cpp 可选依赖并运行 tools/build_cpp.py")
class CppControlTests(unittest.TestCase):
    def setUp(self):
        self.sim = Simulation(ROOT / "assets/vehicles/fpv5", ROOT / "assets/scenes/flat.xml")
        with (ROOT / "configs/hover.yaml").open(encoding="utf-8") as file:
            self.config = yaml.safe_load(file)
        positions = self.sim.model.site_pos[self.sim.sites] - self.sim.model.body_ipos[self.sim.body]
        self.py_controller = HoverController(self.config)
        self.py_mixer = QuadMixer(positions, self.sim.signs)
        self.cpp = cpp_control.HoverController(self.config, positions.tolist(), self.sim.signs)

    def test_python_cpp_outputs(self):
        rng = np.random.default_rng(87)
        for i in range(2000):
            q = rng.normal(size=4)
            q /= np.linalg.norm(q)
            state = StateEstimate(tuple(q), tuple(rng.uniform(-1, 1, 3)),
                                  float(rng.uniform(0, 2)), float(rng.uniform(-1, 1)))
            target = Target(float(rng.uniform(0, 2)), *rng.uniform(-0.5, 0.5, 3), armed=i % 17 != 0)
            expected = self.py_mixer.mix(self.py_controller.update(state, target, 0.002))
            actual = self.cpp.update(state, target)
            np.testing.assert_allclose(actual, expected, atol=0.001, rtol=0)

    def test_cpp_hover_30_seconds(self):
        sim = self.sim
        sim.data.qpos[2] = 1.2
        sim.data.qpos[3:7] = [math.cos(0.1), 0, 0, math.sin(0.1)]
        sim.data.qvel[5] = 0.2
        truth = GroundTruth(sim)
        target = Target(1)
        minimum, maximum = math.inf, -math.inf
        for tick in range(120000):
            if tick % 8 == 0:
                state = truth.read()
                minimum, maximum = min(minimum, state.altitude), max(maximum, state.altitude)
                throttles = self.cpp.update(state, target)
            sim.step(throttles)
        state = truth.read()
        self.assertGreater(minimum, 0.8)
        self.assertLess(maximum, 1.21)
        self.assertLess(abs(state.altitude - 1), 0.01)
        self.assertLess(abs(state.vertical_velocity), 0.01)


if __name__ == "__main__":
    unittest.main()
