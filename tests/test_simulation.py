import math
from pathlib import Path
import unittest

import mujoco
import numpy as np

from dronesim.core.simulation import Simulation

ROOT = Path(__file__).resolve().parents[1]


def simulation():
    return Simulation(ROOT / "assets/vehicles/fpv5", ROOT / "assets/scenes/flat.xml")


class SimulationTests(unittest.TestCase):
    def test_reset_restores_physics_and_motor_state(self):
        sim = simulation()
        for _ in range(200):
            sim.step([1] * 4)
        self.assertGreater(sim.motors[0].speed, 0)
        self.assertGreater(sim.data.time, 0)
        sim.reset()
        self.assertEqual(sim.data.time, 0)
        np.testing.assert_allclose(sim.data.qpos, sim.model.qpos0)
        np.testing.assert_allclose(sim.data.qvel, 0)
        np.testing.assert_allclose(sim.data.qfrc_applied, 0)
        self.assertTrue(all(motor.speed == 0 for motor in sim.motors))

    def test_hover_with_equilibrium_motors(self):
        sim = simulation()
        speed = math.sqrt(sim.model.body_mass[sim.body] * abs(sim.model.opt.gravity[2]) / (4 * 12))
        for motor in sim.motors:
            motor.speed = speed
        for _ in range(4000):
            sim.step([speed] * 4)
        np.testing.assert_allclose(sim.data.qpos[:3], [0, 0, 1], atol=1e-8)
        np.testing.assert_allclose(sim.data.qvel, 0, atol=1e-8)

    def test_motor_one_wrench(self):
        sim = simulation()
        sim.motors[0].speed = 1
        sim.step([1, 0, 0, 0])
        # 1 号在后右侧：推力产生负横滚、正俯仰，反扭矩为正偏航。
        f = sim.data.qfrc_applied
        np.testing.assert_allclose(f[:3], [0, 0, 12], atol=1e-10)
        np.testing.assert_allclose(f[3:], [-0.0777817 * 12, 0.0777817 * 12, 0.014 * 12], atol=1e-10)

    def test_full_throttle_response_through_simulation(self):
        sim = simulation()
        for _ in range(120):  # 30 ms at 4 kHz
            sim.step([1] * 4)
        self.assertAlmostEqual(sim.motors[0].speed, 1 - math.exp(-1), places=12)
        for _ in range(1080):  # total 300 ms = 10 time constants
            sim.step([1] * 4)
        self.assertLess(abs(sum(m.thrust for m in sim.motors) - 48) / 48, 0.01)

    def test_gravity_and_ground_collision(self):
        sim = simulation()
        for _ in range(4000):
            sim.step([0] * 4)
        self.assertGreater(sim.data.qpos[2], 0)
        self.assertLess(sim.data.qpos[2], 0.02)
        self.assertGreater(sim.data.ncon, 0)

    def test_rotated_body_force_and_repeatability(self):
        outputs = []
        for _ in range(2):
            sim = simulation()
            # MuJoCo 四元数顺序 w,x,y,z；绕世界 x 正向旋转 90°。
            sim.data.qpos[3:7] = [math.sqrt(0.5), math.sqrt(0.5), 0, 0]
            sim.motors[0].speed = 1
            sim.step([1, 0, 0, 0])
            np.testing.assert_allclose(sim.data.qfrc_applied[:3], [0, -12, 0], atol=1e-10)
            outputs.append(sim.data.qpos.copy())
        np.testing.assert_array_equal(*outputs)

    def test_reject_bad_throttles_without_changing_state(self):
        sim = simulation()
        with self.assertRaises(ValueError):
            sim.step([1, 0, float('nan'), 0])
        self.assertEqual(sim.data.time, 0)
        self.assertTrue(all(m.speed == 0 for m in sim.motors))


if __name__ == "__main__":
    unittest.main()
