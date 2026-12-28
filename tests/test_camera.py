import math
from pathlib import Path
import unittest

import mujoco
import numpy as np

from dronesim.core.simulation import Simulation
from dronesim.view.camera import set_camera

ROOT = Path(__file__).resolve().parents[1]


class CameraTests(unittest.TestCase):
    def test_cameras_follow_body_and_point_forward(self):
        for vehicle in ("fpv5", "fpv5_beginner"):
            with self.subTest(vehicle=vehicle):
                sim = Simulation(ROOT / "assets/vehicles" / vehicle, ROOT / "assets/scenes/flat.xml")
                camera_id = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_CAMERA, "vehicle/fpv")
                self.assertEqual(sim.model.cam_bodyid[camera_id], sim.body)
                # MuJoCo 四元数 w,x,y,z；绕世界 z 轴旋转 90°。
                sim.data.qpos[3:7] = [math.sqrt(0.5), 0, 0, math.sqrt(0.5)]
                mujoco.mj_forward(sim.model, sim.data)
                rotation = sim.data.cam_xmat[camera_id].reshape(3, 3)
                np.testing.assert_allclose(-rotation[:, 2], [0, 1, 0], atol=1e-12)
                np.testing.assert_allclose(rotation[:, 1], [0, 0, 1], atol=1e-12)

    def test_switch_and_reject_unknown_mode(self):
        sim = Simulation(ROOT / "assets/vehicles/fpv5", ROOT / "assets/scenes/flat.xml")
        camera = mujoco.MjvCamera()
        set_camera(camera, sim.model, sim.body, "fpv")
        self.assertEqual(camera.type, mujoco.mjtCamera.mjCAMERA_FIXED)
        self.assertEqual(sim.model.cam_bodyid[camera.fixedcamid], sim.body)
        set_camera(camera, sim.model, sim.body, "follow")
        self.assertEqual(camera.type, mujoco.mjtCamera.mjCAMERA_TRACKING)
        self.assertEqual(camera.trackbodyid, sim.body)
        with self.assertRaises(ValueError):
            set_camera(camera, sim.model, sim.body, "invalid")


if __name__ == "__main__":
    unittest.main()
