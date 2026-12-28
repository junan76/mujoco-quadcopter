import math
from pathlib import Path
import unittest

import numpy as np
import yaml

from dronesim.control.chain import ControlChain
from dronesim.control.hover import HoverController
from dronesim.control.mixer import QuadMixer
from dronesim.control.types import ControlOutput, SensorData, StateEstimate, Target
from dronesim.core.simulation import Simulation
from dronesim.sensors.ideal import GroundTruth, IdealSensors

ROOT = Path(__file__).resolve().parents[1]


def setup():
    sim = Simulation(ROOT / "assets/vehicles/fpv5", ROOT / "assets/scenes/flat.xml")
    with (ROOT / "configs/hover.yaml").open(encoding="utf-8") as file:
        config = yaml.safe_load(file)
    mixer = QuadMixer(sim.model.site_pos[sim.sites] - sim.model.body_ipos[sim.body], sim.signs)
    return sim, config, mixer


class ControlTests(unittest.TestCase):
    def test_mixer_controls_expected_axes(self):
        _, _, mixer = setup()
        for command in (ControlOutput(0.5, 0.1, 0, 0), ControlOutput(0.5, 0, -0.1, 0),
                        ControlOutput(0.5, 0, 0, 0.1)):
            speed = np.asarray(mixer.mix(command))
            np.testing.assert_allclose(mixer.matrix @ (speed ** 2) / 4,
                                       [command.thrust, command.roll, command.pitch, command.yaw], atol=1e-12)

    def test_ideal_sensor_and_truth(self):
        sim, _, _ = setup()
        sensor = IdealSensors(sim).read()
        # 未接触、无推力的自由落体比力为零。
        np.testing.assert_allclose(sensor.gyro, [0, 0, 0], atol=1e-12)
        np.testing.assert_allclose(sensor.accelerometer, [0, 0, 0], atol=1e-12)
        self.assertGreater(sensor.pressure, 101300)
        self.assertLess(sensor.pressure, 101325)
        state = GroundTruth(sim).read()
        self.assertAlmostEqual(state.altitude, 1)
        np.testing.assert_allclose(state.attitude, [1, 0, 0, 0], atol=1e-12)

    def test_chain_requires_explicit_truth_or_estimator(self):
        _, config, mixer = setup()
        chain = ControlChain(HoverController(config), mixer)
        sensors = SensorData((0, 0, 0), (0, 0, 0), 101325.0)
        with self.assertRaises(ValueError):
            chain.update(sensors, Target(1), 0.002)
        truth = StateEstimate((1, 0, 0, 0), (0, 0, 0), 1, 0)
        self.assertEqual(chain.update(sensors, Target(1, armed=False), 0.002,
                                      ground_truth=truth), (0, 0, 0, 0))

        class Estimator:
            def update(self, measurements, dt):
                self.received = (measurements, dt)
                return truth

        estimator = Estimator()
        chain = ControlChain(HoverController(config), mixer, estimator)
        chain.update(sensors, Target(1), 0.002)
        self.assertEqual(estimator.received, (sensors, 0.002))

    def test_hover_30_seconds_with_height_and_yaw_disturbance(self):
        sim, config, mixer = setup()
        sim.data.qpos[2] = 1.2
        sim.data.qpos[3:7] = [math.cos(0.1), 0, 0, math.sin(0.1)]
        sim.data.qvel[5] = 0.2
        sensors, truth = IdealSensors(sim), GroundTruth(sim)
        chain = ControlChain(HoverController(config), mixer)
        minimum = float("inf")
        maximum = float("-inf")
        for tick in range(120000):
            if tick % 8 == 0:
                state = truth.read()
                minimum = min(minimum, state.altitude)
                maximum = max(maximum, state.altitude)
                throttles = chain.update(sensors.read(), Target(1), 0.002, ground_truth=state)
            sim.step(throttles)
        state = truth.read()
        self.assertGreater(minimum, 0.8)
        self.assertLess(maximum, 1.21)
        self.assertLess(abs(state.altitude - 1), 0.01)
        self.assertLess(abs(state.vertical_velocity), 0.01)
        self.assertLess(abs(state.attitude[3]), 0.01)


if __name__ == "__main__":
    unittest.main()
