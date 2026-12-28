import math
import copy
from pathlib import Path
import unittest

import yaml

from dronesim.control.types import SensorData
from dronesim.sensors.noise import NoisySensors
from examples.noisy_hover import run

ROOT = Path(__file__).resolve().parents[1]


class NoisyHoverTests(unittest.TestCase):
    def test_noise_is_reproducible_and_delayed(self):
        with (ROOT / "configs/sensors.yaml").open(encoding="utf-8") as file:
            config = yaml.safe_load(file)
        first, second = NoisySensors(config), NoisySensors(config)
        ideal = SensorData((0, 0, 0), (0, 0, 9.81), 101325)
        for tick in range(20):
            if tick % 4 == 0:
                first.sample_pressure(ideal, 0.02)
                second.sample_pressure(ideal, 0.02)
            a = first.sample_imu(ideal, 0.0005, tick * 0.0005)
            b = second.sample_imu(ideal, 0.0005, tick * 0.0005)
            self.assertEqual(a, b)

    def test_noisy_hover_30_seconds(self):
        for seed in (42, 7):
            with self.subTest(seed=seed):
                attitude, estimate, altitude_error, state = run(30, seed)
                self.assertLess(attitude, math.radians(3))
                self.assertLess(estimate, math.radians(3))
                self.assertLess(altitude_error, 0.3)
                self.assertLess(abs(state.altitude - 1), 0.1)

    def test_one_sample_gyro_delay(self):
        with (ROOT / "configs/sensors.yaml").open(encoding="utf-8") as file:
            config = copy.deepcopy(yaml.safe_load(file))
        config["gyro"].update(noise_std=0, drift_std=0, bias=[0, 0, 0], delay_samples=1)
        sensors = NoisySensors(config)
        sensors.sample_pressure(SensorData((0, 0, 0), (0, 0, 0), 101325), 0.02)
        readings = [sensors.sample_imu(SensorData((x, 0, 0), (0, 0, 0), 101325), 0.0005, 0).gyro[0]
                    for x in (0, 1, 2)]
        self.assertEqual(readings, [0, 0, 1])


if __name__ == "__main__":
    unittest.main()
