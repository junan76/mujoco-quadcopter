"""可复现的离散传感器误差，延迟按各自采样周期计数。"""

from collections import deque
from math import pi, sin, sqrt

import numpy as np

from dronesim.control.types import SensorData


class NoisySensors:
    def __init__(self, config):
        self.config = config
        self.rng = np.random.default_rng(config["seed"])
        self.gyro_bias = np.asarray(config["gyro"]["bias"], dtype=float).copy()
        self.pressure_bias = float(config["barometer"]["bias"])
        self.queues = {name: deque(maxlen=config[name]["delay_samples"] + 1)
                       for name in ("gyro", "accelerometer", "barometer")}
        self.last_pressure = None

    def _delayed(self, name, value):
        queue = self.queues[name]
        if not queue:
            queue.extend([value] * queue.maxlen)
        queue.append(value)
        return queue[0]

    def sample_pressure(self, ideal: SensorData, dt: float) -> None:
        cfg = self.config["barometer"]
        self.pressure_bias += self.rng.normal(0, cfg["drift_std"] * sqrt(dt))
        value = ideal.pressure + self.pressure_bias + self.rng.normal(0, cfg["noise_std"])
        self.last_pressure = float(self._delayed("barometer", value))

    def sample_imu(self, ideal: SensorData, dt: float, time: float) -> SensorData:
        if self.last_pressure is None:
            raise ValueError("必须先采集气压计数据")
        gyro, accel = self.config["gyro"], self.config["accelerometer"]
        self.gyro_bias += self.rng.normal(0, gyro["drift_std"] * sqrt(dt), 3)
        g = np.clip(np.asarray(ideal.gyro) + self.gyro_bias + self.rng.normal(0, gyro["noise_std"], 3),
                    -gyro["limit"], gyro["limit"])
        vibration = accel["vibration_amplitude"] * sin(2 * pi * accel["vibration_frequency"] * time)
        a = np.clip(np.asarray(ideal.accelerometer) + np.asarray(accel["bias"]) +
                    self.rng.normal(0, accel["noise_std"], 3) + [0, 0, vibration],
                    -accel["limit"], accel["limit"])
        return SensorData(tuple(self._delayed("gyro", tuple(g))),
                          tuple(self._delayed("accelerometer", tuple(a))), self.last_pressure)
