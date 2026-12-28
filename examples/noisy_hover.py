"""带噪传感器闭环示例；真值只用于验收，不进入控制链。"""

import argparse
from math import acos
from pathlib import Path

import numpy as np
import yaml

from dronesim.control.chain import ControlChain
from dronesim.control.estimator import ComplementaryEstimator
from dronesim.control.hover import HoverController
from dronesim.control.mixer import QuadMixer
from dronesim.control.types import Target
from dronesim.core.simulation import Simulation
from dronesim.sensors.ideal import GroundTruth, IdealSensors
from dronesim.sensors.noise import NoisySensors


def run(seconds: float, seed: int | None = None):
    if not np.isfinite(seconds) or seconds <= 0:
        raise ValueError("仿真时间必须为正的有限数")
    root = Path(__file__).resolve().parents[1]
    def load(name):
        with (root / "configs" / name).open(encoding="utf-8") as file:
            return yaml.safe_load(file)

    hover, sensor_config, estimator_config = (load(name) for name in
                                               ("hover.yaml", "sensors.yaml", "estimator.yaml"))
    if seed is not None:
        sensor_config["seed"] = seed
    sim = Simulation(root / "assets/vehicles/fpv5", root / "assets/scenes/flat.xml")
    mixer = QuadMixer(sim.model.site_pos[sim.sites] - sim.model.body_ipos[sim.body], sim.signs)
    estimator = ComplementaryEstimator(estimator_config)
    chain = ControlChain(HoverController(hover), mixer, estimator)
    ideal, truth, noisy = IdealSensors(sim), GroundTruth(sim), NoisySensors(sensor_config)
    step = sim.model.opt.timestep

    def interval(frequency):
        ticks = round(1 / (frequency * step))
        if ticks < 1 or abs(ticks * step * frequency - 1) > 1e-9:
            raise ValueError("采样和控制频率必须是物理步进频率的整数分频")
        return ticks

    imu_ticks = interval(hover["imu_frequency"])
    pressure_ticks = interval(hover["barometer_frequency"])
    control_ticks = interval(hover["frequency"])
    if pressure_ticks % imu_ticks or control_ticks % imu_ticks:
        raise ValueError("气压计和控制频率必须是 IMU 频率的整数分频")
    maximum_attitude = maximum_estimation_error = maximum_altitude_error = 0.0
    throttles = (0.0,) * 4
    target = Target(altitude=1.0)
    for tick in range(round(seconds / step)):
        if tick % imu_ticks == 0:
            measurement = ideal.read()
            if tick % pressure_ticks == 0:
                noisy.sample_pressure(measurement, pressure_ticks * step)
            reading = noisy.sample_imu(measurement, imu_ticks * step, sim.data.time)
        if tick % control_ticks == 0:
            throttles = chain.update(reading, target, control_ticks * step)
            # 真值仅用于统计，不传递给估计器或控制器。
            actual = truth.read()
            estimate = estimator.last_estimate
            dot = abs(float(np.dot(actual.attitude, estimate.attitude)))
            maximum_estimation_error = max(maximum_estimation_error, 2 * acos(min(1.0, dot)))
            maximum_attitude = max(maximum_attitude, 2 * acos(min(1.0, abs(actual.attitude[0]))))
            maximum_altitude_error = max(maximum_altitude_error, abs(actual.altitude - target.altitude))
        sim.step(throttles)
    return maximum_attitude, maximum_estimation_error, maximum_altitude_error, truth.read()


def main():
    parser = argparse.ArgumentParser(description="带噪传感器闭环悬停")
    parser.add_argument("--seconds", type=float, default=30.0)
    parser.add_argument("--seed", type=int)
    args = parser.parse_args()
    angle, estimation_error, altitude_error, state = run(args.seconds, args.seed)
    print(f"最大姿态偏差 {np.degrees(angle):.3f}°，最大姿态估计误差 {np.degrees(estimation_error):.3f}°，"
          f"最大高度误差 {altitude_error:.3f} m，最终高度 {state.altitude:.3f} m")


if __name__ == "__main__":
    main()
