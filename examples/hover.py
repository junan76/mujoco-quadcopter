"""显式真值模式下运行 M2 悬停示例。"""

import argparse
from dataclasses import replace
from pathlib import Path

import yaml

from dronesim.control.chain import ControlChain
from dronesim.control.hover import HoverController
from dronesim.control.mixer import QuadMixer
from dronesim.control.types import Target
from dronesim.core.simulation import Simulation
from dronesim.sensors.ideal import GroundTruth, IdealSensors


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description="真值模式悬停示例")
    parser.add_argument("--seconds", type=float, default=30.0)
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("仿真时间必须为正")
    sim = Simulation(root / "assets/vehicles/fpv5", root / "assets/scenes/flat.xml")
    with (root / "configs/hover.yaml").open(encoding="utf-8") as file:
        config = yaml.safe_load(file)
    mixer = QuadMixer(sim.model.site_pos[sim.sites] - sim.model.body_ipos[sim.body], sim.signs)
    controller = HoverController(config)
    chain = ControlChain(controller, mixer)
    truth = GroundTruth(sim)
    sensors = IdealSensors(sim)
    target = Target(altitude=1.0)
    step = sim.model.opt.timestep
    # 控制器 500 Hz，物理步进 4 kHz，输出在控制间隔内保持。
    def interval(frequency):
        ticks = round(1 / (frequency * step))
        if ticks < 1 or abs(ticks * step * frequency - 1) > 1e-9:
            raise ValueError("采样和控制频率必须是物理步进频率的整数分频")
        return ticks

    control_ticks = interval(config["frequency"])
    imu_ticks = interval(config["imu_frequency"])
    pressure_ticks = interval(config["barometer_frequency"])
    if pressure_ticks % imu_ticks or control_ticks % imu_ticks:
        raise ValueError("气压计和控制频率必须是 IMU 频率的整数分频")
    throttles = (0.0,) * 4
    reading = None
    for tick in range(round(args.seconds / step)):
        if tick % imu_ticks == 0:
            sampled = sensors.read()
            if reading is not None and tick % pressure_ticks:
                sampled = replace(sampled, pressure=reading.pressure)
            reading = sampled
        if tick % control_ticks == 0:
            throttles = chain.update(reading, target, control_ticks * step, ground_truth=truth.read())
        sim.step(throttles)
    state = truth.read()
    print(f"时间 {sim.data.time:.2f} s，高度 {state.altitude:.4f} m，垂直速度 {state.vertical_velocity:.4f} m/s")


if __name__ == "__main__":
    main()
