"""使用 C++ 控制链的真值悬停示例。"""

import argparse
from pathlib import Path
import sys

import yaml

from dronesim.control.types import Target
from dronesim.core.simulation import Simulation
from dronesim.sensors.ideal import GroundTruth

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "build"))


def main():
    try:
        import cpp_control
    except ImportError as exc:
        raise SystemExit("请先运行 uv run --extra cpp python tools/build_cpp.py") from exc
    parser = argparse.ArgumentParser(description="C++ 真值悬停")
    parser.add_argument("--seconds", type=float, default=30)
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("仿真时间必须为正")
    with (ROOT / "configs/hover.yaml").open(encoding="utf-8") as file:
        config = yaml.safe_load(file)
    sim = Simulation(ROOT / "assets/vehicles/fpv5", ROOT / "assets/scenes/flat.xml")
    positions = sim.model.site_pos[sim.sites] - sim.model.body_ipos[sim.body]
    controller = cpp_control.HoverController(config, positions.tolist(), sim.signs)
    truth = GroundTruth(sim)
    target = Target(1)
    step = sim.model.opt.timestep
    interval = round(1 / (config["frequency"] * step))
    if interval < 1 or abs(interval * step * config["frequency"] - 1) > 1e-9:
        raise ValueError("控制频率必须是物理步进频率的整数分频")
    throttles = (0.0,) * 4
    for tick in range(round(args.seconds / step)):
        if tick % interval == 0:
            throttles = controller.update(truth.read(), target)
        sim.step(throttles)
    state = truth.read()
    print(f"时间 {sim.data.time:.2f} s，高度 {state.altitude:.4f} m，垂直速度 {state.vertical_velocity:.4f} m/s")


if __name__ == "__main__":
    main()
