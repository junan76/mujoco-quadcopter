"""最小无界面运行入口。"""

import argparse
from math import isfinite
from pathlib import Path
from time import perf_counter

from dronesim.core.simulation import Simulation


def main() -> None:
    # 可编辑安装时定位仓库中的 assets；发行包可用参数指定外部资源。
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description="无界面运行四旋翼仿真")
    parser.add_argument("--vehicle", type=Path, default=root / "assets/vehicles/fpv5")
    parser.add_argument("--scene", type=Path, default=root / "assets/scenes/flat.xml")
    parser.add_argument("--seconds", type=float, default=1.0)
    parser.add_argument("--throttle", type=float, default=0.0)
    args = parser.parse_args()
    if not isfinite(args.seconds) or args.seconds <= 0:
        parser.error("仿真时长必须为正的有限数")
    if not isfinite(args.throttle) or not 0 <= args.throttle <= 1:
        parser.error("油门必须为 [0, 1] 内的有限数")
    if not (args.vehicle / "model.xml").is_file() or not (args.vehicle / "params.yaml").is_file():
        parser.error("找不到机型文件；请使用 --vehicle 指定机型目录")
    if not args.scene.is_file():
        parser.error("找不到场景文件；请使用 --scene 指定场景文件")
    sim = Simulation(args.vehicle, args.scene)
    steps = round(args.seconds / sim.model.opt.timestep)
    if steps < 1:
        parser.error("仿真时长过短，不足一个步长")
    start = perf_counter()
    for _ in range(steps):
        sim.step([args.throttle] * 4)
    elapsed = perf_counter() - start
    print(f"仿真时间 {sim.data.time:.3f} s；耗时 {elapsed:.3f} s；位置 {sim.data.qpos[:3]}")


if __name__ == "__main__":
    main()
