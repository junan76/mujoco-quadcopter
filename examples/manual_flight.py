"""Linux 遥控器与 MuJoCo 被动 viewer 的手飞示例。"""

import argparse
from pathlib import Path
import threading
import time

import mujoco
import mujoco.viewer
import yaml

from dronesim.control.estimator import ComplementaryEstimator
from dronesim.control.manual import ManualController
from dronesim.control.mixer import QuadMixer
from dronesim.core.simulation import Simulation
from dronesim.input.commands import ArmingGate
from dronesim.input.evdev_input import EvdevInput
from dronesim.sensors.ideal import IdealSensors
from dronesim.sensors.noise import NoisySensors
from dronesim.view.camera import set_camera

ROOT = Path(__file__).resolve().parents[1]


def load(path):
    with path.open(encoding="utf-8") as file:
        return yaml.safe_load(file)


def due(tick, frequency, timestep):
    # 相位累加支持 150 Hz 等不能整除 4 kHz 的采样频率。
    return tick == 0 or int(tick * timestep * frequency) != int((tick - 1) * timestep * frequency)


def main():
    parser = argparse.ArgumentParser(description="Linux 遥控器手飞")
    parser.add_argument("--device", required=True, help="已标定遥控器的 /dev/input/eventN")
    parser.add_argument("--mapping", type=Path, required=True, help="calibrate_rc.py 生成的映射文件")
    parser.add_argument("--vehicle", type=Path, default=ROOT / "assets/vehicles/fpv5_beginner")
    parser.add_argument("--scene", type=Path, default=ROOT / "assets/scenes/obstacles.xml")
    parser.add_argument("--telemetry", action="store_true", help="每秒输出位置及遥控状态，供验收使用")
    parser.add_argument("--camera", choices=("follow", "fpv"), default="follow", help="启动时的视角")
    args = parser.parse_args()
    manual = load(ROOT / "configs/manual.yaml")
    sample_config = load(ROOT / "configs/hover.yaml")
    sensor_cfg = load(ROOT / "configs/sensors.yaml")
    estimator_cfg = load(ROOT / "configs/estimator.yaml")
    sim = Simulation(args.vehicle, args.scene, wind_world=manual["wind_world"])
    joint_id = sim.model.body_jntadr[sim.body]
    if joint_id < 0 or sim.model.jnt_type[joint_id] != mujoco.mjtJoint.mjJNT_FREE:
        raise ValueError("手飞示例需要机体自由关节")
    altitude_index = sim.model.jnt_qposadr[joint_id] + 2
    sim.data.qpos[altitude_index] = manual["start_height"]
    sensor = IdealSensors(sim)
    try:
        source = EvdevInput(args.device, load(args.mapping))
    except (OSError, ValueError, KeyError) as exc:
        raise SystemExit(f"无法打开或读取遥控器，请检查设备、权限和标定文件: {exc}") from exc
    controller = ManualController(manual)
    mixer = QuadMixer(sim.model.site_pos[sim.sites] - sim.model.body_ipos[sim.body], sim.signs)
    reset_requested = threading.Event()
    camera_requested = threading.Event()

    def key_callback(key):
        if key == 82:  # R：复位
            reset_requested.set()
        elif key == 86:  # V：切换视角
            camera_requested.set()

    def reset_filter():
        return ComplementaryEstimator(estimator_cfg), NoisySensors(sensor_cfg), ArmingGate(manual["arm_throttle_limit"])

    estimator, noisy, gate = reset_filter()
    command = reading = None
    throttles = (0.0,) * 4
    tick = 0
    start = time.monotonic()
    step = sim.model.opt.timestep
    viewer_started = False
    print("启动后请先关闭解锁开关、将油门降至最低，再打开解锁开关。R 键复位，V 键切换视角。")
    try:
        with mujoco.viewer.launch_passive(sim.model, sim.data, key_callback=key_callback) as viewer:
            viewer_started = True
            camera_mode = args.camera
            with viewer.lock():
                set_camera(viewer.cam, sim.model, sim.body, camera_mode)
            while viewer.is_running():
                if camera_requested.is_set():
                    next_mode = "fpv" if camera_mode == "follow" else "follow"
                    try:
                        with viewer.lock():
                            set_camera(viewer.cam, sim.model, sim.body, next_mode)
                        camera_mode = next_mode
                        print(f"当前视角: {camera_mode}", flush=True)
                    except ValueError as exc:
                        print(f"切换视角失败: {exc}", flush=True)
                    camera_requested.clear()
                if reset_requested.is_set():
                    with viewer.lock():
                        sim.reset()
                        sim.data.qpos[altitude_index] = manual["start_height"]
                    estimator, noisy, gate = reset_filter()
                    command = reading = None
                    throttles = (0.0,) * 4
                    tick = 0
                    start = time.monotonic()
                    reset_requested.clear()
                try:
                    if due(tick, manual["input_frequency"], step):
                        command = source.read()
                        gate.update(command)
                    with viewer.lock():
                        if due(tick, sample_config["imu_frequency"], step):
                            ideal = sensor.read()
                            if due(tick, sample_config["barometer_frequency"], step):
                                noisy.sample_pressure(ideal, 1 / sample_config["barometer_frequency"])
                            reading = noisy.sample_imu(ideal, 1 / sample_config["imu_frequency"], sim.data.time)
                        if due(tick, manual["control_frequency"], step):
                            state = estimator.update(reading, 1 / manual["control_frequency"])
                            throttles = mixer.mix(controller.update(state, command, gate.armed))
                        sim.step(throttles)
                except (OSError, KeyError, ValueError) as exc:
                    gate.disconnect()
                    raise SystemExit(f"输入或控制异常，已锁定并停止: {exc}") from exc
                if due(tick, manual["view_frequency"], step):
                    viewer.sync()
                if args.telemetry and due(tick, 1, step):
                    position = sim.data.xpos[sim.body]
                    lag = time.monotonic() - (start + sim.data.time)
                    print(f"t={sim.data.time:.2f} x={position[0]:.3f} y={position[1]:.3f} z={position[2]:.3f} "
                          f"armed={gate.armed} mode={'stabilize' if command.stabilize else 'rate'} "
                          f"throttle={command.throttle:.3f} lag={lag:.3f}", flush=True)
                tick += 1
                remaining = start + tick * step - time.monotonic()
                if remaining > 0:
                    time.sleep(remaining)
    finally:
        gate.disconnect()
        source.close()
        # MuJoCo 4.2 的 close 不等待渲染线程退出；留出清理时间，降低退出竞态。
        if viewer_started:
            time.sleep(1)


if __name__ == "__main__":
    main()
