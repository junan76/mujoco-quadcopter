"""组合 MJCF，并逐电机施加世界坐标系下的力和力矩。"""

from pathlib import Path
from math import isfinite

import mujoco
import numpy as np
import yaml

from dronesim.dynamics.motor import Motor


class Simulation:
    def __init__(self, vehicle: Path, scene: Path):
        vehicle, scene = Path(vehicle), Path(scene)
        with (vehicle / "params.yaml").open(encoding="utf-8") as f:
            params = yaml.safe_load(f)
        self.params = params
        spec = mujoco.MjSpec.from_file(str(scene))
        child = mujoco.MjSpec.from_file(str(vehicle / "model.xml"))
        prefix = "vehicle/"
        spec.attach(child, frame=spec.worldbody.add_frame(), prefix=prefix)
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self.body = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, prefix + params["body"])
        if self.body < 0:
            raise ValueError("找不到机体")
        self.motors = [Motor(params["max_thrust"], params["torque_to_thrust"],
                             params["time_constant"]) for _ in params["motors"]]
        self.sites = []
        self.signs = []
        if len(self.motors) != 4:
            raise ValueError("四旋翼需要四个电机")
        for motor in params["motors"]:
            site = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, prefix + motor["site"])
            if site < 0 or self.model.site_bodyid[site] != self.body:
                raise ValueError(f"电机位置无效: {motor['site']}")
            if motor["reaction_sign"] not in (-1, 1):
                raise ValueError("反扭矩方向必须为 +1 或 -1")
            self.sites.append(site)
            self.signs.append(motor["reaction_sign"])
        mujoco.mj_forward(self.model, self.data)

    def step(self, throttles):
        if len(throttles) != 4:
            raise ValueError("需要四路油门")
        if any(not isfinite(u) or not 0 <= u <= 1 for u in throttles):
            raise ValueError("油门必须是 [0, 1] 内的有限数")
        # mj_forward 更新当前姿态和各电机施力点；xmat 从机体系转到世界系。
        mujoco.mj_forward(self.model, self.data)
        axis = self.data.xmat[self.body].reshape(3, 3)[:, 2].copy()
        self.data.qfrc_applied[:] = 0
        for motor, site, sign, throttle in zip(self.motors, self.sites, self.signs, throttles):
            # 使用步长开始时的转速施力，随后积分到步长末尾。
            mujoco.mj_applyFT(self.model, self.data, axis * motor.thrust,
                              axis * (sign * motor.reaction_torque),
                              self.data.site_xpos[site], self.body, self.data.qfrc_applied)
            motor.advance(throttle, self.model.opt.timestep)
        mujoco.mj_step(self.model, self.data)
