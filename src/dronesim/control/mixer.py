"""按机体布局分配推力，输出目标归一化转速。"""

import numpy as np

from dronesim.control.types import ControlOutput


class QuadMixer:
    def __init__(self, positions, reaction_signs):
        positions = np.asarray(positions, dtype=float)
        signs = np.asarray(reaction_signs, dtype=float)
        if positions.shape != (4, 3) or signs.shape != (4,) or not np.all(np.isin(signs, [-1, 1])):
            raise ValueError("需要四个电机位置和四个反扭矩方向")
        # 机体系前、左、上；叉积给出横滚 y、俯仰 -x。
        roll, pitch = positions[:, 1], -positions[:, 0]
        if max(abs(roll)) == 0 or max(abs(pitch)) == 0:
            raise ValueError("电机布局无横滚或俯仰力臂")
        self.matrix = np.array([np.ones(4), roll / max(abs(roll)),
                                pitch / max(abs(pitch)), signs])
        if np.linalg.matrix_rank(self.matrix) != 4:
            raise ValueError("电机布局不能独立控制四个通道")

    def mix(self, output: ControlOutput) -> tuple[float, float, float, float]:
        command = np.array([output.thrust, output.roll, output.pitch, output.yaw])
        if not np.isfinite(command).all():
            raise ValueError("控制指令必须为有限数")
        # 每路均以四电机各自最大推力对应的力或力矩为 1；饱和逐电机裁剪。
        thrusts = np.linalg.solve(self.matrix, 4 * command)
        speeds = np.sqrt(np.clip(thrusts, 0, 1))
        return tuple(float(value) for value in speeds)
