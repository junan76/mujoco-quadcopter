"""归一化转速的一阶电机模型；推力单位 N，反扭矩单位 N·m。"""

from dataclasses import dataclass
from math import expm1, isfinite


@dataclass
class Motor:
    max_thrust: float
    torque_to_thrust: float
    time_constant: float
    speed: float = 0.0

    def __post_init__(self):
        if not all(isfinite(x) for x in (self.max_thrust, self.torque_to_thrust,
                                          self.time_constant, self.speed)):
            raise ValueError("电机参数必须为有限数")
        if self.max_thrust <= 0 or self.torque_to_thrust < 0 or self.time_constant <= 0:
            raise ValueError("最大推力和时间常数必须为正，反扭矩比不能为负")
        if not 0 <= self.speed <= 1:
            raise ValueError("归一化转速必须在 [0, 1] 内")

    def advance(self, throttle: float, dt: float) -> None:
        """假设一个步长内油门不变，精确积分转速响应。"""
        if not isfinite(throttle) or not 0 <= throttle <= 1:
            raise ValueError("油门必须是 [0, 1] 内的有限数")
        if not isfinite(dt) or dt <= 0:
            raise ValueError("步长必须为正的有限数")
        self.speed += (throttle - self.speed) * -expm1(-dt / self.time_constant)

    @property
    def thrust(self) -> float:
        return self.max_thrust * self.speed**2

    @property
    def reaction_torque(self) -> float:
        """反扭矩大小；方向由电机布局决定。"""
        return self.torque_to_thrust * self.thrust
