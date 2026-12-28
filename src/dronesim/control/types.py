"""控制链路交换的数据；坐标均为右手系。"""

from dataclasses import dataclass
from typing import Protocol

Vector3 = tuple[float, float, float]


@dataclass(frozen=True)
class SensorData:
    gyro: Vector3  # 机体系，rad/s
    accelerometer: Vector3  # 机体系比力，m/s²
    pressure: float  # Pa


@dataclass(frozen=True)
class StateEstimate:
    attitude: tuple[float, float, float, float]  # 机体到世界的四元数 w,x,y,z
    angular_velocity: Vector3  # 机体系 rad/s
    altitude: float  # 世界系 z，m
    vertical_velocity: float  # 世界系 z 速度，m/s


@dataclass(frozen=True)
class Target:
    altitude: float  # m；M2 悬停示例的目标
    roll: float = 0.0  # rad
    pitch: float = 0.0  # rad
    yaw: float = 0.0  # rad
    armed: bool = True
    throttle: float = 0.0  # 归一化油门，供其他飞行模式使用
    mode: str = "altitude_hold"


@dataclass(frozen=True)
class ControlOutput:
    thrust: float  # 相对四电机最大总推力，0..1
    roll: float  # 三轴力矩归一化，-1..1
    pitch: float
    yaw: float


class Estimator(Protocol):
    def update(self, sensors: SensorData, dt: float) -> StateEstimate: ...


class Controller(Protocol):
    def update(self, state: StateEstimate, target: Target, dt: float) -> ControlOutput: ...


class Mixer(Protocol):
    def mix(self, output: ControlOutput) -> tuple[float, float, float, float]: ...
