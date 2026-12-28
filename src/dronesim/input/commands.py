"""从标定轴值构造指令，并确保只能在低油门的上升沿解锁。"""

from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class PilotCommand:
    roll: float
    pitch: float
    yaw: float
    throttle: float
    arm: bool
    stabilize: bool


def normalize_axis(value: float, settings: dict, *, unipolar: bool = False) -> float:
    low, center, high = (settings[key] for key in ("min", "center", "max"))
    if not all(isfinite(v) for v in (value, low, center, high)) or not low < center < high:
        raise ValueError("输入轴的最小值、中点和最大值无效")
    value = max(low, min(high, value))
    if unipolar:
        result = (value - low) / (high - low)
        return 1 - result if settings.get("reverse", False) else result
    result = ((value - center) / (high - center) if value >= center
              else (value - center) / (center - low))
    return -result if settings.get("reverse", False) else result


def map_axes(values: dict, mapping: dict) -> PilotCommand:
    def read(name, unipolar=False):
        config = mapping[name]
        if config.get("type", "axis") == "key":
            if not unipolar:
                raise ValueError(f"{name} 需要模拟轴，不能绑定按键")
            return float(values[("key", config["code"])] == config["active_value"])
        if config.get("type", "axis") != "axis":
            raise ValueError(f"未知输入类型: {config['type']}")
        return normalize_axis(values[config["code"]], config, unipolar=unipolar)

    return PilotCommand(read("roll"), read("pitch"), read("yaw"), read("throttle", True),
                        read("arm", True) > 0.5, read("mode", True) > 0.5)


class ArmingGate:
    def __init__(self, throttle_limit: float):
        if not 0 <= throttle_limit < 1:
            raise ValueError("解锁油门限制必须在 [0, 1) 内")
        self.throttle_limit = throttle_limit
        self.armed = False
        self.previous_arm = True  # 启动后必须先关闭开关，再请求解锁。

    def update(self, command: PilotCommand) -> bool:
        if not command.arm:
            self.armed = False
        elif not self.previous_arm and command.throttle <= self.throttle_limit:
            self.armed = True
        self.previous_arm = command.arm
        return self.armed

    def disconnect(self) -> None:
        self.armed = False
        self.previous_arm = True
