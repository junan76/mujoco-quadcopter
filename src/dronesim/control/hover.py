"""M2 真值模式使用的简化高度和姿态 PD 控制器。"""

from math import asin, atan2, cos, pi

from dronesim.control.types import ControlOutput, StateEstimate, Target


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


class HoverController:
    def __init__(self, config):
        self.config = config

    def update(self, state: StateEstimate, target: Target, dt: float) -> ControlOutput:
        if not target.armed:
            return ControlOutput(0, 0, 0, 0)
        w, x, y, z = state.attitude  # 四元数 w,x,y,z，机体到世界
        roll = atan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y))
        pitch = asin(clamp(2 * (w*y - z*x), -1, 1))
        yaw = atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
        yaw_error = (target.yaw - yaw + pi) % (2 * pi) - pi
        cfg = self.config
        tilt = max(cos(roll) * cos(pitch), cfg["min_vertical_component"])
        thrust = (cfg["hover_thrust"] + cfg["altitude_p"] * (target.altitude - state.altitude)
                  - cfg["altitude_d"] * state.vertical_velocity) / tilt
        errors = (target.roll - roll, target.pitch - pitch, yaw_error)
        torques = [clamp(p * error - d * rate, -1, 1) for p, d, error, rate in
                   zip(cfg["attitude_p"], cfg["rate_d"], errors, state.angular_velocity)]
        return ControlOutput(clamp(thrust, 0, 1), *torques)
