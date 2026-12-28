"""摇杆输入对应姿态自稳或角速度手动模式。"""

from math import asin, atan2

from dronesim.control.hover import clamp
from dronesim.control.types import ControlOutput, StateEstimate
from dronesim.input.commands import PilotCommand


class ManualController:
    def __init__(self, config):
        self.config = config

    def update(self, state: StateEstimate, command: PilotCommand, armed: bool) -> ControlOutput:
        if not armed:
            return ControlOutput(0, 0, 0, 0)
        cfg = self.config
        w, x, y, z = state.attitude  # w,x,y,z；机体到世界旋转。
        roll = atan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y))
        pitch = asin(clamp(2 * (w*y - z*x), -1, 1))
        if command.stabilize:
            errors = (command.roll * cfg["max_angle_rad"] - roll,
                      command.pitch * cfg["max_angle_rad"] - pitch)
            roll_torque = cfg["attitude_p"][0] * errors[0] - cfg["rate_p"][0] * state.angular_velocity[0]
            pitch_torque = cfg["attitude_p"][1] * errors[1] - cfg["rate_p"][1] * state.angular_velocity[1]
        else:
            roll_torque = cfg["rate_p"][0] * (command.roll * cfg["max_rate_rad_s"][0] - state.angular_velocity[0])
            pitch_torque = cfg["rate_p"][1] * (command.pitch * cfg["max_rate_rad_s"][1] - state.angular_velocity[1])
        yaw_torque = cfg["rate_p"][2] * (command.yaw * cfg["max_rate_rad_s"][2] - state.angular_velocity[2])
        # 油门是归一化目标转速；混控输入为归一化推力。
        return ControlOutput(command.throttle**2, clamp(roll_torque, -1, 1),
                             clamp(pitch_torque, -1, 1), clamp(yaw_torque, -1, 1))
