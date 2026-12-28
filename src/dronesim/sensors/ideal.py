"""把 MuJoCo 测量转换成控制模块可使用的数据。"""

import mujoco
import numpy as np

from dronesim.control.types import SensorData, StateEstimate


class IdealSensors:
    def __init__(self, simulation):
        self.sim = simulation
        self.ids = []
        for name in ("vehicle/gyro", "vehicle/accelerometer"):
            sensor_id = mujoco.mj_name2id(simulation.model, mujoco.mjtObj.mjOBJ_SENSOR, name)
            if sensor_id < 0 or simulation.model.sensor_dim[sensor_id] != 3:
                raise ValueError(f"缺少三轴传感器: {name}")
            self.ids.append(sensor_id)

    def read(self) -> SensorData:
        mujoco.mj_forward(self.sim.model, self.sim.data)
        values = []
        for sensor_id in self.ids:
            address = self.sim.model.sensor_adr[sensor_id]
            values.append(tuple(float(x) for x in self.sim.data.sensordata[address:address + 3]))
        altitude = float(self.sim.data.xpos[self.sim.body, 2])
        if not -500 <= altitude <= 11000:
            raise ValueError("气压模型仅适用于 -500 至 11000 m")
        barometer = self.sim.params["barometer"]
        pressure = barometer["sea_level_pa"] * (1 - altitude / barometer["scale_height_m"]) ** barometer["exponent"]
        return SensorData(*values, pressure)


class GroundTruth:
    """仅供显式调试真值模式使用，不能作为真实传感器。"""

    def __init__(self, simulation):
        self.sim = simulation

    def read(self) -> StateEstimate:
        sim = self.sim
        mujoco.mj_forward(sim.model, sim.data)
        velocity_world = np.zeros(6)
        velocity_body = np.zeros(6)
        mujoco.mj_objectVelocity(sim.model, sim.data, mujoco.mjtObj.mjOBJ_BODY,
                                 sim.body, velocity_world, 0)
        mujoco.mj_objectVelocity(sim.model, sim.data, mujoco.mjtObj.mjOBJ_BODY,
                                 sim.body, velocity_body, 1)
        return StateEstimate(
            tuple(float(x) for x in sim.data.xquat[sim.body]),  # w,x,y,z，机体到世界
            tuple(float(x) for x in velocity_body[:3]),
            float(sim.data.xpos[sim.body, 2]), float(velocity_world[5]),
        )
