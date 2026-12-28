"""机身各向同性二次阻力，向量和速度均使用世界系。"""

import math

import numpy as np


class BodyDrag:
    def __init__(self, air_density: float, drag_area: float, wind_world):
        self.wind_world = np.asarray(wind_world, dtype=float).copy()
        if self.wind_world.shape != (3,) or not np.isfinite(self.wind_world).all():
            raise ValueError("风速必须是世界系的三个有限数")
        if not math.isfinite(air_density) or air_density <= 0:
            raise ValueError("空气密度必须为正的有限数")
        if not math.isfinite(drag_area) or drag_area < 0:
            raise ValueError("阻力面积必须为非负有限数")
        self.factor = 0.5 * air_density * drag_area

    def force(self, velocity_world):
        velocity = np.asarray(velocity_world, dtype=float)
        if velocity.shape != (3,) or not np.isfinite(velocity).all():
            raise ValueError("速度必须是世界系的三个有限数")
        relative = velocity - self.wind_world
        return -self.factor * np.linalg.norm(relative) * relative
