"""低动态互补估计器：IMU 横滚俯仰、积分偏航、气压高度。"""

from math import asin, atan2, cos, pi, sin, sqrt, tan

from dronesim.control.types import SensorData, StateEstimate


class ComplementaryEstimator:
    def __init__(self, config):
        self.config = config
        self.roll = self.pitch = self.yaw = 0.0
        self.altitude = None
        self.vertical_velocity = 0.0

    def update(self, sensors: SensorData, dt: float) -> StateEstimate:
        if dt <= 0:
            raise ValueError("估计器步长必须为正")
        ax, ay, az = sensors.accelerometer
        p, q, r = sensors.gyro
        # 3-2-1 欧拉角，角速度在机体系；俯仰接近 ±90° 时不适用。
        if abs(cos(self.pitch)) < 0.1:
            raise ValueError("姿态超出欧拉角估计器适用范围")
        self.roll += dt * (p + sin(self.roll) * tan(self.pitch) * q + cos(self.roll) * tan(self.pitch) * r)
        self.pitch += dt * (cos(self.roll) * q - sin(self.roll) * r)
        self.yaw += dt * ((sin(self.roll) * q + cos(self.roll) * r) / cos(self.pitch))
        self.yaw = (self.yaw + pi) % (2 * pi) - pi
        norm = sqrt(ax*ax + ay*ay + az*az)
        if norm > 1e-6:
            measured_roll = atan2(ay, az)
            measured_pitch = asin(max(-1.0, min(1.0, -ax / norm)))
            correction = min(1.0, self.config["attitude_correction"] * dt)
            self.roll += correction * ((measured_roll - self.roll + pi) % (2 * pi) - pi)
            self.pitch += correction * (measured_pitch - self.pitch)
        if sensors.pressure <= 0:
            raise ValueError("气压必须为正")
        cfg = self.config
        baro_altitude = cfg["scale_height_m"] * (1 - (sensors.pressure / cfg["sea_level_pa"]) ** (1 / cfg["exponent"]))
        if self.altitude is None:
            self.altitude = baro_altitude
        error = baro_altitude - self.altitude
        self.altitude += dt * (self.vertical_velocity + cfg["altitude_correction"] * error)
        self.vertical_velocity += dt * cfg["vertical_velocity_correction"] * error
        cr, sr = cos(self.roll / 2), sin(self.roll / 2)
        cp, sp = cos(self.pitch / 2), sin(self.pitch / 2)
        cy, sy = cos(self.yaw / 2), sin(self.yaw / 2)
        # 四元数顺序 w,x,y,z，表示机体到世界的旋转。
        attitude = (cr*cp*cy + sr*sp*sy, sr*cp*cy - cr*sp*sy,
                    cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy)
        self.last_estimate = StateEstimate(attitude, sensors.gyro, self.altitude, self.vertical_velocity)
        return self.last_estimate
