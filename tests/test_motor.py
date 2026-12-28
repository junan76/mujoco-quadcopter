import math
import unittest

from dronesim.dynamics.motor import Motor


class MotorTests(unittest.TestCase):
    def test_step_response_and_full_thrust(self):
        motor = Motor(12.0, 0.014, 0.03)
        motor.advance(1.0, 0.03)
        self.assertAlmostEqual(motor.speed, 1 - math.exp(-1))
        for _ in range(9):
            motor.advance(1.0, 0.03)
        self.assertLess(abs(motor.thrust - 12.0) / 12.0, 0.01)
        self.assertAlmostEqual(motor.reaction_torque, 0.014 * motor.thrust)

    def test_equilibrium_hover_and_spindown(self):
        hover = math.sqrt(0.65 * 9.81 / (4 * 12))
        motor = Motor(12.0, 0.014, 0.03, speed=hover)
        motor.advance(hover, 0.01)
        self.assertAlmostEqual(4 * motor.thrust, 0.65 * 9.81)
        motor.advance(0.0, 0.03)
        self.assertAlmostEqual(motor.speed, hover * math.exp(-1))

    def test_invalid_inputs(self):
        with self.assertRaises(ValueError):
            Motor(12, 0.014, 0)
        motor = Motor(12, 0.014, 0.03)
        for throttle, dt in ((-0.1, 0.01), (1.1, 0.01), (0.5, 0), (float('nan'), 0.01)):
            with self.subTest(throttle=throttle, dt=dt), self.assertRaises(ValueError):
                motor.advance(throttle, dt)


if __name__ == '__main__':
    unittest.main()
