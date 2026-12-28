from pathlib import Path
import unittest
import math

import yaml

from dronesim.control.manual import ManualController
from dronesim.control.mixer import QuadMixer
from dronesim.control.types import StateEstimate
from dronesim.core.simulation import Simulation
from dronesim.input.commands import ArmingGate, PilotCommand, map_axes, normalize_axis
from dronesim.sensors.ideal import GroundTruth

ROOT = Path(__file__).resolve().parents[1]


class ManualTests(unittest.TestCase):
    def test_mapping_and_direction(self):
        axis = {"min": 0, "center": 50, "max": 100, "reverse": False}
        self.assertEqual(normalize_axis(0, axis), -1)
        self.assertEqual(normalize_axis(50, axis), 0)
        self.assertEqual(normalize_axis(100, axis), 1)
        self.assertEqual(normalize_axis(0, {**axis, "reverse": True}, unipolar=True), 1)
        mapping = {name: {**axis, "code": i} for i, name in enumerate(
            ("roll", "pitch", "yaw", "throttle", "arm", "mode"))}
        command = map_axes({0: 100, 1: 50, 2: 0, 3: 25, 4: 100, 5: 0}, mapping)
        self.assertEqual(command, PilotCommand(1, 0, -1, 0.25, True, False))

    def test_arming_requires_low_throttle_and_new_switch_edge(self):
        gate = ArmingGate(0.05)
        def command(arm, throttle):
            return PilotCommand(0, 0, 0, throttle, arm, True)
        self.assertFalse(gate.update(command(True, 0)))
        self.assertFalse(gate.update(command(False, 0.8)))
        self.assertFalse(gate.update(command(True, 0.8)))
        self.assertFalse(gate.update(command(True, 0)))
        self.assertFalse(gate.update(command(False, 0)))
        self.assertTrue(gate.update(command(True, 0)))
        gate.disconnect()
        self.assertFalse(gate.update(command(True, 0)))

    def test_modes_and_motor_lock(self):
        with (ROOT / "configs/manual.yaml").open(encoding="utf-8") as file:
            controller = ManualController(yaml.safe_load(file))
        state = StateEstimate((1, 0, 0, 0), (0, 0, 0), 1, 0)
        stabilized = PilotCommand(1, 0, 0, 0.5, True, True)
        manual = PilotCommand(1, 0, 0, 0.5, True, False)
        self.assertEqual(controller.update(state, stabilized, False).thrust, 0)
        self.assertGreater(controller.update(state, stabilized, True).roll, 0)
        self.assertGreater(controller.update(state, manual, True).roll, 0)
        self.assertNotEqual(controller.update(state, stabilized, True).roll,
                            controller.update(state, manual, True).roll)

    def test_scripted_takeoff_and_landing(self):
        sim = Simulation(ROOT / "assets/vehicles/fpv5", ROOT / "assets/scenes/obstacles.xml")
        sim.data.qpos[2] = 0.03
        with (ROOT / "configs/manual.yaml").open(encoding="utf-8") as file:
            controller = ManualController(yaml.safe_load(file))
        mixer = QuadMixer(sim.model.site_pos[sim.sites] - sim.model.body_ipos[sim.body], sim.signs)
        truth = GroundTruth(sim)
        maximum = 0
        for tick in range(12000):
            if tick % 8 == 0:
                state = truth.read()
                maximum = max(maximum, state.altitude)
                throttle = 0.5 if tick < 1800 else 0
                command = PilotCommand(0, 0, 0, throttle, True, True)
                throttles = mixer.mix(controller.update(state, command, True))
            sim.step(throttles)
        self.assertGreater(maximum, 0.3)
        self.assertLess(sim.data.xpos[sim.body, 2], 0.03)
        self.assertGreater(sim.data.ncon, 0)

    def test_beginner_vehicle_has_lower_thrust(self):
        sim = Simulation(ROOT / "assets/vehicles/fpv5_beginner", ROOT / "assets/scenes/flat.xml")
        self.assertEqual(sim.motors[0].max_thrust, 3.0)
        hover = math.sqrt(sim.model.body_mass[sim.body] * abs(sim.model.opt.gravity[2]) / 12)
        self.assertGreater(hover, 0.7)
        self.assertLess(hover, 0.75)


if __name__ == "__main__":
    unittest.main()
