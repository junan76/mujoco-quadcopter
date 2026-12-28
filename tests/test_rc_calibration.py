import unittest
from contextlib import redirect_stdout
import io
from pathlib import Path
import tempfile
from unittest.mock import patch

from dronesim.input.calibration import bipolar_mapping, detect_axis, switch_mapping, unipolar_mapping
from dronesim.input.commands import map_axes


class CalibrationTests(unittest.TestCase):
    def test_detect_axis_and_reject_ambiguous_inputs(self):
        ranges = {0: (0, 2000), 1: (0, 2000)}
        self.assertEqual(detect_axis({0: 1000, 1: 1000}, {0: 0, 1: 1020}, ranges, set()), 0)
        with self.assertRaises(ValueError):
            detect_axis({0: 1000, 1: 1000}, {0: 0, 1: 2000}, ranges, set())
        with self.assertRaises(ValueError):
            detect_axis({0: 1000, 1: 1000}, {0: 0, 1: 1000}, ranges, {0})

    def test_direction_and_endpoints(self):
        axis = bipolar_mapping(2, 1000, 2000, 0, (0, 2000))
        self.assertTrue(axis["reverse"])
        self.assertEqual((axis["min"], axis["center"], axis["max"]), (0, 1000, 2000))
        self.assertTrue(unipolar_mapping(3, 2000, 0, (0, 2000))["reverse"])
        with self.assertRaises(ValueError):
            bipolar_mapping(2, 2000, 2000, 0, (0, 2000))

    def test_switch_axis_key_and_active_low(self):
        ranges = {5: (0, 2048)}
        axis = switch_mapping({5: 0}, {5: 1024}, set(), {310}, ranges, set(), set())
        self.assertEqual(axis["code"], 5)  # 开关同时发出轴和按键时优先使用轴。
        key = switch_mapping({5: 0}, {5: 0}, {310}, set(), ranges, set(), set())
        self.assertEqual(key, {"type": "key", "code": 310, "active_value": 0})
        axis_cfg = {"code": 0, "min": 0, "center": 50, "max": 100}
        mapping = {name: dict(axis_cfg) for name in ("roll", "pitch", "yaw", "throttle")}
        mapping.update(arm=key, mode={"type": "key", "code": 311, "active_value": 1})
        values = {0: 50, ("key", 310): 0, ("key", 311): 1}
        self.assertTrue(map_axes(values, mapping).arm)
        self.assertTrue(map_axes(values, mapping).stabilize)

    def test_evdev_key_initial_state_and_events(self):
        try:
            from evdev import ecodes
            from dronesim.input.evdev_input import EvdevInput
        except ImportError:
            self.skipTest("需要 input 可选依赖")
        from types import SimpleNamespace

        class FakeDevice:
            def capabilities(self):
                return {ecodes.EV_KEY: [310]}
            def absinfo(self, code):
                return SimpleNamespace(value=50)
            def active_keys(self):
                return []
            def read(self):
                return [SimpleNamespace(type=ecodes.EV_KEY, code=310, value=1)]
            def close(self):
                pass

        axis = {"code": 0, "min": 0, "center": 50, "max": 100}
        mapping = {name: dict(axis) for name in ("roll", "pitch", "yaw", "throttle", "mode")}
        mapping["arm"] = {"type": "key", "code": 310, "active_value": 1}
        with patch("dronesim.input.evdev_input.InputDevice", return_value=FakeDevice()):
            device = EvdevInput("fake", mapping)
            self.assertTrue(device.read().arm)
            device.close()

    def test_event_overflow_is_reported_for_disarming(self):
        try:
            from evdev import ecodes
            from dronesim.input.evdev_input import EvdevInput
        except ImportError:
            self.skipTest("需要 input 可选依赖")
        from types import SimpleNamespace

        class FakeDevice:
            def capabilities(self):
                return {}
            def absinfo(self, code):
                return SimpleNamespace(value=0)
            def read(self):
                return [SimpleNamespace(type=ecodes.EV_SYN, code=ecodes.SYN_DROPPED, value=0)]
            def close(self):
                pass

        axis = {"code": 0, "min": 0, "center": 50, "max": 100}
        mapping = {name: dict(axis) for name in ("roll", "pitch", "yaw", "throttle", "arm", "mode")}
        with patch("dronesim.input.evdev_input.InputDevice", return_value=FakeDevice()):
            device = EvdevInput("fake", mapping)
            with self.assertRaises(OSError):
                device.read()
            device.close()

    def test_interactive_program_saves_reusable_mapping(self):
        try:
            from evdev import ecodes
            from tools import calibrate_rc
        except ImportError:
            self.skipTest("需要 input 可选依赖")
        from types import SimpleNamespace
        import yaml

        base = {0: 1000, 1: 1000, 2: 1000, 3: 0, 4: 0}
        def axes(**changes):
            return {**base, **{int(k): v for k, v in changes.items()}}
        snapshots = [
            (axes(), set()), (axes(**{"0": 0}), set()), (axes(**{"0": 2000}), set()),
            (axes(), set()), (axes(**{"1": 0}), set()), (axes(**{"1": 2000}), set()),
            (axes(), set()), (axes(**{"2": 2000}), set()), (axes(**{"2": 0}), set()),
            (axes(), set()), (axes(**{"3": 2000}), set()),
            (axes(), set()), (axes(**{"4": 2000}), set()),
            (axes(**{"4": 2000}), set()), (axes(**{"4": 2000}), {310}),
        ]

        class FakeDevice:
            name, path, index = "Fake RC", "/dev/fake", -1
            def capabilities(self, absinfo=False):
                return {ecodes.EV_ABS: [(i, SimpleNamespace(min=0, max=2000)) for i in range(5)],
                        ecodes.EV_KEY: [310]}
            def absinfo(self, code):
                return SimpleNamespace(value=snapshots[self.index][0][code])
            def active_keys(self):
                return list(snapshots[self.index][1])
            def close(self):
                pass

        device = FakeDevice()
        def respond(_):
            device.index += 1
            return ""

        with tempfile.TemporaryDirectory() as directory:
            destination = Path(directory) / "remote.yaml"
            with patch.object(calibrate_rc, "InputDevice", return_value=device), \
                 patch("builtins.input", side_effect=respond), \
                 patch("sys.argv", ["calibrate_rc.py", "/dev/fake", str(destination)]), \
                 redirect_stdout(io.StringIO()):
                calibrate_rc.main()
            mapping = yaml.safe_load(destination.read_text())
            self.assertTrue(mapping["yaw"]["reverse"])
            self.assertEqual(mapping["arm"]["code"], 4)
            self.assertEqual(mapping["mode"], {"type": "key", "code": 310, "active_value": 1})
            values = {0: 1000, 1: 1000, 2: 1000, 3: 0, 4: 2000, ("key", 310): 1}
            command = map_axes(values, mapping)
            self.assertTrue(command.arm)
            self.assertTrue(command.stabilize)
            self.assertEqual(command.throttle, 0)


if __name__ == "__main__":
    unittest.main()
