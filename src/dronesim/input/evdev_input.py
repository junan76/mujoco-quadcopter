"""Linux evdev 遥控器；接受显式绑定的绝对轴和按键。"""

from evdev import InputDevice, ecodes

from dronesim.input.commands import map_axes


class EvdevInput:
    def __init__(self, device_path: str, mapping: dict):
        self.device = InputDevice(device_path)
        self.mapping = mapping
        self.codes = {settings["code"] for settings in mapping.values() if settings.get("type", "axis") == "axis"}
        self.keys = {settings["code"] for settings in mapping.values() if settings.get("type") == "key"}
        self.values = {}
        try:
            supported_keys = set(self.device.capabilities().get(ecodes.EV_KEY, []))
            if not self.keys <= supported_keys:
                raise ValueError(f"设备缺少按键: {sorted(self.keys - supported_keys)}")
            for code in self.codes:
                info = self.device.absinfo(code)
                if info is None:
                    raise ValueError(f"设备没有绝对轴 {code}")
                self.values[code] = info.value
            if self.keys:
                active = set(self.device.active_keys())
                for code in self.keys:
                    self.values[("key", code)] = int(code in active)
        except Exception:
            self.device.close()
            raise

    def read(self):
        try:
            for event in self.device.read():
                if event.type == ecodes.EV_SYN and event.code == ecodes.SYN_DROPPED:
                    raise OSError("输入事件溢出，需要重新连接和解锁")
                if event.type == ecodes.EV_ABS and event.code in self.codes:
                    self.values[event.code] = event.value
                if event.type == ecodes.EV_KEY and event.code in self.keys and event.value in (0, 1):
                    self.values[("key", event.code)] = event.value
        except BlockingIOError:
            pass
        return map_axes(self.values, self.mapping)

    def close(self):
        self.device.close()
