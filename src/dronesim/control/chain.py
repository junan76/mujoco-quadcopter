"""组合可替换控制模块；真值只能由调用者显式传入。"""

from dronesim.control.types import Controller, Estimator, Mixer, SensorData, StateEstimate, Target


class ControlChain:
    def __init__(self, controller: Controller, mixer: Mixer, estimator: Estimator | None = None):
        self.controller = controller
        self.mixer = mixer
        self.estimator = estimator

    def update(self, sensors: SensorData, target: Target, dt: float,
               *, ground_truth: StateEstimate | None = None) -> tuple[float, float, float, float]:
        if ground_truth is None:
            if self.estimator is None:
                raise ValueError("非真值模式需要估计器")
            state = self.estimator.update(sensors, dt)
        else:
            state = ground_truth
        return self.mixer.mix(self.controller.update(state, target, dt))
