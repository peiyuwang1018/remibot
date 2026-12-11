"""Read and temporarily change the depth sensor's projector options."""

from dataclasses import dataclass
import math

import pyrealsense2 as rs


@dataclass(frozen=True)
class OptionRange:
    minimum: float
    maximum: float
    step: float

    def accepts(self, value):
        if not self.minimum <= value <= self.maximum:
            return False
        if self.step <= 0:
            return True
        steps = (value - self.minimum) / self.step
        return math.isclose(steps, round(steps), abs_tol=1e-5)


class EmitterControl:
    OPTIONS = {
        "laser_power": rs.option.laser_power,
        "emitter_enabled": rs.option.emitter_enabled,
        "emitter_on_off": rs.option.emitter_on_off,
        "emitter_always_on": rs.option.emitter_always_on,
    }

    def __init__(self, sensor, original=None):
        self.sensor = sensor
        self.original = self.read() if original is None else original.copy()
        self.changed = False

    def read(self):
        return {
            name: self.sensor.get_option(option)
            for name, option in self.OPTIONS.items()
            if self.sensor.supports(option)
        }

    def writable_range(self, name):
        option = self.OPTIONS[name]
        if not self.sensor.supports(option) or self.sensor.is_option_read_only(option):
            return None
        limits = self.sensor.get_option_range(option)
        return OptionRange(limits.min, limits.max, limits.step)

    def _set(self, name, value):
        limits = self.writable_range(name)
        if limits is None or not limits.accepts(value):
            raise ValueError(f"Unsupported {name} setting {value:g}")
        option = self.OPTIONS[name]
        if not math.isclose(self.sensor.get_option(option), value, abs_tol=1e-5):
            self.changed = True
            self.sensor.set_option(option, value)

    def set_enabled(self, enabled):
        limits = self.writable_range("emitter_enabled")
        if limits is None or not limits.accepts(int(enabled)):
            raise ValueError("The sensor does not support manual projector switching")
        # Disable interleaved or forced emission before selecting a steady mode.
        settings = self.read()
        for name in ("emitter_on_off", "emitter_always_on"):
            if settings.get(name, 0) != 0:
                self._set(name, 0)
        self._set("emitter_enabled", int(enabled))
        return self.read()

    def set_power(self, value):
        self._set("laser_power", value)
        return self.read()

    def restore(self):
        if not self.changed:
            return
        errors = []
        for name in self.OPTIONS:
            if name in self.original:
                try:
                    option = self.OPTIONS[name]
                    if not math.isclose(self.sensor.get_option(option), self.original[name], abs_tol=1e-5):
                        self._set(name, self.original[name])
                except (RuntimeError, ValueError) as exc:
                    errors.append(f"{name}: {exc}")
        if errors:
            raise RuntimeError("Could not restore projector settings: " + "; ".join(errors))
        self.changed = False
