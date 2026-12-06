"""Open-loop throttle, for ESC/thrust calibration and system identification (step tests)."""
from __future__ import annotations

from .base import Controller


class Manual(Controller):
    NAME = "manual"
    PARAMS = {"u": (0.0, 0.0, 1.0, 0.005, "normalised motor-speed command")}

    def update(self, x, ref, dt):
        return self.g["u"], {}
