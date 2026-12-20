"""Shared slider definitions. Only NumPy and MuJoCo are needed on the client."""

import xml.etree.ElementTree as ET
from typing import NamedTuple

import numpy as np


class Settings(NamedTuple):
    horizon: int = 10
    xy: float = 180.0
    tilt: float = 340.0
    mu: float = 0.45
    kp: float = 1600.0
    kd: float = 65.0
    lift: float = 0.045
    cycle: float = 0.48

    @classmethod
    def parse(cls, raw):
        values = np.asarray(raw, dtype=float)
        if values.shape != (COUNT,) or not np.isfinite(values).all():
            raise ValueError("Invalid controller settings")
        values = np.clip(values, LOW, HIGH)
        # Match integer prediction steps and the 2 ms simulation clock.
        values = np.round(values / STEP) * STEP
        return cls(int(values[0]), *map(float, np.round(values[1:], 6)))


DEFAULTS = Settings()
# Order is shared by the official viewer, remote protocol and the controller.
SLIDERS = (
    ("MPC steps", 5, 30, 1),
    ("MPC Qxy", 0, 1000, 1),
    ("MPC Qtilt", 0, 2000, 1),
    ("MPC mu", 0.1, 1, 0.01),
    ("WBC Kp", 0, 3000, 1),
    ("WBC Kd", 0, 150, 1),
    ("Lift (m)", 0.02, 0.12, 0.001),
    ("Cycle (s)", 0.3, 1, 0.004),
)
COUNT = len(SLIDERS)
LOW, HIGH, STEP = np.array([s[1:] for s in SLIDERS]).T


def add_controls(root):
    """Zero-gear channels for Viewer's Control panel, never for physical effort."""
    actuators = root.find("actuator")
    for motor in actuators:
        motor.set("group", "5")
    for i, (name, lo, hi, _) in enumerate(SLIDERS):
        actuators.insert(
            i,
            ET.Element(
                "motor",
                name=name,
                joint="FL_hip_joint",
                gear="0",
                ctrllimited="true",
                ctrlrange=f"{lo} {hi}",
            ),
        )


def sliders(data):
    raw = data.ctrl[:COUNT]
    # The native "Clear all" button zeros every channel.
    p = Settings.parse(raw) if np.any(raw) else DEFAULTS
    raw[:] = p
    return p


class Panel:
    def __init__(self, data):
        self.data = data
        self.desired = DEFAULTS
        self.reported = DEFAULTS
        data.ctrl[:COUNT] = DEFAULTS
        print(
            "Open Control on the right. Home: restore defaults. Backspace: reset simulation.",
            flush=True,
        )

    def read(self):
        p = sliders(self.data)
        if p != self.desired:
            self.desired = p
            return p
        return None

    def status(self, text, applied):
        if self.reported != applied:
            print("[applied]", applied, flush=True)
            self.reported = applied
        return ("Pending | " if applied != self.desired else "") + text
