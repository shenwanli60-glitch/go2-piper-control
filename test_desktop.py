"""Exercise the desktop model and keyboard logic without a display."""

import unittest

import glfw
import numpy as np

from desktop import Controls, native_model
from robot import Robot


class DesktopTest(unittest.TestCase):
    def test_visual_model(self):
        native = Robot(native_model())
        base = Robot()
        self.assertGreater(native.m.nmesh, 0)
        np.testing.assert_allclose(native.m.body_mass, base.m.body_mass)
        for b in (base, native):
            b.cmd[:3] = [0.3, 0, 0.4]
            for _ in range(500):
                b.step()
            self.assertFalse(b.bad)
        np.testing.assert_allclose(native.d.qpos, base.d.qpos, atol=1e-5)

    def test_key_control(self):
        robot = Robot()
        ctl = Controls(robot)

        def press(key):
            ctl.key(None, key, 0, glfw.PRESS, 0)
            ctl.command(0.02)

        press(glfw.KEY_W)
        press(glfw.KEY_Q)
        np.testing.assert_allclose(robot.cmd[:3], [0.32, 0, 0.65])
        ctl.key(None, glfw.KEY_W, 0, glfw.RELEASE, 0)
        ctl.command(0.02)
        np.testing.assert_allclose(robot.cmd[:3], [0, 0, 0.65])
        press(glfw.KEY_SPACE)
        np.testing.assert_allclose(robot.cmd[:3], 0)
        press(glfw.KEY_UP)
        self.assertGreater(robot.cmd[3], 0.32)
        press(glfw.KEY_P)
        press(glfw.KEY_W)
        np.testing.assert_allclose(robot.cmd[:3], 0)
        press(glfw.KEY_R)
        self.assertFalse(ctl.paused)
        np.testing.assert_allclose(robot.cmd, [0, 0, 0, 0.32])
