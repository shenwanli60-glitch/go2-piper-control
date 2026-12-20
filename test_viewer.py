"""Official viewer keyboard and reset behavior, without a display."""

import unittest

import glfw
import numpy as np

from go2_viewer import Teleop, prepare_model
from robot import Robot


class ViewerTest(unittest.TestCase):
    def setUp(self):
        self.robot = Robot()
        self.teleop = Teleop(self.robot)

    def key(self, *keys):
        for k in keys:
            self.teleop.events.put(k)
        self.teleop.process()

    def test_adjust_stop_reset(self):
        self.key(
            glfw.KEY_UP, glfw.KEY_UP, glfw.KEY_RIGHT, glfw.KEY_COMMA, glfw.KEY_PAGE_UP
        )
        np.testing.assert_allclose(self.robot.cmd, [0.2, -0.1, 0.25, 0.325])
        self.teleop.process()
        np.testing.assert_allclose(self.robot.cmd, [0.2, -0.1, 0.25, 0.325])
        for _ in range(100):
            self.robot.step()
        self.key(glfw.KEY_SPACE)
        np.testing.assert_allclose(self.robot.cmd, [0, 0, 0, 0.325])
        self.key(glfw.KEY_ENTER, glfw.KEY_UP)
        self.assertTrue(self.teleop.paused)
        self.assertEqual(self.robot.cmd[0], 0)
        self.key(glfw.KEY_BACKSPACE)
        self.assertFalse(self.teleop.paused)
        self.assertEqual(self.robot.iter, 0)
        self.assertEqual(self.robot.d.time, 0)
        np.testing.assert_allclose(self.robot.cmd, [0, 0, 0, 0.32])

    def test_label_clock_and_key_count(self):
        text = self.teleop.label()
        for _ in range(100):
            self.robot.step()
        self.assertNotEqual(self.teleop.label(), text)
        self.key(glfw.KEY_UP, glfw.KEY_SPACE)
        self.assertEqual(self.teleop.key_count, 2)
        self.assertEqual(self.teleop.last_key, glfw.KEY_SPACE)
        self.key(glfw.KEY_ENTER)
        self.assertIn("PAUSED", self.teleop.label())

    def test_lite_keeps_motion(self):
        lite = Robot(prepare_model(True))
        self.assertFalse(np.any(lite.m.light_castshadow))
        for b in (lite, self.robot):
            b.cmd[:3] = [0.25, 0.1, 0.35]
            for _ in range(500):
                b.step()
            self.assertFalse(b.bad)
        np.testing.assert_allclose(lite.d.qpos, self.robot.d.qpos, atol=1e-5)

    def test_limits(self):
        for _ in range(50):
            self.key(glfw.KEY_DOWN, glfw.KEY_LEFT, glfw.KEY_PERIOD, glfw.KEY_PAGE_DOWN)
        np.testing.assert_allclose(self.robot.cmd, [-0.45, 0.28, -1, 0.285])
