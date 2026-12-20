"""Control panel, gait boundary, and streaming regression tests."""

import unittest

import glfw
import mujoco as mj
import numpy as np

from desktop import native_model
from go2_viewer import Teleop
from robot import Robot, swing
from ssh_viewer import KEYS, PARAMS, TUNE, Commands, Playback, encode
from tuning import COUNT, DEFAULTS, SLIDERS, Settings, sliders


class TuningTest(unittest.TestCase):
    def test_control_channels_are_passive(self):
        b = Robot(native_model(tuning=True))
        self.assertEqual(
            [b.m.actuator(i).name for i in range(COUNT)], [s[0] for s in SLIDERS]
        )
        self.assertEqual(b.m.nu, COUNT + 12)
        self.assertEqual(sliders(b.d), DEFAULTS)
        b.d.ctrl[:COUNT] = [28, 750, 1420, 0.9, 2500, 110, 0.09, 0.62]
        mj.mj_forward(b.m, b.d)
        np.testing.assert_allclose(b.d.qfrc_actuator, 0)
        b.d.ctrl[:] = 0
        self.assertEqual(sliders(b.d), DEFAULTS)
        b.step()
        np.testing.assert_allclose(b.d.ctrl[:COUNT], DEFAULTS)

    def test_bounds(self):
        np.testing.assert_allclose(
            Settings.parse([-1] * COUNT), [s[1] for s in SLIDERS]
        )
        np.testing.assert_allclose(
            Settings.parse([1e5] * COUNT), [s[2] for s in SLIDERS]
        )
        with self.assertRaises(ValueError):
            Settings.parse([np.nan] * COUNT)

    def test_mid_swing_application(self):
        b = Robot()
        b.cmd[0] = 0.18
        for _ in range(30):
            b.step()
        self.assertEqual(b.phase, 0)
        goal = Settings(14, 250.0, 410.0, 0.39, 1800.0, 70.0, 0.06, 0.56)
        b.set_tuning(goal)
        while b.phase == 0:
            b.step()
        self.assertEqual(b.active, goal._replace(cycle=0.48, lift=0.045))
        self.assertEqual(b.pred.shape, (14, 12))
        self.assertEqual(b.mpc.A.shape, (280, 168))
        self.assertAlmostEqual(b.mpc.A[1, 2], -0.39)
        np.testing.assert_allclose(b.mpc.weights[:5], [250, 250, 1400, 410, 410])
        while b.phase != 5 and b.iter < 200:
            b.step()
        self.assertTrue(b.stance.all())
        self.assertEqual(b.active, goal)
        self.assertAlmostEqual(
            swing(np.zeros(3), np.zeros(3), 0.5, b.flight, b.active.lift)[0][2], 0.06
        )
        last = b.iter
        while b.iter - last < 280:
            b.step()
        self.assertFalse(b.bad)
        self.assertEqual(b.phase, 5)
        self.assertEqual(b.stage_start, last - 1 + 280)
        ctl = Teleop(b)
        ctl.events.put(glfw.KEY_HOME)
        ctl.process()
        self.assertEqual(b.requested, DEFAULTS)
        self.assertGreater(b.d.time, 0)
        for _ in range(180):
            b.step()
        self.assertEqual(b.active, DEFAULTS)

    def test_fragmented_tuning_packet(self):
        b = Robot()
        ctl = Teleop(b)
        decoder = Commands()
        goal = Settings(8, 230, 460, 0.43, 1700, 68, 0.051, 0.528)
        packet = bytes([TUNE]) + PARAMS.pack(*goal)
        for byte in packet[:-1]:
            decoder.feed(bytes([byte]), ctl)
        self.assertEqual(b.requested, DEFAULTS)
        decoder.feed(packet[-1:] + bytes([KEYS.index(glfw.KEY_UP)]), ctl)
        self.assertEqual(b.requested, goal)
        self.assertAlmostEqual(b.cmd[0], 0.1)
        rx = Playback()
        rx.feed(encode(b, False, 0), 1)
        self.assertEqual(rx.active, DEFAULTS)
        b.step()
        rx.feed(encode(b, False, 0), 2)
        self.assertEqual(rx.active, goal)
        decoder.feed(bytes([KEYS.index(glfw.KEY_BACKSPACE)]), ctl)
        self.assertEqual(b.requested, DEFAULTS)
        self.assertEqual(decoder.epoch, 1)
