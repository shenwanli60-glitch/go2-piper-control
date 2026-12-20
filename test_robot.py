"""Numerical regression tests. Run with python -m unittest -v."""

import os
import unittest

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import numpy as np

from robot import Robot, rz, wrap


class Go2Test(unittest.TestCase):
    def setUp(self):
        self.b = Robot()

    def run_for(self, duration, cmd):
        b = self.b
        b.cmd[:] = cmd
        rows = []
        for k in range(round(duration / b.m.opt.timestep)):
            b.step()
            self.assertFalse(b.bad)
            if k % 10 == 0:
                _, angles = b.pose()
                self.assertLess(np.max(abs(angles[:2])), 0.28)
                self.assertTrue(
                    np.all(abs(b.d.ctrl) <= b.m.actuator_ctrlrange[:, 1] + 1e-6)
                )
                self.assertTrue(np.all(b.forces[~b.stance] == 0.0))
                self.assertTrue(
                    np.all(abs(b.forces[:, :2]) <= 0.45 * b.forces[:, 2:] + 0.12)
                )
                rows.append(
                    np.r_[rz(-angles[2]) @ b.d.qvel[:3], b.d.qvel[5], b.d.qpos[2]]
                )
        return np.mean(rows[-40:], axis=0)

    def test_motion_and_braking(self):
        self.run_for(0.6, [0, 0, 0, 0.32])
        for vx, vy, w in [
            (0.32, 0, 0),
            (0, 0.22, 0),
            (0, 0, 0.8),
            (-0.25, 0.12, -0.5),
            (0, 0, 0),
        ]:
            a = self.run_for(2.5, [vx, vy, w, 0.32])
            np.testing.assert_allclose(a[[0, 1, 3]], [vx, vy, w], atol=0.075)
        self.assertEqual(self.b.phase, -1)
        self.assertEqual(self.b.sat, 0)

    def test_height_and_reset(self):
        for h in [0.285, 0.35, 0.32]:
            a = self.run_for(2.4, [0, 0, 0, h])
            self.assertAlmostEqual(a[4], h, delta=0.009)
        self.b.reset()
        self.assertEqual(self.b.d.time, 0)
        self.assertAlmostEqual(self.b.d.qpos[2], 0.32)

    def test_yaw_wrap(self):
        self.run_for(5.0, [0.24, 0, 1.0, 0.32])
        self.assertLess(abs(wrap(self.b.pose()[1][2] - 4.8)), 0.35)
