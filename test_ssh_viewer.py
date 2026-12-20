"""The SSH bridge can be tested locally over the same binary pipes, without X."""

import os
import select
import subprocess
import sys
import time
import unittest
from argparse import Namespace
from pathlib import Path

import glfw
import mujoco as mj
import numpy as np

from robot import Robot
from ssh_viewer import FRAME, KEYS, Playback, encode, ssh_command


class StreamTest(unittest.TestCase):
    def test_playback(self):
        b = Robot()
        d = mj.MjData(b.m)
        p = Playback()
        a = encode(b, False, 0)
        self.assertEqual(len(a), 228)
        b.d.time = 0.020
        b.d.qpos[0] = 0.01
        b.d.qpos[3:7] = [np.cos(0.1), 0, 0, np.sin(0.1)]
        z = encode(b, False, 0)
        p.feed(b"login banner\n" + a[:100], 1)
        self.assertFalse(p.frames)
        p.feed(a[100:] + z, 1.02)
        p.display(b.m, d, 1.03)
        self.assertAlmostEqual(d.qpos[0], 0.005, places=5)
        self.assertAlmostEqual(d.qpos[6], np.sin(0.05), places=5)
        self.assertIn("WAITING", p.display(b.m, d, 2))
        b.reset()
        p.feed(encode(b, True, 1), 3.0)
        self.assertIn("PAUSED", p.display(b.m, d, 3.0))
        self.assertEqual(d.time, 0)
        self.assertEqual(d.qpos[0], 0)

    def test_ssh_options(self):
        c = ssh_command(
            Namespace(
                host="example",
                identity="test key",
                port=2222,
                repo="/my project",
                python="venv/bin/python",
            )
        )
        self.assertIn("-x", c)
        self.assertIn("-T", c)
        self.assertIn("test key", c)
        self.assertIn("cd -- '/my project'", c[-1])
        self.assertEqual(c[-2], "example")

    @unittest.skipIf(os.name != "posix", "Linux pipe test")
    def test_real_server(self):
        def wait_frame(proc, predicate, timeout=5):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                if select.select([proc.stdout], [], [], 0.15)[0]:
                    raw = proc.stdout.read(FRAME.size)
                    self.assertEqual(len(raw), FRAME.size)
                    frame = FRAME.unpack(raw)
                    if predicate(frame):
                        return frame
            self.fail("State not observed")

        script = Path(__file__).with_name("ssh_viewer.py")
        with subprocess.Popen(
            [sys.executable, str(script), "--serve"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            env={**os.environ, "DISPLAY": ""},
            bufsize=0,
        ) as p:
            try:
                wait_frame(p, lambda f: f[2] > 0, 15)
                p.stdin.write(bytes([KEYS.index(glfw.KEY_UP)] * 3))
                wait_frame(p, lambda f: f[-4] > 0.29)
                # No heartbeat: the server clears velocity commands independently.
                wait_frame(p, lambda f: f[-4] == 0)
                p.stdin.write(bytes([KEYS.index(glfw.KEY_ENTER)]))
                wait_frame(p, lambda f: f[1] & 1)
                p.stdin.write(bytes([KEYS.index(glfw.KEY_BACKSPACE)]))
                wait_frame(p, lambda f: f[1] == 4 and f[2] < 0.25)
            finally:
                p.stdin.close()
                p.wait(timeout=5)
            self.assertEqual(p.returncode, 0)
