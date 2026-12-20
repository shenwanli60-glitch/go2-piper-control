"""Test the same controller and watchdog used by browser sessions."""

import asyncio
import unittest
from contextlib import suppress
from time import perf_counter

import numpy as np

from app import TIMEOUT, Console


class ConsoleTest(unittest.IsolatedAsyncioTestCase):
    def test_commands(self):
        c = Console()
        c.input({"action": "drive", "cmd": [1, -1, 2, 0.1]})
        np.testing.assert_allclose(c.robot.cmd, [0.45, -0.28, 1, 0.285])
        for value in ([0, 0, 1], [0, float("nan"), 0, 0.32]):
            with self.assertRaises(ValueError):
                c.input({"action": "drive", "cmd": value})
        c.input({"action": "pause"})
        c.input({"action": "drive", "cmd": [0.3, 0, 0, 0.32]})
        np.testing.assert_allclose(c.robot.cmd[:3], 0)
        c.input({"action": "reset"})
        self.assertFalse(c.paused)
        np.testing.assert_allclose(c.robot.cmd, [0, 0, 0, 0.32])
        self.assertEqual(c.snapshot()["epoch"], 1)

    async def test_watchdog(self):
        c = Console()
        c.input({"action": "drive", "cmd": [0.3, 0, 0.8, 0.31]})
        c.last = perf_counter() - TIMEOUT - 0.01
        task = asyncio.create_task(c.simulate())
        try:
            await asyncio.sleep(0.015)
            np.testing.assert_allclose(c.robot.cmd, [0, 0, 0, 0.31])
        finally:
            task.cancel()
            with suppress(asyncio.CancelledError):
                await task
