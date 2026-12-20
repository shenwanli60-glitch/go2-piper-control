"""Exercise the solver directly, including speeds above the teleoperation limits."""

import argparse
import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import numpy as np

from robot import Robot

CASES = [
    [0.55, 0, 0],
    [0, 0.33, 0],
    [0, 0, 1.15],
    [0.46, 0.15, 0.95],
    [-0.46, 0, -0.8],
    [0.40, -0.3, 0],
]


def run(n):
    rng = np.random.default_rng(n)
    b = Robot()
    peak = 0
    for t in range(60):
        if n < len(CASES):
            vx, vy, w = CASES[n]
            height = [0.32, 0.285, 0.35, 0.32][t // 15]
        else:
            vx, vy, w = rng.choice([-1, 0, 1], 3) * [0.44, 0.26, 0.92]
            height = rng.uniform(0.28, 0.35)
            if t % 6 == 5:
                vx = vy = w = 0
        b.cmd[:] = [vx, vy, w, height]
        for k in range(round(1 / b.m.opt.timestep)):
            b.step()
            if b.bad:
                raise RuntimeError(f"case {n}, t={b.d.time:.3f}: {b.bad}")
            if k % 10 == 0:
                peak = max(peak, np.max(abs(b.pose()[1][:2])))
    print(
        f"case {n}: t={b.d.time:.1f}s, peak tilt component={np.degrees(peak):.2f} deg, clipped steps={b.sat}",
        flush=True,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", nargs="?", type=int, choices=range(9))
    args = parser.parse_args()
    for i in range(9) if args.case is None else [args.case]:
        run(i)
