"""Run the Go2 controller inside the official MuJoCo passive viewer."""

import os

for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[name] = "1"

import sys
import time
from queue import Empty, SimpleQueue

import glfw
import mujoco as mj
import mujoco.viewer
import numpy as np

from desktop import native_model
from robot import Robot

# The passive viewer only sends key presses, not releases. Tap to adjust
# setpoints. Avoid letter keys already bound to MuJoCo display flags.
ADJUST = {
    glfw.KEY_UP: (0, 0.1),
    glfw.KEY_DOWN: (0, -0.1),
    glfw.KEY_LEFT: (1, 0.1),
    glfw.KEY_RIGHT: (1, -0.1),
    glfw.KEY_COMMA: (2, 0.25),
    glfw.KEY_PERIOD: (2, -0.25),
    glfw.KEY_PAGE_UP: (3, 0.005),
    glfw.KEY_PAGE_DOWN: (3, -0.005),
}
LOW = (-0.45, -0.28, -1.0, 0.285)
HIGH = (0.45, 0.28, 1.0, 0.35)


class Teleop:
    def __init__(self, robot):
        self.b = robot
        self.paused = False
        self.events = SimpleQueue()

    def reset(self):
        self.b.reset()
        self.paused = False

    def process(self):
        # Only the simulation thread writes to the model or the controller.
        while True:
            try:
                key = self.events.get_nowait()
            except Empty:
                return
            if key == glfw.KEY_BACKSPACE:
                self.reset()
            elif key == glfw.KEY_SPACE:
                self.b.cmd[:3] = 0
            elif key == glfw.KEY_ENTER:
                self.b.cmd[:3] = 0
                self.paused = not self.paused
            elif key in ADJUST and not self.paused and not self.b.bad:
                i, step = ADJUST[key]
                self.b.cmd[i] = round(
                    float(np.clip(self.b.cmd[i] + step, LOW[i], HIGH[i])), 3
                )

    def label(self):
        b = self.b
        if b.bad:
            return "FAULT | Backspace to reset"
        if self.paused:
            return "PAUSED | Enter to resume"
        vx, vy, w, z = b.cmd
        return f"Cmd  X {vx:+.2f}   Y {vy:+.2f}   Yaw {w:+.2f}   Z {z:.3f}"


def run():
    if sys.platform.startswith("linux") and not (
        os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")
    ):
        raise SystemExit(
            "No display. Reconnect from your desktop with ssh -X and check echo $DISPLAY."
        )
    b = Robot(native_model())
    ctl = Teleop(b)
    dt = b.m.opt.timestep
    print(
        f"MuJoCo {mj.__version__} | tap arrows to set velocity, Space to stop, Enter to pause.",
        flush=True,
    )
    print(
        "Arrows: change velocity | comma/period: turn | PgUp/PgDn: height | Backspace: reset",
        flush=True,
    )
    with mujoco.viewer.launch_passive(
        b.m, b.d, key_callback=ctl.events.put, show_right_ui=False
    ) as view:
        with view.lock():
            view.cam.azimuth = 118
            view.cam.elevation = -21
            view.cam.distance = 1.55
            view.cam.lookat[:] = [0, 0, 0.21]
            view.opt.geomgroup[3] = 0
            # Keep the label in the viewer scene; it has no physical geometry.
            scene = view.user_scn
            label = scene.geoms[0]
            mj.mjv_initGeom(
                label,
                mj.mjtGeom.mjGEOM_LABEL,
                np.zeros(3),
                np.zeros(3),
                np.eye(3).ravel(),
                np.ones(4, dtype=np.float32),
            )
            scene.ngeom = 1
        last = time.perf_counter()
        budget = 0.0
        while view.is_running():
            now = time.perf_counter()
            elapsed = min(0.05, now - last)
            last = now
            ctl.process()
            if not ctl.paused and not b.bad:
                budget += elapsed
                while budget >= dt and not b.bad:
                    try:
                        b.step()
                    except (RuntimeError, np.linalg.LinAlgError) as exc:
                        b.bad = str(exc)
                    budget -= dt
                    if b.bad:
                        print(b.bad, flush=True)
            else:
                budget = 0.0
            with view.lock():
                view.cam.lookat[:2] = b.d.qpos[:2]
                label.pos[:] = b.d.qpos[:3] + [0, 0, 0.24]
                label.label = ctl.label()
            # GUI Reset can rewind the physics clock independently of the MPC.
            before = b.d.time
            view.sync()
            if b.d.time < before:
                ctl.reset()
                budget = 0.0
            time.sleep(max(0, 1 / 50 - (time.perf_counter() - now)))


if __name__ == "__main__":
    run()
