"""Run the Go2 controller inside the official MuJoCo passive viewer."""

import os

for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[name] = "1"

import argparse
import faulthandler
import sys
import time
from queue import Empty, SimpleQueue

import glfw
import mujoco as mj
import mujoco.viewer
import numpy as np

from desktop import native_model
from robot import Robot
from tuning import DEFAULTS, Panel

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
        self.key_count = 0
        self.last_key = None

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
            self.key_count += 1
            self.last_key = key
            if key == glfw.KEY_BACKSPACE:
                self.reset()
            elif key == glfw.KEY_HOME:
                self.b.set_tuning(DEFAULTS)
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
        return f"{b.d.time:.1f}s  X{vx:+.2f} Y{vy:+.2f} W{w:+.2f} Z{z:.3f}"


def prepare_model(lite):
    m = native_model(tuning=True)
    if lite:
        # Only change visualization settings, not contacts or dynamics.
        m.vis.quality.shadowsize = 512
        m.vis.quality.offsamples = 0
        m.light_castshadow[:] = 0
    return m


def run(lite=False, diagnose=False):
    if sys.platform.startswith("linux") and not (
        os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")
    ):
        raise SystemExit(
            "No display. Reconnect from your desktop with ssh -X and check echo $DISPLAY."
        )
    b = Robot(prepare_model(lite))
    ctl = Teleop(b)
    panel = Panel(b.d)
    dt = b.m.opt.timestep
    print(
        f"MuJoCo {mj.__version__} | tap arrows to set velocity, Space to stop, Enter to pause.",
        flush=True,
    )
    print(
        "Arrows: change velocity | comma/period: turn | PgUp/PgDn: height | Backspace: reset",
        flush=True,
    )
    if diagnose:
        print("Waiting for MuJoCo Viewer...", flush=True)
        faulthandler.dump_traceback_later(15)
    with mujoco.viewer.launch_passive(
        b.m,
        b.d,
        key_callback=ctl.events.put,
        show_right_ui=True,
        show_left_ui=False,
    ) as view:
        with view.lock():
            view.cam.azimuth = 118
            view.cam.elevation = -21
            view.cam.distance = 1.55
            view.cam.lookat[:] = [0, 0, 0.21]
            view.opt.geomgroup[3] = 0
            # Keep the label in the viewer scene; it has no physical geometry.
            scene = view.user_scn
            if lite:
                scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = 0
                scene.flags[mj.mjtRndFlag.mjRND_REFLECTION] = 0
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
        if diagnose:
            print(
                "Viewer ready. Click the 3D area, tap Up once, then Space.", flush=True
            )
        report = last = time.perf_counter()
        prev_sim = b.d.time
        frames = 0
        max_wait = 0.0
        next_sync = last
        period = 1 / (12 if lite else 50)
        budget = 0.0
        while view.is_running():
            now = time.perf_counter()
            elapsed = min(0.05, now - last)
            last = now
            old_keys = ctl.key_count
            ctl.process()
            if diagnose and old_keys != ctl.key_count:
                print(f"[key] code={ctl.last_key} {ctl.label()}", flush=True)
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
            if now < next_sync:
                time.sleep(min(0.003, next_sync - now))
                continue
            next_sync = now + period
            started = time.perf_counter()
            with view.lock():
                view.cam.lookat[:2] = b.d.qpos[:2]
                label.pos[:] = b.d.qpos[:3] + [0, 0, 0.24]
                label.label = panel.status(ctl.label(), b.active)
            # GUI Reset can rewind the physics clock independently of the MPC.
            before = b.d.time
            view.sync()
            if b.d.time < before:
                ctl.reset()
                budget = 0.0
            values = panel.read()
            if values is not None:
                b.set_tuning(values)
            if diagnose:
                end = time.perf_counter()
                max_wait = max(max_wait, end - started)
                frames += 1
                if end - report >= 2.0:
                    duration = end - report
                    print(
                        f"[status] sim={b.d.time:.2f}s  rate={max(0.0, b.d.time - prev_sim) / duration:.2f}x  "
                        f"sync={frames / duration:.1f}Hz  max_wait={1000 * max_wait:.0f}ms  "
                        f"keys={ctl.key_count}  {ctl.label()}",
                        flush=True,
                    )
                    report, prev_sim, frames, max_wait = end, b.d.time, 0, 0.0
                    faulthandler.dump_traceback_later(15)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--lite",
        action="store_true",
        help="Use lower-cost lighting and sync at up to 12 Hz over X11.",
    )
    parser.add_argument(
        "--diagnose",
        action="store_true",
        help="Report input, simulation progress and viewer stalls to the terminal.",
    )
    args = parser.parse_args()
    try:
        run(lite=args.lite, diagnose=args.diagnose)
    except KeyboardInterrupt:
        pass
    finally:
        if args.diagnose:
            faulthandler.cancel_dump_traceback_later()
