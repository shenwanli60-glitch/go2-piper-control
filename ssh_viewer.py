"""Official local MuJoCo viewer with remote Go2 physics over SSH stdio (Linux)."""

import argparse
import os
import select
import shlex
import struct
import subprocess
import sys
import time
from collections import deque
from contextlib import suppress
from queue import SimpleQueue

for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[name] = "1"

import glfw
import mujoco as mj
import numpy as np

from desktop import native_model
from tuning import COUNT, DEFAULTS, Panel, Settings

# One pipe write per state: generation + flags, time, qpos, qvel, ctrl, cmd.
# The short marker allows the client to skip a shell's login banner.
MAGIC = b"GO2T"
FRAME = struct.Struct(f"<4sId{53 + COUNT}f")
TUNE = 255
PARAMS = struct.Struct(f"<{COUNT}f")
KEYS = (
    0,
    glfw.KEY_UP,
    glfw.KEY_DOWN,
    glfw.KEY_LEFT,
    glfw.KEY_RIGHT,
    glfw.KEY_COMMA,
    glfw.KEY_PERIOD,
    glfw.KEY_PAGE_UP,
    glfw.KEY_PAGE_DOWN,
    glfw.KEY_SPACE,
    glfw.KEY_ENTER,
    glfw.KEY_BACKSPACE,
    glfw.KEY_HOME,
)
PERIOD = 0.020


def encode(robot, paused, epoch):
    d = robot.d
    flags = (epoch << 2) | int(paused) | (2 if robot.bad else 0)
    return FRAME.pack(
        MAGIC, flags, d.time, *d.qpos, *d.qvel, *d.ctrl[-12:], *robot.active, *robot.cmd
    )


class Commands:
    """Decode the byte stream even when SSH splits or joins parameter packets."""

    def __init__(self):
        self.pending = bytearray()
        self.epoch = 0

    def feed(self, incoming, ctl):
        self.pending.extend(incoming)
        while self.pending:
            code = self.pending[0]
            if code == TUNE:
                if len(self.pending) < 1 + PARAMS.size:
                    break
                raw = PARAMS.unpack_from(self.pending, 1)
                del self.pending[: 1 + PARAMS.size]
                if np.isfinite(raw).all():
                    ctl.b.set_tuning(Settings.parse(raw))
            else:
                del self.pending[0]
                if 0 < code < len(KEYS):
                    key = KEYS[code]
                    if key == glfw.KEY_BACKSPACE:
                        self.epoch += 1
                    ctl.events.put(key)
                    ctl.process()


class Playback:
    """Interpolate only recent positions, with quaternion-aware MuJoCo operations."""

    def __init__(self):
        self.pending = bytearray()
        self.frames = deque(maxlen=6)
        self.last_rx = 0.0
        self.cursor = 0.0
        self.active = DEFAULTS

    def feed(self, raw, now):
        self.pending.extend(raw)
        while len(self.pending) >= FRAME.size:
            if self.pending.startswith(b"GO2!"):
                raise SystemExit(
                    "Update the server repo with git pull --ff-only before using the tuning panel."
                )
            if not self.pending.startswith(MAGIC):
                start = self.pending.find(MAGIC)
                if start < 0:
                    del self.pending[:-3]
                    return
                del self.pending[:start]
                continue
            _, flags, t, *values = FRAME.unpack_from(self.pending)
            del self.pending[: FRAME.size]
            state = np.array(values)
            if not np.isfinite(state).all() or not np.isfinite(t):
                raise ValueError("Invalid Go2 state")
            if self.frames and (self.frames[-1][0] != flags or t <= self.frames[-1][1]):
                self.frames.clear()
            if not self.frames:
                self.cursor = t
            self.frames.append((flags, t, state))
            self.last_rx = now
            self.active = Settings.parse(state[49:-4])

    def display(self, m, d, now):
        flags, t, x = self.frames[-1]
        # A one-frame playout delay absorbs short bursts without building a queue.
        self.cursor = max(self.cursor, min(t, t - PERIOD + now - self.last_rx))
        while len(self.frames) > 1 and self.frames[1][1] <= self.cursor:
            self.frames.popleft()
        _, t0, a = self.frames[0]
        d.qpos[:] = a[:19]
        d.qvel[:] = a[19:37]
        if len(self.frames) > 1:
            _, t1, b = self.frames[1]
            dt = t1 - t0
            u = max(0.0, min(1.0, (self.cursor - t0) / dt))
            v = np.empty(m.nv)
            mj.mj_differentiatePos(m, v, dt, a[:19], b[:19])
            mj.mj_integratePos(m, d.qpos, v, u * dt)
            d.qvel[:] += u * (b[19:37] - d.qvel)
        d.ctrl[-12:] = a[37:49]
        d.time = self.cursor
        mj.mj_forward(m, d)
        if now - self.last_rx > 0.6:
            return "WAITING FOR SERVER"
        if flags & 2:
            return "FAULT | Backspace to reset"
        if flags & 1:
            return "PAUSED | Enter to resume"
        vx, vy, w, z = x[-4:]
        return f"{t:.1f}s  X{vx:+.2f} Y{vy:+.2f} W{w:+.2f} Z{z:.3f}"


def serve():
    # The server requires no X11 display. It owns all physics and torque control.
    from go2_viewer import Teleop
    from robot import Robot

    robot = Robot()
    ctl = Teleop(robot)
    dt = robot.m.opt.timestep
    commands = Commands()
    budget = 0.0
    last = sent = contact = time.monotonic()
    while True:
        ready, _, _ = select.select([0], [], [], 0.001)
        now = time.monotonic()
        if ready:
            incoming = os.read(0, 4096)
            if not incoming:
                return
            contact = now
            commands.feed(incoming, ctl)
        if now - contact > 0.75:
            robot.cmd[:3] = 0
        if now - contact > 8:
            return
        budget += min(now - last, 0.05)
        last = now
        if ctl.paused or robot.bad:
            budget = 0.0
        while budget >= dt and not robot.bad:
            try:
                robot.step()
            except (RuntimeError, np.linalg.LinAlgError) as exc:
                robot.bad = str(exc)
            if robot.bad:
                print(robot.bad, file=sys.stderr, flush=True)
            budget -= dt
        if now - sent >= PERIOD:
            sent += max(1, int((now - sent) / PERIOD)) * PERIOD
            # A slow SSH reader must not block the physics loop.
            if select.select([], [1], [], 0)[1]:
                os.write(1, encode(robot, ctl.paused, commands.epoch))


def ssh_command(args):
    if not args.host or args.host.startswith("-"):
        raise ValueError("Expected a user@host or SSH alias")
    cmd = [
        "ssh",
        "-T",
        "-x",
        "-o",
        "ServerAliveInterval=5",
        "-o",
        "ServerAliveCountMax=2",
    ]
    if args.identity:
        cmd += ["-i", os.path.expanduser(args.identity)]
    if args.port:
        cmd += ["-p", str(args.port)]
    remote = (
        "cd -- "
        + shlex.quote(args.repo)
        + " && exec "
        + shlex.quote(args.python)
        + " -u ssh_viewer.py --serve"
    )
    return [*cmd, args.host, remote]


def show(proc):
    import mujoco.viewer

    m = native_model(tuning=True)
    d = mj.MjData(m)
    panel = Panel(d)
    rx = Playback()
    events = SimpleQueue()
    src = proc.stdout.fileno()
    dst = proc.stdin.fileno()

    def receive(timeout):
        if select.select([src], [], [], timeout)[0]:
            chunk = os.read(src, 65536)
            if not chunk:
                raise SystemExit(
                    "Remote simulation ended. Check SSH and the remote environment."
                )
            rx.feed(chunk, time.monotonic())

    print("Waiting for remote Go2 ...", flush=True)
    while not rx.frames:
        receive(0.5)
    rx.display(m, d, time.monotonic())
    print(
        "Connected. Arrows: move   , / .: turn   Space: stop   Enter: pause   Backspace: reset",
        flush=True,
    )
    with mujoco.viewer.launch_passive(
        m, d, key_callback=events.put, show_right_ui=True, show_left_ui=False
    ) as view:
        with view.lock():
            view.cam.azimuth = 118
            view.cam.elevation = -21
            view.cam.distance = 1.55
            view.cam.lookat[:] = [*d.qpos[:2], 0.21]
            view.opt.geomgroup[3] = 0
            label = view.user_scn.geoms[0]
            mj.mjv_initGeom(
                label,
                mj.mjtGeom.mjGEOM_LABEL,
                np.zeros(3),
                np.zeros(3),
                np.eye(3).ravel(),
                np.ones(4, dtype=np.float32),
            )
            view.user_scn.ngeom = 1
        heartbeat = 0.0
        tune = None
        while view.is_running():
            start = time.monotonic()
            receive(0)
            now = time.monotonic()
            if now - rx.last_rx > 5:
                raise SystemExit("No simulation updates for five seconds. Closing SSH.")
            codes = bytearray()
            while not events.empty():
                key = events.get()
                if key in KEYS and key and now - rx.last_rx <= 0.6:
                    codes.append(KEYS.index(key))
                    if key in (glfw.KEY_HOME, glfw.KEY_BACKSPACE):
                        d.ctrl[:COUNT] = DEFAULTS
                        panel.desired = DEFAULTS
                        tune = None
            if tune is not None and now - rx.last_rx <= 0.6:
                codes.append(TUNE)
                codes.extend(PARAMS.pack(*tune))
                tune = None
            if codes or now >= heartbeat:
                # Stop if packets from the server stall, even if upstream still works.
                if now - rx.last_rx > 0.6:
                    codes.append(KEYS.index(glfw.KEY_SPACE))
                os.write(dst, codes or b"\x00")
                heartbeat = now + 0.1
            text = rx.display(m, d, now)
            with view.lock():
                view.cam.lookat[:2] = d.qpos[:2]
                label.pos[:] = d.qpos[:3] + [0, 0, 0.24]
                label.label = panel.status(text, rx.active)
            view.sync()
            values = panel.read()
            if values is not None:
                tune = values
            time.sleep(max(0, 1 / 60 - (time.monotonic() - start)))


def client(cmd):
    with subprocess.Popen(
        cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0
    ) as proc:
        try:
            show(proc)
        finally:
            with suppress(BrokenPipeError):
                proc.stdin.close()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.terminate()
                try:
                    proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    proc.kill()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("host", nargs="?", help="SSH user@host or alias")
    parser.add_argument("-i", "--identity", help="SSH identity file")
    parser.add_argument("-p", "--port", type=int)
    parser.add_argument("--repo", help="Project directory on server")
    parser.add_argument("--python", default="python3", help="Server Python interpreter")
    parser.add_argument("--serve", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    try:
        if args.serve:
            serve()
        elif args.host and args.repo:
            client(ssh_command(args))
        else:
            parser.error("Specify host and --repo")
    except (BrokenPipeError, KeyboardInterrupt):
        pass
