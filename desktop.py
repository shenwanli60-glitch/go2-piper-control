"""Native MuJoCo rendering and GLFW controls for the Go2 simulation."""

import os

for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[key] = "1"

import argparse
import base64
import gzip
import json
import struct
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import glfw
import mujoco as mj
import numpy as np

MODEL = Path(__file__).resolve().parent / "model"
COLORS = {
    "black": ".08 .10 .13 1",
    "gray": ".77 .81 .85 1",
    "metal": ".26 .31 .36 1",
    "white": ".95 .97 1 1",
}


def native_model(*, tuning=False):
    """Compile the existing compact display meshes as non-contact MJCF geoms."""
    root = ET.parse(MODEL / "go2.xml").getroot()
    if tuning:
        from tuning import add_controls
        add_controls(root)
    assets = ET.SubElement(root, "asset")
    packed = json.loads(
        gzip.decompress(base64.b64decode((MODEL / "visual.b64").read_bytes()))
    )
    files = {}
    for name, arrays in packed["meshes"].items():
        v, n, f = map(base64.b64decode, arrays)
        xyz = np.frombuffer(v, "<i2").astype("<f4") / 60000.0
        normals = np.frombuffer(n, "i1").astype("<f4") / 127.0
        faces = np.frombuffer(f, "<u2").astype("<i4")
        # MuJoCo MSH header: vertex, normal, UV and triangle counts.
        header = struct.pack(
            "<4i", xyz.size // 3, normals.size // 3, 0, faces.size // 3
        )
        files[name + ".msh"] = (
            header + xyz.tobytes() + normals.tobytes() + faces.tobytes()
        )
        ET.SubElement(assets, "mesh", name=name, file=name + ".msh")
    for link, name, color, pos, quat in packed["parts"]:
        body = root.find(f".//body[@name='{link}']")
        ET.SubElement(
            body,
            "geom",
            type="mesh",
            mesh=name,
            rgba=COLORS[color],
            pos=" ".join(map(str, pos)),
            quat=" ".join(map(str, quat)),
            contype="0",
            conaffinity="0",
            mass="0",
            group="2",
        )
    ET.SubElement(
        assets,
        "texture",
        name="tiles",
        type="2d",
        builtin="checker",
        rgb1=".37 .46 .54",
        rgb2=".42 .51 .59",
        width="256",
        height="256",
    )
    ET.SubElement(
        assets,
        "material",
        name="ground",
        texture="tiles",
        texuniform="true",
        texrepeat="2 2",
        specular=".06",
    )
    root.find(".//geom[@name='floor']").set("material", "ground")
    ET.SubElement(
        root.find("worldbody"),
        "light",
        pos="0 -2 4",
        dir="0 .4 -1",
        diffuse=".55 .55 .55",
    )
    return mj.MjModel.from_xml_string(
        ET.tostring(root, encoding="unicode"), assets=files
    )


class Controls:
    def __init__(self, robot):
        self.robot = robot
        self.keys = set()
        self.paused = False
        self.speed = 0.32
        self.turn = 0.65
        self.hud = True
        self.camera = mj.MjvCamera()
        self.camera.distance = 1.55
        self.camera.azimuth = 118
        self.camera.elevation = -20
        self.cursor = None

    def stop(self):
        self.keys.clear()
        self.robot.cmd[:3] = 0

    def key(self, window, key, scan, action, mods):
        b = self.robot
        if action == glfw.RELEASE:
            self.keys.discard(key)
        elif action == glfw.PRESS:
            if key == glfw.KEY_ESCAPE:
                glfw.set_window_should_close(window, True)
            elif key == glfw.KEY_SPACE:
                self.stop()
            elif key == glfw.KEY_R:
                self.stop()
                b.reset()
                self.paused = False
            elif key == glfw.KEY_P:
                self.stop()
                self.paused = not self.paused
            elif key == glfw.KEY_H:
                self.hud = not self.hud
            elif not self.paused and not b.bad:
                self.keys.add(key)

    def command(self, dt):
        if self.paused or self.robot.bad:
            self.stop()
            return

        def axis(positive, negative):
            return int(positive in self.keys) - int(negative in self.keys)

        self.speed = np.clip(
            self.speed + dt * 0.25 * axis(glfw.KEY_RIGHT, glfw.KEY_LEFT), 0.05, 0.45
        )
        cmd = self.robot.cmd
        cmd[3] = np.clip(
            cmd[3] + dt * 0.055 * axis(glfw.KEY_UP, glfw.KEY_DOWN), 0.285, 0.35
        )
        f = axis(glfw.KEY_W, glfw.KEY_S)
        l = axis(glfw.KEY_A, glfw.KEY_D)
        gain = self.speed / max(1, np.hypot(f, l))
        cmd[:3] = (
            gain * f,
            np.clip(gain * l, -0.28, 0.28),
            self.turn * axis(glfw.KEY_Q, glfw.KEY_E),
        )

    def mouse(self, window, x, y):
        c = self.camera
        if self.cursor and glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_LEFT):
            c.azimuth -= 0.3 * (x - self.cursor[0])
            c.elevation = np.clip(c.elevation - 0.25 * (y - self.cursor[1]), -89, -3)
        self.cursor = (x, y)

    def wheel(self, window, dx, dy):
        c = self.camera
        c.distance = np.clip(c.distance * np.exp(-0.11 * dy), 0.75, 8)


def run():
    from robot import Robot, rz

    if not glfw.init():
        raise SystemExit(
            "GLFW cannot open a display. Run from an Ubuntu desktop terminal."
        )
    ctx = window = None
    try:
        window = glfw.create_window(1200, 760, "Go2 | MuJoCo MPC + WBC", None, None)
        if not window:
            raise SystemExit(
                "Unable to create an OpenGL window. Check your display driver."
            )
        glfw.make_context_current(window)
        glfw.swap_interval(1)
        b = Robot(native_model())
        m, d = b.m, b.d
        ctl = Controls(b)
        glfw.set_key_callback(window, ctl.key)
        glfw.set_window_focus_callback(
            window, lambda w, focused: None if focused else ctl.stop()
        )
        glfw.set_scroll_callback(window, ctl.wheel)
        glfw.set_cursor_pos_callback(window, ctl.mouse)
        opts = mj.MjvOption()
        opts.geomgroup[3] = 0
        scene = mj.MjvScene(m, maxgeom=500)
        ctx = mj.MjrContext(m, mj.mjtFontScale.mjFONTSCALE_150)
        last = time.perf_counter()
        budget = 0.0
        dt = m.opt.timestep
        print(
            f"MuJoCo {mj.__version__} | WASD move, QE turn, Space stop, P pause, R reset, Esc exit",
            flush=True,
        )
        while not glfw.window_should_close(window):
            glfw.poll_events()
            now = time.perf_counter()
            elapsed = min(now - last, 0.05)
            last = now
            ctl.command(elapsed)
            if not ctl.paused and not b.bad:
                budget += elapsed
                while budget >= dt and not b.bad:
                    try:
                        b.step()
                    except (RuntimeError, np.linalg.LinAlgError) as e:
                        print(e, flush=True)
                        b.bad = str(e)
                    budget -= dt
            else:
                budget = 0
            width, height = glfw.get_framebuffer_size(window)
            if width and height:
                ctl.camera.lookat[:] = [*d.qpos[:2], 0.21]
                viewport = mj.MjrRect(0, 0, width, height)
                mj.mjv_updateScene(
                    m, d, opts, None, ctl.camera, mj.mjtCatBit.mjCAT_ALL, scene
                )
                mj.mjr_render(viewport, scene, ctx)
                if ctl.hud or b.bad or ctl.paused:
                    mode = (
                        "FAULT - R to reset"
                        if b.bad
                        else "PAUSED"
                        if ctl.paused
                        else "TROT"
                        if b.phase >= 0
                        else "STAND"
                    )
                    vx, vy, _ = rz(-b.pose()[1][2]) @ d.qvel[:3]
                    info = (
                        f"Go2   /   {mode}     {d.time:.1f} s\n"
                        f"Vx {vx:+.2f}    Vy {vy:+.2f} m/s    Z {d.qpos[2]:.3f} m\n"
                        f"Target speed {ctl.speed:.2f} m/s    Height {b.cmd[3]:.3f} m"
                    )
                    hint = (
                        "WASD move   Q/E turn   Space stop   Up/Down height   Left/Right speed\n"
                        "P pause   R reset   H display   Esc exit   Drag rotate   Wheel zoom"
                    )
                    for pos, label in [
                        (mj.mjtGridPos.mjGRID_TOPLEFT, info),
                        (mj.mjtGridPos.mjGRID_BOTTOMLEFT, hint),
                    ]:
                        mj.mjr_overlay(
                            mj.mjtFont.mjFONT_NORMAL, pos, viewport, label, "", ctx
                        )
                glfw.swap_buffers(window)
            time.sleep(max(0, 1 / 60 - (time.perf_counter() - now)))
    finally:
        if ctx is not None:
            ctx.free()
        if window:
            glfw.destroy_window(window)
        glfw.terminate()


if __name__ == "__main__":
    from robot import Robot

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--check",
        action="store_true",
        help="Run a short closed-loop simulation without a display",
    )
    if parser.parse_args().check:
        b = Robot(native_model())
        for speed in [0, 0.3, 0]:
            b.cmd[0] = speed
            for _ in range(round(1 / b.m.opt.timestep)):
                b.step()
                if b.bad:
                    raise SystemExit(b.bad)
        if b.d.qpos[0] < 0.15 or b.phase != -1:
            raise SystemExit("Motion check failed")
        print(
            f"OK | MuJoCo {mj.__version__} | x={b.d.qpos[0]:.3f} m | z={b.d.qpos[2]:.3f} m | STAND"
        )
    else:
        run()
