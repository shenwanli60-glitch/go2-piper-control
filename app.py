"""Local-only interactive Go2 simulation. One operator tab, no hardware IO."""

import os

for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[key] = "1"

import argparse
import asyncio
import base64
import json
import webbrowser
from pathlib import Path
from time import perf_counter

import mujoco as mj
import numpy as np
from aiohttp import WSMsgType, web

from robot import Robot, rz

ROOT = Path(__file__).resolve().parent
TIMEOUT = 0.35


class Console:
    def __init__(self):
        self.robot = Robot()
        self.paused = False
        self.conn = None
        self.last = -10.0
        self.hosts = set()
        self.asset = base64.b64decode((ROOT / "model/visual.b64").read_bytes())
        self.generation = 0
        self.rt = 1.0

    def input(self, msg):
        b = self.robot
        if msg.get("action") == "reset":
            b.reset()
            self.generation += 1
            self.paused = False
        elif msg.get("action") == "pause":
            self.paused = not self.paused
            b.cmd[:3] = 0.0
        elif msg.get("action") == "drive" and not self.paused and not b.bad:
            data = np.asarray(msg["cmd"], dtype=float)
            if data.shape != (4,) or not np.isfinite(data).all():
                raise ValueError("Invalid command")
            b.cmd[:] = np.clip(
                data, [-0.45, -0.28, -1.0, 0.285], [0.45, 0.28, 1.0, 0.35]
            )
            self.last = perf_counter()

    async def socket(self, req):
        if (
            req.host not in self.hosts
            or req.headers.get("Origin") != "http://" + req.host
        ):
            raise web.HTTPForbidden()
        ws = web.WebSocketResponse(max_msg_size=2048, heartbeat=10)
        await ws.prepare(req)
        if self.conn is not None:
            await ws.close(code=4001, message=b"One control tab at a time")
            return ws
        self.conn = ws
        try:
            async for event in ws:
                if event.type == WSMsgType.TEXT:
                    try:
                        self.input(event.json())
                    except (
                        ValueError,
                        TypeError,
                        KeyError,
                        AttributeError,
                        OverflowError,
                    ):
                        await ws.close(code=4002, message=b"Malformed control")
        finally:
            self.conn = None
            self.robot.cmd[:3] = 0.0
            self.last = perf_counter()
        return ws

    def snapshot(self):
        b = self.robot
        d = b.d
        R, rpy = b.pose()
        vel = rz(-rpy[2]) @ d.qvel[:3]
        forces = np.zeros(4)
        wrench = np.zeros(6)
        for i, c in enumerate(d.contact):
            if c.dist > 0:
                continue
            for leg, gid in enumerate(b.feet):
                if gid in c.geom:
                    mj.mj_contactForce(b.m, d, i, wrench)
                    forces[leg] += max(0.0, wrench[0])
        return {
            "t": round(d.time, 4),
            "epoch": self.generation,
            "body": np.column_stack([d.xpos[1:], d.xmat[1:]]).round(6).tolist(),
            "feet": d.geom_xpos[b.feet].round(5).tolist(),
            "f": forces.round(2).tolist(),
            "planned": b.forces[:, 2].round(2).tolist(),
            "pose": rpy.round(5).tolist(),
            "vel": [*vel[:2], (R @ d.qvel[3:6])[2]],
            "tau": d.ctrl.round(3).tolist(),
            "mpc": round(b.mpc.last_ms, 3),
            "pred": b.pred[:, :2].round(5).tolist(),
            "rate": round(self.rt, 2),
            "paused": self.paused,
            "bad": b.bad,
            "walking": b.phase >= 0,
            "height": b.cmd[3],
            "sat": b.sat,
        }

    async def simulate(self):
        b = self.robot
        dt = b.m.opt.timestep
        last = sent = base = perf_counter()
        budget = clock = 0.0
        while True:
            now = perf_counter()
            if now - self.last > TIMEOUT:
                b.cmd[:3] = 0.0
            if not self.paused and not b.bad and (self.conn or now - self.last < 1.5):
                budget = min(0.03, budget + now - last)
                steps = int(budget / dt)
                budget -= steps * dt
                for _ in range(steps):
                    try:
                        b.step()
                    except (RuntimeError, np.linalg.LinAlgError) as e:
                        b.bad = "控制器已暂停 · " + str(e)
                        break
                    clock += dt
            last = now
            if now - base > 0.5:
                self.rt = clock / (now - base)
                clock = 0.0
                base = now
            ws = self.conn
            if ws and not ws.closed and now - sent >= 1 / 50:
                sent = now
                try:
                    await ws.send_str(
                        json.dumps(
                            self.snapshot(), separators=(",", ":"), allow_nan=False
                        )
                    )
                except (ConnectionError, RuntimeError):
                    await ws.close()
            await asyncio.sleep(0.001 if ws or now - self.last < 1.5 else 0.04)

    async def asset_handler(self, req):
        if req.host not in self.hosts:
            raise web.HTTPForbidden()
        if req.path == "/model":
            return web.Response(
                body=self.asset,
                content_type="application/json",
                headers={"Content-Encoding": "gzip"},
            )
        if req.path not in ["/", "/app.js", "/view.js", "/style.css"]:
            raise web.HTTPNotFound()
        return web.FileResponse(
            ROOT / "ui" / (req.path.strip("/") or "index.html"),
            headers={"Cache-Control": "no-store", "X-Frame-Options": "DENY"},
        )


async def run(args):
    app = web.Application()
    console = Console()
    app.router.add_get("/ws", console.socket)
    app.router.add_get("/{name:.*}", console.asset_handler)
    runner = web.AppRunner(app)
    await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", args.port).start()
    console.hosts = {f"{h}:{args.port}" for h in ("127.0.0.1", "localhost")}
    url = f"http://127.0.0.1:{args.port}/"
    print("Go2 MPC   " + url + "   Ctrl+C to stop", flush=True)
    if not args.no_browser:
        asyncio.create_task(asyncio.to_thread(webbrowser.open, url))
    try:
        await console.simulate()
    finally:
        await runner.cleanup()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--no-browser", action="store_true")
    try:
        asyncio.run(run(parser.parse_args()))
    except KeyboardInterrupt:
        pass
