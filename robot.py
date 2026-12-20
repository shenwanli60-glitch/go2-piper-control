"""Go2, torque control only. This module has no hardware interface."""

from math import asin, atan2, cos, pi, sin
from pathlib import Path

import mujoco as mj
import numpy as np

from mpc import PERIOD, ForceMPC, N
from tuning import COUNT, DEFAULTS, Settings

LEGS = ("FL", "FR", "RL", "RR")
NOMINAL = np.array([[0.203, 0.15], [0.203, -0.15], [-0.183, 0.15], [-0.183, -0.15]])
OFFSETS = np.array([0, 6, 6, 0])
SWING = 5
CYCLE = 12
H0 = 0.32


def rz(a):
    return np.array([[cos(a), -sin(a), 0], [sin(a), cos(a), 0], [0, 0, 1]])


def wrap(a):
    return (a + pi) % (2 * pi) - pi


def swing(start, end, u, T=PERIOD * SWING, lift=DEFAULTS.lift):
    # Quintic horizontal interpolation and independent smooth vertical arch.
    p = start + (end - start) * (10 * u**3 - 15 * u**4 + 6 * u**5)
    v = (end - start) * (30 * u**2 - 60 * u**3 + 30 * u**4) / T
    a = (end - start) * (60 * u - 180 * u**2 + 120 * u**3) / T**2
    p[2] += lift * 16 * u * u * (1 - u) ** 2
    v[2] += lift * 32 * u * (1 - u) * (1 - 2 * u) / T
    a[2] += lift * 32 * (1 - 6 * u + 6 * u * u) / T**2
    return p, v, a


class Robot:
    def __init__(self, model=None):
        self.m = m = (
            model
            if model is not None
            else mj.MjModel.from_xml_path(str(Path(__file__).parent / "model/go2.xml"))
        )
        self.d = mj.MjData(m)
        self.feet = np.array([m.geom(s).id for s in LEGS])
        self.bodies = m.geom_bodyid[self.feet]
        self.J = np.empty((12, 18))
        self.Jd = np.empty_like(self.J)
        self.M = np.empty((18, 18))
        self.panel = m.nu == 12 + COUNT
        if not self.panel and m.nu != 12:
            raise ValueError("Expected twelve Go2 motors")

        self.reset()
        # The dense inertia API changed across MuJoCo releases.
        try:
            mj.mj_fullM(m, self.d, self.M)
            self._full_m_uses_data = True
        except TypeError:
            mj.mj_fullM(m, self.M, self.d.qM)
            self._full_m_uses_data = False

    def reset(self):
        m, d = self.m, self.d
        mj.mj_resetData(m, d)
        self.requested = self.active = DEFAULTS
        self.set_tuning(DEFAULTS)
        self._clock()
        self.next_plan = self.stage_start = 0
        self.mpc = ForceMPC(m.body_mass.sum())
        d.qpos[:7] = [0, 0, H0, 1, 0, 0, 0]
        angle = np.arccos((H0 - 0.022) / 0.426)
        d.qpos[7:] = np.tile([0, angle, -2 * angle], 4)
        mj.mj_forward(m, d)
        self.cmd = np.array([0.0, 0.0, 0.0, H0])
        self.filtered = self.cmd.copy()
        self.xy = np.zeros(2)
        self.yaw = 0.0
        self.iter = 0
        self.phase = -1
        self.start = d.geom_xpos[self.feet].copy()
        self.end = self.start.copy()
        self.stance = np.ones(4, bool)
        self.forces = np.zeros((4, 3))
        self.pred = np.zeros((N, 12))
        self.bad = ""
        self.sat = 0

    def set_tuning(self, settings):
        self.requested = Settings.parse(settings)
        if self.panel:
            self.d.ctrl[:COUNT] = self.requested

    def _clock(self):
        # Distribute integer 2 ms ticks over six stages per half-cycle.
        half = round(self.active.cycle / (2 * self.m.opt.timestep))
        self.edges = np.rint(np.linspace(0, half, 7)).astype(int)
        self.period = self.active.cycle / CYCLE
        self.flight = self.edges[SWING] * self.m.opt.timestep

    def _apply_tuning(self):
        old = self.active
        updated = self.requested
        if updated == old:
            return
        # Don't change the vertical target or flight time midway through a swing.
        if self.phase >= 0 and self.phase % 6 != SWING:
            updated = updated._replace(cycle=old.cycle, lift=old.lift)
        if updated[:4] != old[:4]:
            self.mpc = ForceMPC(self.m.body_mass.sum(), updated)
        self.active = updated
        if updated.cycle != old.cycle:
            self._clock()

    def pose(self):
        R = self.d.xmat[1].reshape(3, 3)
        return R, np.array(
            [
                atan2(R[2, 1], R[2, 2]),
                asin(np.clip(-R[2, 0], -1.0, 1.0)),
                atan2(R[1, 0], R[0, 0]),
            ]
        )

    def plan(self):
        d = self.d
        R, rpy = self.pose()
        delta = np.array([0.045, 0.035, 0.105, 0.004]) * (self.period / PERIOD)
        self.filtered += np.clip(self.cmd - self.filtered, -delta, delta)
        u, v, w, height = self.filtered
        moving = np.linalg.norm([u, v, 0.18 * w]) > 0.003
        if self.phase >= 0:
            self.phase = (self.phase + 1) % CYCLE
            if not moving and self.phase in (5, 11):
                self.phase = -1
        elif moving:
            self.phase = 11
        self._apply_tuning()
        N = self.active.horizon
        period = self.period
        slot = max(self.phase, 0) % 6
        self.stage_start = self.iter
        self.next_plan = self.iter + int(self.edges[slot + 1] - self.edges[slot])
        cur = rpy[2]
        yawR = rz(cur)
        vel = yawR[:2, :2] @ [u, v]
        self.xy = d.qpos[:2] + np.clip(self.xy - d.qpos[:2], -0.065, 0.065)
        self.yaw = cur + np.clip(wrap(self.yaw - cur), -0.19, 0.19)
        future = np.arange(N)
        contacts = ((self.phase + future[:, None] + OFFSETS) % CYCLE) >= SWING
        if self.phase < 0:
            contacts[:] = True
        elif not moving:
            contacts[:] = True
            contacts[: max(0, SWING - self.phase % 6)] = self.stance
        self.stance = contacts[0]
        self.leg_phase = (self.phase + OFFSETS) % CYCLE
        feet = d.geom_xpos[self.feet]
        for j in range(4):
            if not self.stance[j] and self.leg_phase[j] == 0:
                self.start[j] = feet[j]
                self.end[j] = self.landing(j, self.flight, cur, w, vel)
        yaw0 = rz(cur)
        x = np.r_[d.qpos[:3], yaw0 @ [*rpy[:2], 0], d.qvel[:3], R @ d.qvel[3:6]]
        target = np.zeros((N, 12))
        arms = np.empty((N, 4, 3))
        fp = feet.copy()
        for k in range(N):
            t = (k + 1) * period
            target[k, :3] = [*(self.xy + t * vel), height]
            target[k, 5] = self.yaw - cur + w * t
            target[k, 6:8] = vel
            target[k, 11] = w
            if k:
                for j in np.where(contacts[k] & ~contacts[k - 1])[0]:
                    fp[j] = (
                        self.end[j]
                        if k <= SWING and not self.stance[j]
                        else self.landing(j, k * period, cur, w, vel)
                    )
            arms[k] = fp - d.subtree_com[1] - np.r_[vel * k * period, 0]
        inertia = yawR @ np.diag([0.088, 0.34, 0.49]) @ yawR.T
        self.forces, self.pred = self.mpc.plan(
            x, target, contacts, arms, inertia, period
        )
        self.xy += period * vel
        self.yaw += period * w

    def landing(self, j, flight, yaw, w, vel):
        dt = flight + 0.5 * self.period * (CYCLE - SWING)
        offset = rz(yaw + w * dt)[:2, :2] @ NOMINAL[j]
        xy = self.d.qpos[:2] + offset + dt * vel + 0.055 * (self.d.qvel[:2] - vel)
        return np.r_[xy, 0.0215]

    def wbc(self):
        m, d = self.m, self.d
        jac, jd = self.J, self.Jd
        task = np.empty((4, 3))
        for j, b in enumerate(self.bodies):
            p = d.geom_xpos[self.feet[j]]
            ix = slice(3 * j, 3 * j + 3)
            mj.mj_jac(m, d, jac[ix], None, p, b)
            mj.mj_jacDot(m, d, jd[ix], None, p, b)
            vs = jac[ix] @ d.qvel
            if self.stance[j]:
                task[j] = -40 * vs
            else:
                s = (
                    self.edges[self.leg_phase[j]] + self.iter - self.stage_start
                ) / self.edges[SWING]
                target, tv, ta = swing(
                    self.start[j], self.end[j], s, self.flight, self.active.lift
                )
                task[j] = (
                    ta + self.active.kp * (target - p) + self.active.kd * (tv - vs)
                )
        # Floating-base dynamics and all 12 foot acceleration tasks determine qdd.
        if self._full_m_uses_data:
            mj.mj_fullM(m, d, self.M)
        else:
            mj.mj_fullM(m, self.M, d.qM)
        load = d.qfrc_bias - d.qfrc_passive - jac.T @ self.forces.ravel()
        A = np.vstack([self.M[:6], jac])
        rhs = np.concatenate([-load[:6], task.ravel() - jd @ d.qvel])
        acc = np.linalg.solve(A, rhs)
        effort = self.M[6:] @ acc + load[6:]
        limits = m.actuator_ctrlrange[-12:]
        d.ctrl[-12:] = np.clip(effort, limits[:, 0], limits[:, 1])
        self.sat += int(np.max(np.abs(effort - d.ctrl[-12:])) > 1e-6)

    def step(self):
        if self.bad:
            return
        m, d = self.m, self.d
        mj.mj_step1(m, d)
        if self.iter >= self.next_plan:
            self.plan()
        self.wbc()
        mj.mj_step2(m, d)
        self.iter += 1
        if d.qpos[2] < 0.18 or d.xmat[1, 8] < 0.72 or not np.isfinite(d.qpos).all():
            self.bad = "姿态越界，请复位"
