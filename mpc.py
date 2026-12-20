"""Condensed, linear time-varying single-rigid-body MPC in world axes."""

import numpy as np
import osqp
from scipy import sparse

from tuning import DEFAULTS

PERIOD = 0.04
N = DEFAULTS.horizon


def skew(v):
    x, y, z = v
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])


class ForceMPC:
    """Optimize all 4 x 3 ground reaction forces for each of N intervals."""

    def __init__(self, mass, settings=DEFAULTS):
        self.mass = mass
        self.qp = None
        N = self.n = settings.horizon
        mu = self.mu = settings.mu
        face = [[0, 0, 1], [1, 0, -mu], [-1, 0, -mu], [0, 1, -mu], [0, -1, -mu]]
        self.A = sparse.kron(sparse.eye(4 * N), face, format="csc")
        self.lb = np.tile([0, -np.inf, -np.inf, -np.inf, -np.inf], N * 4)
        self.weights = np.tile(
            [
                settings.xy,
                settings.xy,
                1400,
                settings.tilt,
                settings.tilt,
                125,
                35,
                35,
                70,
                5,
                5,
                4,
            ],
            N,
        )
        self.weights[-12:] *= 3.0
        self.rows, self.cols = np.tril_indices(N * 12)
        self.last_ms = 0.0
        self.iterations = 0

    def plan(self, x, target, contacts, arms, inertia, dt=PERIOD):
        # x = [p, small attitude errors, v, omega]. Affine acceleration B*f + g.
        # Eliminate states by rolling out the discrete double integrator.
        N = self.n
        S = np.zeros((N, 12, N, 12))
        drift = np.empty((N, 12))
        invI = np.linalg.inv(inertia)
        for k in range(N):
            B = np.vstack(
                [
                    np.tile(np.eye(3) / self.mass, (1, 4)),
                    invI @ np.hstack([skew(r) for r in arms[k]]),
                ]
            )
            S[k:, 6:, k, :] = dt * B
            S[k:, :6, k, :] = (np.arange(N - k) + 0.5)[:, None, None] * (dt * dt) * B
            t = dt * (k + 1)
            drift[k] = x
            drift[k, :6] += t * x[6:]
            drift[k, 2] -= 0.5 * 9.81 * t * t
            drift[k, 8] -= 9.81 * t
        S = S.reshape(N * 12, N * 12)
        ref = np.zeros((N, 4, 3))
        ref[:, :, 2] = contacts * (self.mass * 9.81 / contacts.sum(axis=1))[:, None]
        reg = 0.00055
        STQ = S.T * self.weights
        H = STQ @ S
        H.flat[:: 12 * N + 1] += reg
        linear = STQ @ (drift - target).ravel() - reg * ref.ravel()
        ub = np.zeros(N * 20)
        ub[::5] = 155.0 * contacts.ravel()
        # Preserve the full upper pattern, even when a coefficient crosses zero.
        p = H[self.cols, self.rows]
        if self.qp is None:
            self.qp = osqp.OSQP()
            P = sparse.csc_matrix((p, (self.cols, self.rows)), shape=H.shape)
            self.qp.setup(
                P=P,
                q=linear,
                A=self.A,
                l=self.lb,
                u=ub,
                verbose=False,
                eps_abs=1e-4,
                eps_rel=1e-4,
                check_termination=10,
                max_iter=800,
            )
        else:
            self.qp.update(Px=p, q=linear, u=ub)
        sol = self.qp.solve(raise_error=False)
        self.last_ms = sol.info.run_time * 1e3
        self.iterations = sol.info.iter
        if sol.info.status_val not in (1, 2) or not np.isfinite(sol.x).all():
            raise RuntimeError("MPC: " + sol.info.status)
        f = sol.x[:12].reshape(4, 3).copy()
        f[~contacts[0]] = 0.0
        return f, (S @ sol.x).reshape(N, 12) + drift
