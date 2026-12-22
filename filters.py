"""Linear, extended and unscented Gaussian filters with wrapped residuals."""

from collections.abc import Callable

import numpy as np
from numpy import ndarray as Array
from scipy.linalg import cho_solve


def wrap(x: float | Array) -> float | Array:
    return np.arctan2(np.sin(x), np.cos(x))


def stable(P: Array) -> Array:
    """Remove roundoff skew and repair a failed positive pivot."""
    P = (P + P.T) * 0.5
    try:
        np.linalg.cholesky(P)
    except np.linalg.LinAlgError:
        P += np.eye(len(P)) * (1e-12 - min(0, np.linalg.eigvalsh(P)[0]))
    return P


def solve(P: Array, b: Array) -> Array:
    return cho_solve((np.linalg.cholesky(P), True), b, check_finite=False)


def diff(x: Array, y: Array, angle: int = -1) -> Array:
    d = x - y
    if angle >= 0:
        d[..., angle] = wrap(d[..., angle])
    return d


def transform(x: Array, P: Array, fn: Callable, angle: int) -> tuple:
    """Scaled unscented transform with α=1, β=2, κ=1, local angular mean."""
    n = len(x)
    offsets = np.linalg.cholesky(P).T * np.sqrt(n + 1)
    X = np.vstack((x, x + np.stack((-offsets, offsets), 1).reshape(-1, n)))
    Y = fn(X)
    w = np.full(len(X), 0.5 / (n + 1))
    w[0] *= 2
    mean = Y[0] + w @ diff(Y, Y[0], angle)
    if angle >= 0:
        mean[angle] = wrap(mean[angle])
    w[0] += 2
    D = w[:, None] * diff(Y, mean, angle)
    return mean, diff(Y, mean, angle).T @ D, diff(X, x, 2).T @ D, X


def motion(X: Array, dt: float, a: float) -> Array:
    """Midpoint propagation for one state or a batch of sigma points."""
    Y = X.copy()
    h = X[..., 2] + X[..., 4] * dt / 2
    length = (X[..., 3] + a * dt / 2) * dt
    Y[..., 0] += length * np.cos(h)
    Y[..., 1] += length * np.sin(h)
    Y[..., 2] = wrap(X[..., 2] + X[..., 4] * dt)
    Y[..., 3] += a * dt
    return Y


def jacobian(x: Array, dt: float, a: float) -> tuple:
    h = x[2] + x[4] * dt / 2
    length = (x[3] + a * dt / 2) * dt
    direction = np.array([np.cos(h), np.sin(h)])
    F = np.eye(6)
    F[:2, 2] = length * np.array([-direction[1], direction[0]])
    F[:2, 3] = dt * direction
    F[:2, 4] = F[:2, 2] * dt / 2
    F[2, 4] = dt
    B = np.zeros((6, 1))
    B[:2, 0] = direction * dt * dt / 2
    B[3] = dt
    return F, B


def observe(x: Array, m: dict, base: float) -> tuple:
    """Return derivative and vectorized sensor model."""
    H = np.zeros((2, len(x)))
    match m["type"]:
        case "GPS":
            H[0, 0] = H[1, 1] = 1
        case "Wheels":
            H[:, 3] = 1
            H[:, 4] = [-base / 2, base / 2]
        case "IMU":
            H = H[:1]
            H[0, 4:] = 1
        case "Beacon":
            dx, dy = m["at"] - x[:2]
            q = max(1e-10, dx * dx + dy * dy)
            H[0, :2] = np.array([-dx, -dy]) / np.sqrt(q)
            H[1, :3] = [dy / q, -dx / q, -1]

            def beacon(X: Array) -> Array:
                u = m["at"][0] - X[..., 0]
                v = m["at"][1] - X[..., 1]
                return np.stack(
                    (
                        np.sqrt(np.maximum(1e-10, u * u + v * v)),
                        wrap(np.arctan2(v, u) - X[..., 2]),
                    ),
                    axis=-1,
                )

            return H, beacon
    return H, lambda X: X @ H.T


class Filter:
    def __init__(self, kind: str, o: dict):
        self.kind = kind
        self.linear = kind == "KF"
        self.uk = kind == "UKF"
        self.x = np.zeros(4 if self.linear else 6)
        self.x[0] = o["initial"]
        self.P = (
            np.diag([1.0, 1, 1, 1] if self.linear else [1, 1, 0.05, 1, 0.5, 0.01])
            * o["p"]
        )
        self.ms = self.nis = self.count = self.rejected = 0
        self.phase = "Initial"

    def predict(self, dt: float, a: float, o: dict) -> None:
        """Push moments through the motion model and add process uncertainty."""
        if self.linear:
            self.F = np.eye(4)
            self.F[0, 2] = self.F[1, 3] = dt
            self.B = np.vstack((np.eye(2) * dt**2 / 2, np.eye(2) * dt))
            self.u = np.zeros(2)
            predicted = self.F @ self.x + self.B @ self.u
        else:
            self.F, self.B = jacobian(self.x, dt, a)
            self.u = [a]
            predicted = motion(self.x, dt, a)
        self.Q = (
            np.diag(
                [0.002, 0.002, 0.65, 0.65]
                if self.linear
                else [0.0005, 0.0005, 0.001, 0.04, 0.32, 0.00002]
            )
            * dt
            * o["q"]
        )
        if self.uk:
            predicted, cov, _, self.points = transform(
                self.x, self.P, lambda X: motion(X, dt, a), 2
            )
        else:
            cov = self.F @ self.P @ self.F.T
        self.pred = self.x = predicted
        self.prior = self.P = stable(cov + self.Q)
        self.phase = "Predict"
        self.update = None

    def correct(self, m: dict, o: dict) -> None:
        """Solve S Kᵀ=Cᵀ, gate GPS by NIS, apply Joseph or unscented covariance."""
        if self.linear and m["type"] != "GPS":
            return
        H, fn = observe(self.x, m, o["base"])
        angle = 1 if m["type"] == "Beacon" else -1
        R = np.diag(np.square(m["sd"])) * o["r"]
        # Affine observations have exact Gaussian moments, even for the UKF.
        if self.uk and angle >= 0:
            z, cov, C, _ = transform(self.x, self.P, fn, angle)
        else:
            z = fn(self.x)
            C = self.P @ H.T
            cov = H @ C
        S = stable(cov + R)
        y = diff(np.asarray(m["z"]), z, angle)
        solved = solve(S, np.column_stack((C.T, y)))
        K = solved[:, :-1].T
        nis = y @ solved[:, -1]
        reject = bool(o["gate"] and m["type"] == "GPS" and nis > o["threshold"])
        self.nis += nis
        self.count += 1
        self.lastUpdate = self.update = {
            "H": H,
            "R": R,
            "y": y,
            "S": S,
            "K": K,
            "nis": nis,
            "reject": reject,
            "z": m["z"],
            "before": self.P,
        }
        self.phase = m["type"] + (" rejected" if reject else " update")
        if reject:
            self.rejected += 1
            return
        self.x = self.x + K @ y
        if not self.linear:
            self.x[2] = wrap(self.x[2])
        A = np.eye(len(self.x)) - K @ H
        self.P = stable(
            self.P - K @ S @ K.T if self.uk else A @ self.P @ A.T + K @ R @ K.T
        )

    def snapshot(self, truth: Array) -> dict:
        """Solve the 2x2 characteristic polynomial for the position ellipse."""
        a, b = self.P[0, :2]
        d = self.P[1, 1]
        gap = np.hypot(a - d, 2 * b)
        angle = 0.5 * np.arctan2(2 * b, a - d)
        c, s = np.cos(angle), np.sin(angle)
        w = np.maximum(0, np.array([a + d - gap, a + d + gap]) / 2)
        V = np.array([[-s, c], [c, s]])
        sd = np.sqrt(self.P.diagonal())
        return dict(
            **vars(self),
            correlation=self.P / np.outer(sd, sd),
            error=np.linalg.norm(self.x[:2] - truth[:2]),
            speed=np.linalg.norm(self.x[2:]) if self.linear else self.x[3],
            spread=np.sqrt(sum(w)),
            ellipse={
                "values": w[::-1],
                "vectors": V.T[::-1],
                "angle": angle,
                "radii": np.sqrt(5.991 * w[::-1]),
            },
        )
