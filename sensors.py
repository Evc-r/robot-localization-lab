"""Independent scheduled sensor streams with deterministic LCG noise."""

from math import atan2, cos, hypot, log, pi, sqrt

import numpy as np
from filters import wrap

TYPES = ["Wheels", "IMU", "GPS", "Beacon"]


class Random:
    def __init__(self, seed: int):
        self.state = int(seed)

    def __call__(self) -> float:
        self.state = (1664525 * self.state + 1013904223) % 2**32
        return self.state / 2**32

    def gaussian(self) -> float:
        return sqrt(-2 * log(1 - self())) * cos(2 * pi * self())


class Suite:
    def __init__(self, seed: int):
        self.random = [Random(seed + 317 * i) for i in range(4)]
        self.next = [0.0] * 4
        self.until = [0.0] * 4
        self.last_v = self.last_t = 0

    def sample(self, t: float, x: np.ndarray, o: dict, marks: list) -> list:
        """Sample only due sensors. Acceleration spans actual IMU intervals."""
        out = []
        px, py, h, v, w = x
        for i, name in enumerate(TYPES):
            if t + 1e-9 < self.next[i]:
                continue
            period = 1 / o[name + "Hz"]
            self.next[i] = max(t + 1e-10, (self.next[i] or t) + period)
            rand = self.random[i]
            g = rand.gaussian
            if not o[name] or self.until[i] > t or rand() < o["dropout"]:
                continue
            match name:
                case "Wheels":
                    half = w * o["base"] / 2
                    out.append(
                        {
                            "type": name,
                            "z": [
                                v - half + g() * o["enc"],
                                (v + half) * (1 + o["drift"]) + g() * o["enc"],
                            ],
                            "sd": [o["enc"]] * 2,
                        }
                    )
                case "IMU":
                    acc = (v - self.last_v) / max(0.001, t - self.last_t) + g() * o[
                        "acc"
                    ]
                    self.last_v = v
                    self.last_t = t
                    out.append(
                        {
                            "type": name,
                            "z": [w + o["bias"] + t * o["walk"] + g() * o["gyro"]],
                            "acc": acc,
                            "sd": [o["gyro"]],
                        }
                    )
                case "GPS":
                    noise = o["gps"] + (5 if rand() < o["outlier"] else 0)
                    out.append(
                        {
                            "type": name,
                            "z": [px + noise * g(), py + noise * g()],
                            "sd": [o["gps"]] * 2,
                        }
                    )
                case "Beacon":
                    for at in marks:
                        dx, dy = at[0] - px, at[1] - py
                        r = hypot(dx, dy)
                        b = wrap(atan2(dy, dx) - h)
                        if 0.1 < r <= o["range"] and abs(b) <= o["fov"] * pi / 360:
                            out.append(
                                {
                                    "type": name,
                                    "at": at.copy(),
                                    "z": [
                                        max(0, r + g() * o["distance"]),
                                        wrap(b + g() * o["bearing"]),
                                    ],
                                    "sd": [o["distance"], o["bearing"]],
                                }
                            )
        return out
