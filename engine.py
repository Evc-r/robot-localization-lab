"""Differential drive, event ordering, sensor fusion and experiment metrics."""

import json
from math import atan2, cos, degrees, hypot, sin, sqrt
from pathlib import Path
from time import perf_counter

import numpy as np
from filters import Filter, diff, solve, wrap
from sensors import TYPES, Random, Suite

settings = json.loads(Path(__file__).with_name("settings.json").read_text())


def route(name: str, seed: int) -> list:
    rand = Random(seed + 77)
    if name == "Random":
        return [[rand() * 12 - 6, rand() * 8 - 4] for _ in range(12)]
    if name in ("Manual", "Waypoints"):
        return []
    return [
        [3.6 * sin(t), 3.6 * cos(t)]
        if name == "Circle"
        else [5.8 * sin(t), 3.3 * sin(2 * t)]
        for t in np.arange(100) * np.pi / 50
    ]


def drive(
    x: np.ndarray, left: float, right: float, base: float, dt: float
) -> np.ndarray:
    """Exact constant-wheel-speed arc with continuous straight-line limit."""
    v = (left + right) / 2
    w = (right - left) / base
    a = w * dt / 2
    length = v * dt * (sin(a) / a if abs(a) > 1e-9 else 1)
    return np.array(
        [
            x[0] + length * cos(x[2] + a),
            x[1] + length * sin(x[2] + a),
            wrap(x[2] + 2 * a),
            v,
            w,
        ]
    )


class Simulation:
    def __init__(self, o: dict):
        self.o = o
        self.t = 0.0
        self.truth = np.zeros(5)
        self.dead = np.zeros(5)
        self.sensor = Suite(o["seed"])
        self.keys = []
        self.marks = [[-6, -3], [5, 4], [6, -3], [-4, 4], [0, -4]]
        self.path = route(o["path"], o["seed"])
        self.index = 0
        self.queue = []
        self.latest = {}
        self.history = []
        self.gps = []
        self.filters = [Filter(k, o) for k in settings["names"][2:]]
        self.stats = [
            {
                "n": 0,
                "total": 0,
                "angle": 0,
                "peak": 0,
                "nees": 0,
                "ms": 0,
                "recovery": None,
            }
            for _ in range(5)
        ]
        self.event = "Ready"
        self.loss_end = None
        self.auto = False
        self.acc_time = self.wheel_time = -1e9
        self.acc = 0
        self.wheels = [0, 0]

    def control(self) -> tuple:
        o = self.o
        x = self.truth
        k = self.keys
        if o["path"] == "Manual":
            return o["speed"] * (("w" in k) - ("s" in k)), o["turn"] * (
                ("a" in k) - ("d" in k)
            )
        if not self.path:
            return 0, 0
        p = self.path[self.index]
        if hypot(p[0] - x[0], p[1] - x[1]) < 0.46:
            if o["path"] == "Waypoints" and self.index == len(self.path) - 1:
                return 0, 0
            self.index = (self.index + 1) % len(self.path)
            p = self.path[self.index]
        e = wrap(atan2(p[1] - x[1], p[0] - x[0]) - x[2])
        return o["speed"] * max(0, cos(e)), max(-o["turn"], min(o["turn"], 3 * e))

    def outage(self, i: int, duration: float) -> None:
        self.sensor.until[i] = self.t + duration
        if i == 2:
            self.loss_end = self.t + duration
            for a in self.stats:
                a["recovery"] = None

    def begin(self) -> None:
        o = self.o
        dt = o["dt"]
        base = o["base"]
        if o["loss"] and self.t + dt >= 8 and not self.auto:
            self.auto = True
            self.outage(2, 10)
        v, w = self.control()
        half = w * base / 2
        x = drive(self.truth, v - half, v + half, base, dt)
        if (
            abs(x[0]) > 8.8
            or abs(x[1]) > 5.8
            or (
                o["blocks"]
                and any(
                    hypot(x[0] - a, x[1] - b) < r + 0.18
                    for a, b, r in settings["obstacles"]
                )
            )
        ):
            x = drive(self.truth, -half, half, base, dt)
        self.truth = x
        self.t += dt
        self.queue = self.sensor.sample(self.t, x, o, self.marks)
        for m in self.queue:
            if m["type"] == "IMU":
                self.acc = m["acc"]
                self.acc_time = self.t
            if m["type"] == "Wheels":
                m["z"][0] += o["slip"] * abs(v) * sin(self.t * 1.7)
                self.wheels = m["z"]
                self.wheel_time = self.t
        a = self.acc if o["IMU"] and self.t - self.acc_time < 1.5 / o["IMUHz"] else 0
        start = perf_counter()
        if o["Wheels"] and self.t - self.wheel_time < 1.5 / o["WheelsHz"]:
            self.dead = drive(self.dead, *self.wheels, base, dt)
        self.stats[1]["ms"] += (perf_counter() - start) * 1000
        for f in self.filters:
            start = perf_counter()
            f.predict(dt, a, o)
            f.ms += (perf_counter() - start) * 1000
        self.event = "Prediction"

    def advance(self) -> None:
        """One prediction or one observation, recording each finished tick once."""
        if not self.queue:
            self.begin()
        else:
            m = self.queue.pop(0)
            name = m["type"]
            self.latest[name] = m
            self.event = name + " measurement"
            if name == "GPS":
                self.gps.append(m["z"])
                self.gps = self.gps[-300:]
            for f in self.filters:
                start = perf_counter()
                f.correct(m, self.o)
                f.ms += (perf_counter() - start) * 1000
        if not self.queue:
            self.record()

    def tick(self) -> None:
        self.advance()
        while self.queue:
            self.advance()

    def record(self) -> None:
        x = self.truth
        points = [self.gps[-1] if self.gps else None, self.dead] + [
            f.x for f in self.filters
        ]
        errors = [None] * 5
        sigma = [None] * 5
        for i, p in enumerate(points):
            if p is None:
                continue
            f = self.filters[i - 2] if i >= 2 else None
            a = self.stats[i]
            ref = (
                [x[0], x[1], x[3] * cos(x[2]), x[3] * sin(x[2])]
                if i == 2
                else [*x, self.o["bias"] + self.o["walk"] * self.t]
            )
            d = diff(np.asarray(p), ref[: len(p)], -1 if i in (0, 2) else 2)
            err = errors[i] = hypot(*d[:2])
            a["n"] += 1
            a["total"] += err**2
            a["peak"] = max(a["peak"], err)
            if i not in (0, 2):
                a["angle"] += d[2] ** 2
            if f:
                a["nees"] += d @ solve(f.P, d)
                sigma[i] = sqrt(f.P[0, 0] + f.P[1, 1])
            if (
                self.loss_end is not None
                and self.t >= self.loss_end
                and err < 0.5
                and a["recovery"] is None
            ):
                a["recovery"] = self.t - self.loss_end
        self.history.append(
            {
                "t": self.t,
                "truth": x,
                "points": points,
                "errors": errors,
                "sigma": sigma,
                "prior": [sqrt(f.prior[0, 0] + f.prior[1, 1]) for f in self.filters],
            }
        )

    def metrics(self) -> list:
        rows = []
        for i, a in enumerate(self.stats):
            f = self.filters[i - 2] if i >= 2 else None
            n = a["n"]
            rows.append(
                [
                    sqrt(a["total"] / n) if n else None,
                    degrees(sqrt(a["angle"] / n)) if n and i not in (0, 2) else None,
                    a["peak"],
                    sqrt(f.P[0, 0] + f.P[1, 1]) if f else None,
                    f.ms if f else a["ms"] if i == 1 else None,
                    a["recovery"],
                    a["nees"] / n if f and n else None,
                    f.nis / f.count if f and f.count else None,
                ]
            )
        return rows


class Session:
    def handle(self, msg: dict) -> dict:
        o = msg["o"]
        action = msg["action"]
        if action in ("reset", "benchmark"):
            self.sim = Simulation(o)
        s = self.sim
        if o["path"] != s.o["path"] or msg.get("clear"):
            s.path = route(o["path"], o["seed"])
            s.index = 0
        for i, name in enumerate(TYPES):
            if o[name + "Hz"] != s.o[name + "Hz"]:
                s.sensor.next[i] = s.t
        s.o = o
        s.keys = msg.get("keys", [])
        if "marks" in msg:
            s.marks = msg["marks"]
        if o["path"] == "Waypoints" and "path" in msg:
            s.path = msg["path"]
            s.index %= max(1, len(s.path))
        for i in msg.get("outages", []):
            s.outage(i, 5)
        if action == "advance":
            s.advance()
        count = (
            round(30 / max(0.01, o["dt"]))
            if action == "benchmark"
            else min(20, msg.get("steps", 0))
        )
        for _ in range(count):
            s.tick()
        rows = s.history
        s.history = []
        return {
            "t": s.t,
            "truth": s.truth,
            "dead": s.dead,
            "marks": s.marks,
            "path": s.path,
            "index": s.index,
            "latest": s.latest,
            "event": s.event,
            "queue": s.queue,
            "sensor": {"until": s.sensor.until},
            "gps": s.gps[-65:],
            "history": rows,
            "filters": [f.snapshot(s.truth) for f in s.filters],
            "metrics": s.metrics(),
            "o": o,
        }
