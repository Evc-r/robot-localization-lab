"""Native sensor fusion experiment."""

import copy
import csv

import numpy as np
import pyqtgraph as pg
from desktop import (
    Lab,
    blue,
    cfg,
    circle,
    colors,
    gray,
    green,
    ink,
    launch,
    orange,
)
from engine import Session
from PySide6 import QtCore as C
from PySide6 import QtWidgets as W
from sensors import TYPES

headers = [
    "Method",
    "RMSE m",
    "Yaw °",
    "Peak m",
    "σ m",
    "ms",
    "Recovery s",
    "NEES",
    "NIS",
]


class Robot(Lab):
    def __init__(self):
        super().__init__(
            "Robot Localization",
            "Truth · navy    Odometry · violet    Estimate · teal    GPS · orange     |     Drag landmarks or click to add waypoints",
            9,
        )
        self.o.update(case=next(iter(cfg["cases"])), filter="EKF", all=False)
        self.keys = set()
        self.button("Trajectory CSV", self.trajectory)
        self.button(
            "Add landmark", lambda: self.refresh(marks=self.r["marks"] + [[0, 3]])
        )
        self.button(
            "Remove last landmark", lambda: self.refresh(marks=self.r["marks"][:-1])
        )
        self.field(
            "case", "Experiment", choices=list(cfg["cases"]), change=self.scenario
        )
        self.field("filter", "Estimate", choices=cfg["names"][2:])
        self.field("all", "Show all filters")
        self.field(
            "path",
            "Trajectory",
            choices=["Figure eight", "Circle", "Random", "Waypoints", "Manual"],
        )
        self.button("Clear waypoints", lambda: self.refresh(clear=True))
        self.button(
            "Predict / update once", lambda: (self.stop(), self.refresh("advance"))
        )
        self.section("Drive · W A S D in Manual")
        self.field("seed", "Seed", 0, 999999, 1, change=self.reset)
        for k, l, a, b, s in [
            ("speed", "Speed m/s", 0, 5, 0.1),
            ("turn", "Turn rad/s", 0, 6, 0.1),
            ("base", "Wheelbase m", 0.1, 2, 0.01),
            ("dt", "Step s", 0.01, 0.2, 0.01),
            ("initial", "Initial offset m", 0, 8, 0.05),
            ("p", "Initial P", 0.01, 100, 0.01),
            ("q", "Process Q", 0.001, 100, 0.001),
            ("r", "Measurement R", 0.001, 100, 0.001),
            ("dropout", "Drop probability", 0, 1, 0.01),
            ("threshold", "NIS limit", 0.1, 100, 0.1),
        ]:
            self.field(
                k, l, a, b, s, change=self.reset if k in ["initial", "p"] else None
            )
        for k, l in [
            ("blocks", "Obstacles"),
            ("gate", "Reject outliers"),
            ("loss", "GPS loss at 8 s"),
        ]:
            self.field(k, l)
        for i, k in enumerate(TYPES):
            self.section(k)
            self.field(k, "Enabled")
            self.field(k + "Hz", "Rate Hz", 0.1, 100, 0.1)
            self.button("Disable for 5 s", lambda i=i: self.refresh(outages=[i]))
            for name in [
                "enc drift slip",
                "gyro acc bias walk",
                "gps outlier",
                "range distance bearing fov",
            ][i].split():
                self.field(
                    name,
                    dict(
                        enc="Encoder σ",
                        acc="Acceleration σ",
                        gps="GPS σ",
                        distance="Range σ",
                        bearing="Bearing σ",
                        outlier="Outlier probability",
                        walk="Bias drift",
                    ).get(name, name.title()),
                    -1
                    if name in ("drift", "bias")
                    else 0.0001
                    if name in ("gyro", "distance", "bearing", "gps", "enc")
                    else 0,
                    dict(fov=360, range=30, outlier=1).get(name, 5),
                    1 if name == "fov" else 0.0001,
                )
        self.heat = pg.PlotWidget()
        self.heat.setAspectLocked()
        self.heat.invertY()
        self.heat.setTitle("State covariance P · blue negative / red positive")
        self.image = pg.ImageItem(axisOrder="row-major")
        self.heat.addItem(self.image)
        self.tabs.addTab(self.heat, "Covariance")
        self.reset()
        W.QApplication.instance().installEventFilter(self)

    def eventFilter(self, obj, event):
        if event.type() == C.QEvent.ApplicationDeactivate:
            self.keys.clear()
        if (
            event.type() in [C.QEvent.KeyPress, C.QEvent.KeyRelease]
            and self.o["path"] == "Manual"
            and self.isActiveWindow()
        ):
            k = {
                C.Qt.Key_Up: "w",
                C.Qt.Key_Down: "s",
                C.Qt.Key_Left: "a",
                C.Qt.Key_Right: "d",
            }.get(event.key(), event.text().lower())
            if k in ["w", "a", "s", "d"]:
                if not event.isAutoRepeat():
                    (
                        self.keys.add
                        if event.type() == C.QEvent.KeyPress
                        else self.keys.discard
                    )(k)
                return True
        return False

    def scenario(self):
        for k, v in {**cfg["o"], **cfg["cases"][self.o["case"]]}.items():
            if k != "seed":
                self.setval(k, v)
        self.reset()

    def reset(self):
        self.stop()
        self.history = []
        self.full = []
        self.keys.clear()
        self.refresh("reset")

    def pointer(self, p, start):
        marks = self.r["marks"]
        if start:
            self.drag = next(
                (i for i, x in enumerate(marks) if np.linalg.norm(x - p) < 0.45), None
            )
            if self.drag is None:
                pts = self.r["path"] if self.o["path"] == "Waypoints" else []
                self.setval("path", "Waypoints")
                self.refresh(path=pts + [p.tolist()])
        if self.drag is not None:
            marks[self.drag] = p.tolist()
            self.refresh(marks=marks)

    def tick(self):
        self.refresh(steps=1)

    def refresh(self, action="tick", **extra):
        self.interval = round(self.o["dt"] * 1000)
        if self.timer.interval() != self.interval:
            self.timer.setInterval(self.interval)
        self.r = self.session.handle(
            dict(action=action, o=self.o.copy(), keys=list(self.keys), **extra)
        )
        self.full.extend(self.r["history"])
        self.export_history = self.full
        self.history = self.full[-1200:]
        self.render()

    def render(self):
        self.begin()
        r = self.r
        j = cfg["names"].index(self.o["filter"])
        f = r["filters"][j - 2]
        self.draw("border", [[-9, -6], [9, -6], [9, 6], [-9, 6], [-9, -6]], gray)
        if self.o["blocks"]:
            for i, (x, y, radius) in enumerate(cfg["obstacles"]):
                self.draw(i, circle * radius + [x, y], orange)
        self.draw("path", r["path"], gray, 1, 5 if self.o["path"] == "Waypoints" else 0)
        self.draw("marks", r["marks"], blue, 0, 12, "t")
        self.draw("gps", [x[:2] for x in r["gps"]], orange, 0, 5)
        self.draw("truth", [h["truth"][:2] for h in self.history], ink, 2)
        lines = []
        for i in range(5):
            color = green if i == j else colors[i]
            if i in (1, j) or self.o["all"]:
                if i:
                    self.draw(
                        "line" + str(i),
                        [h["points"][i][:2] for h in self.history],
                        color,
                    )
                lines.append(([h["errors"][i] for h in self.history], color))
        e = f["ellipse"]
        self.draw(
            "confidence", (circle * e["radii"]) @ e["vectors"] + f["x"][:2], green
        )
        x = r["truth"]
        beacon = r["latest"].get("Beacon")
        if beacon and j != 2:
            distance, bearing = beacon["z"]
            angle = bearing + f["x"][2]
            self.draw(
                "ray",
                [
                    f["x"][:2],
                    f["x"][:2] + distance * np.array([np.cos(angle), np.sin(angle)]),
                ],
                green,
                1,
            )
        self.draw("estimate", [f["x"][:2]], green, 0, 11)
        self.draw("robot", [x[:2]], ink, 0, 18)
        self.draw(
            "heading",
            [x[:2], x[:2] + 0.49 * np.array([np.cos(x[2]), np.sin(x[2])])],
            ink,
            3,
        )
        self.status.setText(
            f"{r['t']:.2f} s   •   {r['event']}   •   {self.o['filter']} error {f['error']:.3f} m   •   95% ellipse"
        )
        self.inspect(
            {
                "State": f["x"],
                "P": f["P"],
                "K": f.get("K"),
                "Prediction": "FPFᵀ + Q propagates uncertainty. K weights the innovation using predicted and sensor covariance. Correlations transfer corrections between states. Ellipse axes scale as √(5.991 λ).",
                "Observations": r["latest"],
                "Outages until": r["sensor"]["until"],
                **f,
            }
        )
        P = f["P"]
        z = P / max(1e-12, np.max(abs(P)))
        self.image.setImage(
            np.stack([1 + np.minimum(z, 0), 1 - abs(z), 1 - np.maximum(z, 0)], axis=-1)
            * 255,
            levels=(0, 255),
        )
        self.export_history = self.full
        self.results(
            headers, [[n, *values] for n, values in zip(cfg["names"], r["metrics"])]
        )
        self.chart("Position error (m) by step", lines)

    def trajectory(self):
        path = W.QFileDialog.getSaveFileName(
            self, "Trajectory", "trajectory.csv", "CSV (*.csv)"
        )[0]
        if not path:
            return
        with open(path, "w", newline="", encoding="utf8") as stream:
            writer = csv.writer(stream)
            writer.writerow(
                ["seconds", "true_x", "true_y"]
                + [n + "_" + k for n in cfg["names"] for k in ["x", "y", "error"]]
            )
            for h in self.export_history:
                row = [h["t"], *h["truth"][:2]]
                for p, e in zip(h["points"], h["errors"]):
                    row.extend([*(p[:2] if p is not None else [None, None]), e])
                writer.writerow(row)

    def experiment(self):
        o = self.o.copy()
        keys = list(self.keys)
        marks = copy.deepcopy(self.r["marks"])
        path = copy.deepcopy(self.r["path"])

        def run():
            r = Session().handle(
                dict(action="benchmark", o=o, marks=marks, path=path, keys=keys)
            )
            self.comparison_history = r["history"]
            return (
                headers,
                [[n, *values] for n, values in zip(cfg["names"], r["metrics"])],
                [([h["errors"][i] for h in r["history"]], colors[i]) for i in range(5)],
            )

        return run


if __name__ == "__main__":
    launch(Robot)
