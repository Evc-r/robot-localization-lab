"""Ground truth, stochastic replay, covariance and derivative checks."""

import json
from pathlib import Path

import numpy as np
import pytest
from engine import Simulation, drive, route, settings
from filters import Filter, jacobian, motion, observe, solve, transform, wrap
from numpy.testing import assert_allclose as close

o = settings["o"]
ref = json.loads(Path("reference.json").read_text())
x = np.array([1, 2, 0.4, 1.1, 0.7, 0.05])


def test_linear():
    f = Filter("KF", o)
    f.x = np.array([1.0, 2, 3, 4])
    f.predict(0.5, 0, o)
    close([f.x[0], f.P[0, 0], f.P[0, 2]], [2.5, 1.251, 0.5])
    close(solve(np.array([[4, 2], [2, 3]]), np.array([6, 5])), [1, 1])


def test_drive():
    close(drive(np.zeros(5), 0.5, 1.5, 1, np.pi / 2)[:3], [1, 1, np.pi / 2])
    close(wrap(2 * np.pi - 0.1), -0.1)
    s = Simulation(dict(o, path="Manual", speed=1, slip=0, drift=0, enc=1e-12))
    s.keys = ["w"]
    for _ in range(20):
        s.tick()
    close(s.truth[:2], [1, 0])
    close(s.dead, s.truth, atol=1e-9)


@pytest.mark.parametrize("kind", ["KF", "EKF", "UKF"])
def test_update(kind):
    f = Filter(kind, dict(o, initial=0))
    f.correct({"type": "GPS", "z": [2, 0], "sd": [1, 1]}, o)
    close([f.x[0], f.P[0, 0], f.nis], [1, 0.5, 2])
    f.correct({"type": "GPS", "z": [100, 0], "sd": [1, 1]}, o)
    assert f.rejected == 1
    close(f.x[0], 1)


@pytest.mark.parametrize("kind", ["GPS", "Wheels", "Beacon", "IMU", "Motion"])
def test_derivative(kind):
    if kind == "Motion":
        H, _ = jacobian(x, 0.1, 0.4)

        def fn(y):
            return motion(y, 0.1, 0.4)
    else:
        H, fn = observe(x, {"type": kind, "at": [3, 5]}, 0.48)
    for col, h in zip(H.T, np.eye(6) * 1e-6):
        close(col, (fn(x + h) - fn(x - h)) / 2e-6, atol=1e-8)


def test_sigma():
    P = np.diag([1, 1, 0.04, 1, 0.5, 0.01])
    mean, cov, cross, X = transform(x, P, lambda X: X, 2)
    close(mean, x)
    close(cov, P, atol=1e-12)
    close(cross, P, atol=1e-12)
    assert len(X) == 13


@pytest.mark.parametrize("i", range(10))
def test_cases(i):
    s = Simulation(o | list(settings["cases"].values())[i])
    for _ in range(200):
        s.tick()
        for f in s.filters:
            close(f.P, f.P.T)
            np.linalg.cholesky(f.P)
    for a, b in zip([s.truth, s.dead, *[f.x for f in s.filters]], ref[i]):
        close(a, b, atol=1e-8)
    assert len(s.metrics()) == 5


def test_events():
    s = Simulation(o)
    r = Simulation(o)
    s.advance()
    assert s.event == "Prediction" and s.queue
    while s.queue:
        s.advance()
    r.tick()
    close(s.filters[2].x, r.filters[2].x)
    s.outage(2, 1)
    for _ in range(15):
        s.tick()
    assert len(s.gps) == 1
    for _ in range(15):
        s.tick()
    assert len(s.gps) > 1
    assert route("Random", 42) == route("Random", 42)
    assert route("Circle", 1)[0] == [0, 3.6]


def exercise(ws):
    for action in ["reset", "advance", "advance", "tick"]:
        ws.send_json({"action": action, "o": o})
        r = ws.receive_json()
        assert "metrics" in r
    assert len(r["history"]) == 0
    ws.send_json({"action": "tick", "o": o, "steps": 3})
    assert len(ws.receive_json()["history"]) == 3


def test_channel():
    from fastapi.testclient import TestClient
    from server import app

    with TestClient(app) as client:
        assert client.get("/").status_code == 200
        assert "const config=" in client.get("/client.js").text
        assert client.get("/server.py").status_code == 404
        with client.websocket_connect("/ws") as ws:
            exercise(ws)


@pytest.mark.parametrize("i", range(10))
def test_benchmark(i):
    from engine import Session

    opts = o | list(settings["cases"].values())[i]
    data = Session().handle({"action": "benchmark", "o": opts})
    expected = json.loads(Path("metrics.json").read_text())[i]
    for row, baseline in zip(data["metrics"], expected, strict=True):
        for j, value in enumerate(baseline):
            if j == 4:
                continue
            if value is None:
                assert row[j] is None
            else:
                close(row[j], value, rtol=1e-6, atol=1e-7)


def test_disabled_and_waypoints():
    from engine import Session

    opts = dict(o, Wheels=False, GPS=False, Beacon=False, IMU=False, path="Waypoints")
    session = Session()
    r = session.handle({"action": "reset", "o": opts, "path": [[2, 0]], "steps": 1})
    assert r["truth"][0] > 0 and not r["queue"] and r["latest"] == {}
    for f in r["filters"]:
        U = np.array(f["ellipse"]["vectors"])
        close(U.T @ np.diag(f["ellipse"]["values"]) @ U, f["P"][:2, :2], atol=1e-10)
