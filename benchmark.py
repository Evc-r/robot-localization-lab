"""Run the deterministic reference suite without rendering or network I/O."""

import json
from pathlib import Path
from time import perf_counter

from engine import Session

config = json.loads(Path(__file__).with_name("settings.json").read_text())
o = config["o"]
session = Session()
start = perf_counter()
for name, params in config["cases"].items():
    run = session.handle({"action": "benchmark", "o": o | params})
    print(name, *[round(row[0], 3) for row in run["metrics"]])
print("Elapsed ms", round(1000 * (perf_counter() - start), 2))
