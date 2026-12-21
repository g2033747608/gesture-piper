import json
import math
import os
import time
from pathlib import Path
from .settings import CONFIG_DIR, settings

ROOT = Path(__file__).resolve().parents[1]

def now():
    return time.monotonic_ns() / 1e9

def read(path):
    return json.loads(Path(path).read_text(encoding="utf8"))

def write(path, data):
    path = Path(path)
    tmp = path.with_suffix(path.suffix + ".partial")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf8")
    os.replace(str(tmp), str(path))

def vector(value, size):
    if not isinstance(value, (list, tuple)) or len(value) != size or not all(
        type(x) in (float, int) and math.isfinite(x) for x in value
    ):
        raise ValueError("invalid numeric vector")
    return list(value)

def config(mock=False):
    station = read(CONFIG_DIR / "station.json")
    safety = settings()
    task = read(ROOT / "tasks/single_pick/task.json")
    task.update(gesture_parameters=safety['gesture_parameters'],start_tolerance=safety['start_tolerance'])
    if mock:
        station.update(station_id="mock", calibration_id="mock", tool_id="mock")
        safety.update(safety['mock'])
        safety.pop('control_policy',None)
    return station, safety, task
