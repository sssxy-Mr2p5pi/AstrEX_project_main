"""Simulation-only contract shared by the EX instance and native grasp server."""
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile

HERE = Path(__file__).resolve().parent
WORK = HERE.parent
DOMAINS = {"isaac": 71, "mujoco": 74}
ACTION = "jetmax_sim.grasp.v1"
ENDPOINT = "/jetmax_sim/visual_grasp"
WORDS = {"cup": "杯子", "bottle": "瓶子", "carton": "纸盒"}

def read(path):
    return Path(path).read_bytes()

def load(path):
    return json.loads(read(path))

def save(path, value):
    path = Path(path)
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as f:
        f.write(json.dumps(value, ensure_ascii=False, allow_nan=False).encode())
    os.replace(f.name, path)

def digest(path):
    return hashlib.sha256(read(path)).hexdigest()

def domain(engine):
    if (engine not in DOMAINS or os.environ.get("ROS_DOMAIN_ID") != str(DOMAINS[engine])
            or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
            or os.environ.get("JETMAX_SIM_BACKEND") != engine):
        raise ValueError("simulation_domain_mismatch")

def step_class(text):
    normalized = text.strip().rstrip("。.!！").casefold()
    for name, word in WORDS.items():
        if normalized in {f"抓起桌上的{word}", f"抓取{word}", f"grasp the {name}", f"grasp {name}"}:
            return name
    return None

def measured_success(result):
    lift = result.get("physical", {}).get("lift", {})
    metrics = [lift.get(name) for name in ("lift_m", "relative_slip_m", "hold_s")]
    return (all(type(value) in (int, float) and math.isfinite(value) for value in metrics)
            and result.get("outcome") == "GRASP_PASS" and result.get("released") is True
            and set(lift.get("contacts", [])) == {"left", "right"}
            and metrics[0] >= .04 and 0 <= metrics[1] <= .02 and metrics[2] >= .5)
