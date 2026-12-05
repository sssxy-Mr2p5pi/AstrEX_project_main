"""Start one live JetMax scene. Optionally run an A.E.B. client against its EX."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

from contract import DOMAINS, HERE, WORK, digest, load, save
sys.path.insert(0, str(WORK / "scripts"))
from fixed_wrist_model import freeze
from grasp_strategy_matrix import engine_task
from run_visual_grasp_matrix import environment, inspect_engine, simulator_command
from static_session import check_domain, ros_command, spawn, stop


def wait_for(path, children, timeout):
    end = time.monotonic() + timeout
    while not path.is_file():
        for name, child in children.items():
            if child.poll() is not None:
                raise RuntimeError(f"{name} exited with {child.returncode} before {path.name}")
        if time.monotonic() >= end:
            raise TimeoutError(str(path))
        time.sleep(.1)


def start(engine, scene_id, text=None, cancel=False, restart_check=False):
    if os.environ.get("ROS_DOMAIN_ID", str(DOMAINS[engine])) != str(DOMAINS[engine]):
        raise ValueError("simulation_domain_mismatch")
    matrix = load(HERE / "config/eight-scenes.json")
    case = next((c for c in matrix["cases"] if c["id"] == scene_id), None)
    if case is None:
        raise ValueError("unknown_fixture")
    for instance in case["office_scan"]["instances"]:
        asset = HERE / "assets" / instance["usd"]
        if digest(asset) != instance["usd_sha256"]:
            raise ValueError("scene_asset_hash_mismatch")
        instance["usd"] = str(asset.resolve())
    overlay = HERE / ".cache/colcon/install"
    if not (overlay / "local_setup.bash").is_file():
        raise RuntimeError("Build the simulation interfaces with build.sh")
    root = WORK / "artifacts/sim" / ("ex-" + engine + "-" + scene_id + "-" + uuid.uuid4().hex[:12])
    run = root / scene_id
    run.mkdir(parents=True)
    print(run, flush=True)
    save(root / "matrix-freeze.json", matrix)
    freeze(WORK, root)
    scene, task = engine_task(matrix, case)
    task["strategy"].pop("target_class", None)
    save(run / "controller-template.json", task)
    save(run / "scene.json", scene)
    save(run / "freeze.json", dict(scene_sha256=digest(run / "scene.json"), backend=engine,
                                    controller_template_sha256=digest(run / "controller-template.json")))
    env = environment(run, overlay, engine)
    env.update(JETMAX_SIM_APPROVAL=str(HERE / "config/simulation-approval.json"),
               JETMAX_SIM_DDS_PROFILE=str(HERE / "config/localhost-dds.xml"),
               FASTDDS_DEFAULT_PROFILES_FILE=str(HERE / "config/localhost-dds.xml"),
               FASTRTPS_DEFAULT_PROFILES_FILE=str(HERE / "config/localhost-dds.xml"))
    if (HERE / ".cache/ros-deps").is_dir():
        env.setdefault("JETMAX_ROS_DEPS", str(HERE / ".cache/ros-deps"))
    env.setdefault("JETMAX_MUJOCO_PYTHON", str(HERE / ".cache/mujoco/bin/python"))
    env.setdefault("JETMAX_YOLO_RUNTIME_PATH", str(HERE / ".cache/yolo"))
    env.setdefault("JETMAX_YOLO_PYTHON", str(Path.home() / "miniconda3/envs/isaaclab232_test/bin/python"))
    ex_python = env.get("JETMAX_EX_PYTHON", str(HERE / ".cache/ex/bin/python"))
    children = {}
    try:
        check_domain(run, env)
        children["engine"] = spawn(simulator_command(engine, run, False, env), run, "engine.log", env)
        wait_for(run / "engine_readback.json", children, 220)
        inspect_engine(run, engine)
        children["ros"] = spawn(["bash", WORK / "scripts/run_ros.sh"], run, "ros.log", env)
        children["action"] = spawn(ros_command("/usr/bin/python3", HERE / "grasp_server.py", run, engine),
                                   run, "action.log", env)
        wait_for(run / "live.json", children, 90)
        children["ex"] = spawn(ros_command(ex_python, HERE / "ex_host.py", run, engine), run, "ex.log", env)
        if text is not None:
            args = ros_command(ex_python, HERE / "fake_frontend.py", run, text)
            if cancel:
                args.append("--cancel")
            if restart_check:
                args.append("--record-motion")
            children["client"] = spawn(args, run, "client.log", env)
            while children["client"].poll() is None:
                for name in ("engine", "ros", "ex", "action"):
                    if children[name].poll() is not None:
                        raise RuntimeError(f"{name} exited early; see {run}")
                time.sleep(.2)
            if children["client"].returncode:
                raise RuntimeError((run / "client.log").read_text()[-1300:])
            if restart_check:
                stop(children["ex"])
                children["ex"] = spawn(ros_command(ex_python, HERE / "ex_host.py", run, engine),
                                       run, "restarted-ex.log", env)
                args = ros_command(ex_python, HERE / "fake_frontend.py", run, text, "--reconcile")
                children["client"] = spawn(args, run, "reconciliation.log", env)
                if children["client"].wait(timeout=110):
                    raise RuntimeError(f"EX restart reconciliation failed; see {run}")
        else:
            while True:
                for name, child in children.items():
                    if child.poll() is not None:
                        raise RuntimeError(f"{name} exited with {child.returncode}; see {run}")
                time.sleep(.5)
    finally:
        for name in ("client", "ex", "action"):
            stop(children.get(name))
        (run / "stop-requested").touch()
        stop(children.get("ros"))
        stop(children.get("engine"))
    return run


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--engine", choices=DOMAINS, required=True)
    parser.add_argument("--scene", required=True)
    parser.add_argument("--text")
    parser.add_argument("--cancel", action="store_true")
    parser.add_argument("--restart-check", action="store_true")
    args = parser.parse_args()
    def interrupt(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    start(args.engine, args.scene, args.text, args.cancel, args.restart_check)
