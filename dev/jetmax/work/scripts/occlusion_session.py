"""Collect one physical trajectory with no camera products. Render it later in isolation."""
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
from static_session import (ARTIFACTS, CHECKOUT, WORK, SCRIPTS, env_for, check_domain,
                            installed_overlay, ros_command, save, spawn, stop, sha)
from occlusion_isaac import reviews


def isaac(mode, run, env):
    cmd = ["bash", "-c", """
        source scripts/lib/isaac_common.sh
        export ROS_DOMAIN_ID=71 ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp
        export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
        export LD_LIBRARY_PATH="$CONDA_PREFIX/lib/python3.11/site-packages/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib"
        exec python -B dev/jetmax/work/scripts/occlusion_isaac.py "$1" "$2"
        """, "jetmax", mode, str(run)]
    return spawn(cmd,run,mode+".log",env)


def main():
    if Path.cwd()!=CHECKOUT or ARTIFACTS!=WORK.parent/"evidence/static-vision":
        raise RuntimeError("Run inside the independent worktree with JETMAX_STATIC_WORKTREE_OUTPUT=1")
    previews = reviews()
    if len(sys.argv)>1:
        run = Path(sys.argv[1]).resolve()
        if not (run/"completed.json").is_file():
            raise RuntimeError("Motion did not reach hover")
        for mode in sys.argv[2:] or ("chassis","rotor"):
            if mode not in ("chassis","rotor"):
                raise ValueError(mode)
            if isaac(mode, run, os.environ.copy()).wait() or not (run/mode/"frames.json").is_file():
                raise RuntimeError("Renderer exited: "+mode)
        return
    run = ARTIFACTS/(datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")+"-scripted-occlusion")
    run.mkdir()
    prior = next(ARTIFACTS.glob("20261129T162120Z-*-position_a-rotor"))
    freeze = json.loads((prior/"freeze.json").read_text())
    if freeze["scene_sha256"] != json.loads((previews["rotor"]/"freeze.json").read_text())["scene_sha256"]:
        raise ValueError("Original physics scene differs from review")
    angle = math.radians(15)
    scene = prior/"jetmax_mecanum_lab.usda"
    save(run/"program.json",dict(control_scene=str(scene),scene_sha256=sha(scene),
        previews={k:str(v) for k,v in previews.items()},
        spawn=[-.150*math.cos(angle),-.150*math.sin(angle),angle],
        segments=[dict(vx=.05,vy=0.,wz=0.,duration=2.96),dict(vx=0.,vy=0.,wz=-angle/1.5,duration=1.5)],
        terminal_margin_m=.002, dock_tolerance_m=.012,dock_yaw_tolerance_rad=.04,
        scene_fixture="position_a",backend="ideal_holonomic",capture_hz=120))
    run_control(run,"motion")

def run_control(run,mode):
    env=env_for(run,installed_overlay())
    check_domain(run,env)
    env.pop("JETMAX_STATIC_RUN_DIR")
    env.update(JETMAX_OCCLUSION_RUN_DIR=str(run),ROS_LOG_DIR=str(run/"ros_logs"))
    if mode == "desk-motion":
        env["JETMAX_RECORD_MOVEIT"]="1"
    print(run,flush=True)
    sim=ros=client=None
    try:
        sim=isaac(mode,run,env)
        deadline=time.monotonic()+150
        while not (run/"engine_readback.json").exists():
            if sim.poll() is not None or time.monotonic()>deadline:
                raise RuntimeError("Isaac failed to start")
            time.sleep(.2)
        ros=spawn(["bash",str(SCRIPTS/"run_ros.sh")],run,"ros.log",env)
        client=spawn(ros_command("/usr/bin/python3","-B",SCRIPTS/"occlusion_trial.py",run),run,"client.log",env)
        while client.poll() is None:
            if sim.poll() is not None or ros.poll() is not None:
                raise RuntimeError("Motion service exited")
            time.sleep(.1)
        if client.returncode:
            raise RuntimeError("Fixed program failed; see client.log")
    finally:
        (run/"finish").touch()
        if sim is not None:
            try: sim.wait(18)
            except subprocess.TimeoutExpired: pass
        for proc in (client,ros,sim):
            stop(proc)

if __name__=="__main__":
    main()

