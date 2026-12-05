"""Run the fixed approach via the existing ROS gateway on isolated domain 71."""
import json
import math
from pathlib import Path
import sys
import time
import rclpy
from std_msgs.msg import String
import numpy as np
from jetmax_sim_bridge.client import GatewayClient
from jetmax_sim_bridge.static_vision_trial import VisionPlanner, validate_stop_evidence, goal_ids
from static_session import WORK, save


def main(run):
    spec = json.loads((run/"program.json").read_text())
    config = json.loads((WORK/"config/ros_static_vision.json").read_text())
    session = json.loads((run/"engine_readback.json").read_text())["isaac_session"]
    rclpy.init()
    node = GatewayClient(str(WORK/"config/robot_profile.json"))
    samples = []
    def receive(msg):
        row = json.loads(msg.data)
        if row["isaac_session"] == session:
            samples.append(row)
    node.create_subscription(String, "/jetmax_sim/physical_state", receive, 10)
    def hold(seconds, validate):
        start = None
        end = time.monotonic() + 8
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)
            if not samples:
                continue
            row = samples[-1]
            if not validate(row):
                start = None
                continue
            if start is None:
                start = row["source_stamp"]
            if row["source_stamp"]-start >= seconds:
                return [start, row["source_stamp"]]
        raise RuntimeError("Measured hold failed")
    def command(phase, op, payload):
        node.wait_ready(35)
        dispatch = samples[-1]["source_stamp"]
        outcome = node.execute(op, payload, timeout=45)
        record = dict(start=dispatch, last_stamp=samples[-1]["source_stamp"],
                      payload=payload, outcome=outcome, goal_ids=goal_ids(outcome))
        save(run/(phase+".json"), record)
        if (outcome.get("result") or {}).get("status") != "succeeded":
            raise RuntimeError(phase + " failed: "+str(outcome.get("result") or outcome.get("ack")))
        validate_stop_evidence(outcome, node.current["command_id"], config)
        if op == "arm" and len(record["goal_ids"]) != 1:
            raise RuntimeError("Missing joint action identity")
        return record["goal_ids"]
    try:
        node.wait_ready(70)
        hold(.7, lambda r: np.max(np.abs(np.array(r["base_pose"])-spec["spawn"])) < .001)
        command("travel", "move", {"segments":spec["segments"]})
        goal_x, goal_y, goal_yaw = spec.get("dock", (0., 0., 0.))
        def within(row):
            x, y, yaw = row["base_pose"]
            return math.hypot(x-goal_x, y-goal_y) <= .012 and abs(yaw-goal_yaw) <= .04
        dock = hold(.55, within)
        x,y,yaw = samples[-1]["base_pose"]
        cs,sn = math.cos(yaw),math.sin(yaw)
        def to_base(p):
            return [(p[0]-x)*cs+(p[1]-y)*sn, -(p[0]-x)*sn+(p[1]-y)*cs, p[2]-.005]
        center = config["fixtures_world_m"]["position_a"]
        desk = spec.get("scene") == "office_desk_mug"
        if desk:
            center = np.array(spec["rim"])
            from desk_scene import planning_scene
        for obj in config["static_objects_base"]:
            ox,oy,oz = obj["position"]
            obj["position"] = to_base([ox,oy,oz+.005])
            obj["orientation"] = [0.,0., math.sin(-yaw/2), math.cos(-yaw/2)]
        planner = VisionPlanner(node.profile, config, None, None)
        result = {"dock_window":dock, "dock_pose":[x,y,yaw], "session":session, "arm":{}}
        for phase, seconds in (("pregrasp", .5), ("hover", 1.1)):
            payload,_ = planner.arm_payload(dict(center_base_m=to_base(center),top_yaw_rad=-yaw), phase)
            if desk:
                payload["scene"]=planning_scene(spec,to_base,yaw)
            goal = command(phase, "arm", payload)
            target = np.array(center)+config[phase+"_offset_m"]
            def stable(r):
                error = np.linalg.norm(np.asarray(r["tcp_world"])-target)
                rates = [abs(r["joint_velocities"][k]) for k in node.profile.arm_joint_names]
                return within(r) and error<=.012 and max(rates)<=.02
            window = hold(seconds,stable)
            result["arm"][phase] = dict(goal=goal,window=window,tcp=samples[-1]["tcp_world"],target=target.tolist())
        save(run/"completed.json",result)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__=="__main__":
    main(Path(sys.argv[1]))

