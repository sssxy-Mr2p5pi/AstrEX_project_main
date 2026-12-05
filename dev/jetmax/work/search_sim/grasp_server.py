"""Native action server for a single frozen visual-grasp scene."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from jetmax_sim_interfaces.action import VisualGrasp

from contract import ENDPOINT, WORK, WORDS, digest, domain, load, measured_success, save

sys.path.insert(0, str(WORK / "scripts"))
from run_visual_grasp_matrix import assess, inspect_engine
from static_session import stop


class GraspServer(Node):
    def __init__(self, run, engine):
        super().__init__("fixed_wrist_grasp_server")
        self.run, self.engine = run, engine
        self.identity = inspect_engine(run, engine)
        self.session = self.identity["session"]
        self.command = None
        self.guard = threading.Lock()
        self.final = self.gateway = {}
        self.warmed = False
        self.last_stamp = -1
        self.final_time = self.gateway_time = 0
        self.create_subscription(String, "/jetmax_sim/final_status", self.final_status, 1)
        self.create_subscription(String, "/jetmax_sim/protocol/status", self.gateway_status, 1)
        self.create_timer(.05, self.publish_live)
        self.action = ActionServer(self, VisualGrasp, ENDPOINT, self.execute,
            goal_callback=self.admit, cancel_callback=self.cancel, callback_group=ReentrantCallbackGroup())

    def final_status(self, msg):
        row = json.loads(msg.data)
        if (row.get("backend"), row.get("engine_session"), row.get("sensor_origin")) != (
                self.engine, self.session, "sim_" + self.engine):
            self.final_time = 0
            return
        if row["source_stamp"] > self.last_stamp:
            self.final, self.last_stamp = row, row["source_stamp"]
            self.final_time = time.monotonic_ns()

    def gateway_status(self, msg):
        self.gateway = json.loads(msg.data)
        self.gateway_time = int(self.gateway["sample_monotonic"] * 1e9)

    def ready(self):
        stamp = min(self.final_time, self.gateway_time)
        return (0 <= time.monotonic_ns() - stamp <= 200_000_000
            and self.gateway.get("ready_for_command") is True and self.final.get("active") is False)

    def publish_live(self):
        self.warmed |= self.ready() and (self.run / "vision/preview-base.npz").is_file()
        save(self.run / "live.json", dict(session=self.session, origin="sim_" + self.engine,
             ready=self.warmed and self.ready() and self.command is None, gateway_ready=self.ready(), stamp=min(self.final_time, self.gateway_time)))

    def admit(self, request):
        deadline = time.monotonic() + 3
        while not self.ready() and time.monotonic() < deadline:
            time.sleep(.02)
        with self.guard:
            if (request.target_class not in WORDS or request.engine_session != self.session
                    or not request.command_id or self.command is not None or not self.ready()):
                return GoalResponse.REJECT
            try:
                with (self.run / "admission.json").open("x") as f:
                    json.dump(dict(command_id=request.command_id, target_class=request.target_class,
                                   engine_session=self.session), f)
            except FileExistsError:
                return GoalResponse.REJECT
            self.command = request.command_id
            return GoalResponse.ACCEPT

    def cancel(self, goal):
        with self.guard:
            if goal.request.command_id != self.command:
                return CancelResponse.REJECT
            (self.run / "cancel-requested").touch()
            return CancelResponse.ACCEPT

    def execute(self, goal):
        run = self.run
        details = {"engine_session": self.session, "sensor_origin": "sim_" + self.engine,
                   "ros_goal_id": bytes(goal.goal_id.uuid).hex(), "command_id": goal.request.command_id,
                   "target_class": goal.request.target_class}
        outcome, stopped = "SIMULATOR_INTERRUPTED", False
        child = None
        try:
            task = load(run / "controller-template.json")
            task["strategy"]["target_class"] = goal.request.target_class
            task["require_requested_class"] = True
            save(run / "controller.json", task)
            with (run / "trial.log").open("x") as log:
                child = subprocess.Popen([sys.executable, "-B", "-m",
                    "jetmax_sim_bridge.visual_grasp_controller", str(run)], stdout=log, stderr=log,
                    start_new_session=True)
                end = time.monotonic() + 280
                while child.poll() is None and time.monotonic() < end:
                    time.sleep(.05)
                if child.poll() is None:
                    (run / "cancel-requested").touch()
                    child.wait(timeout=12)
            if child.returncode:
                raise RuntimeError("controller_exit_" + str(child.returncode))
            result = load(run / "result.json")
            audit, counts, _ = assess(run, load(run / "scene.json"), self.identity, False, result)
            details.update(physical=result.get("physical", {}), released=result.get("released", False),
                accepted_phases={k:v for k,v in counts.items() if v}, fixed_wrist=audit["passed"],
                controller_outcome=result["outcome"], result_sha256=digest(run / "result.json"))
            if result.get("target_masks"):
                details["last_target_observation"] = result["target_masks"][-1].get("reason")
            if result.get("recovery"):
                details["recovery"] = result["recovery"]
            outcome = result["outcome"]
            if outcome == "GRASP_PASS" and not measured_success(result):
                outcome = "PHYSICAL_EVIDENCE_INCOMPLETE"
            # Require fresh, post-controller gateway and measured engine samples.
            fence = time.monotonic_ns()
            until = time.monotonic() + 6
            while time.monotonic() < until:
                if min(self.gateway_time, self.final_time) >= fence and self.ready():
                    stopped = True
                    break
                time.sleep(.025)
        except Exception as exc:
            details["error"] = str(exc)[:240]
        finally:
            stop(child)
        canceled = goal.is_cancel_requested
        if canceled and stopped:
            outcome = "TRIAL_CANCEL"
        details.update(outcome=outcome, stopped=stopped, final_sample=self.last_stamp)
        save(run / "terminal.json", details)
        details["evidence_refs"] = ["sim-" + digest(run / "terminal.json")]
        response = VisualGrasp.Result(command_id=goal.request.command_id, engine_session=self.session,
            stopped=stopped, outcome=outcome, evidence_json=json.dumps(details, allow_nan=False))
        if canceled and stopped:
            goal.canceled()
        elif outcome == "GRASP_PASS" and stopped:
            goal.succeed()
        else:
            goal.abort()
        return response


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("run", type=Path)
    parser.add_argument("engine")
    args = parser.parse_args()
    domain(args.engine)
    rclpy.init()
    node = GraspServer(args.run, args.engine)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
