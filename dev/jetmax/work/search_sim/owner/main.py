"""EX action owner for one scoped simulated grasp."""
import json
import threading
import time

from jetmax_sim_interfaces.action import VisualGrasp
from astrbot_ex.core.actions.ledger import StopEvidence
from astrbot_ex.jetmax_language.owners import port_facts, send_segment


class Plugin:
    def __init__(self, context):
        self.context = context
        self.handle = context.ros.action_client("grasp")
        self.lock = threading.RLock()
        self.job = None
        self.ref = None
        self.thread = None
        self.canceling = False

    def jetmax_port_facts(self, action_id):
        return self.jetmax_port_facts_for_entry(self.context.config["entry"])

    def jetmax_port_facts_for_entry(self, entry):
        return port_facts(self.context, entry, self.context.config.get("enabled"), {"grasp": self.handle})

    def on_action_command(self, raw):
        command = raw.to_dict() if hasattr(raw, "to_dict") else raw
        with self.lock:
            if self.job is not None or command["action_id"] != "jetmax_sim.grasp.v1":
                return {"status": "rejected", "reason": "simulation_owner_unavailable"}
            self.context.jetmax_execution(command)
            self.job = command
            self.canceling = False
        return "accepted"

    def on_worker_step(self):
        with self.lock:
            if self.job and self.thread is None:
                self.thread = threading.Thread(target=self.run, args=(self.job,), daemon=True)
                self.thread.start()

    def run(self, command):
        cid = command["command_id"]
        session = self.context.config["engine_session"]
        status, outcome, details, proof = "unknown", "missing_simulator_terminal", {}, None
        try:
            self.context.actions.report(cid, "running").result(timeout=2)
            deadline = time.monotonic_ns() + command["lease_ms"] * 1_000_000
            with self.lock:
                if self.canceling:
                    proof = StopEvidence(cid, True, "simulation_owner", "never_sent")
                    status, outcome = "canceled", "canceled_before_send"
                    return
                goal = VisualGrasp.Goal(command_id=cid, engine_session=session, **command["params"])
                self.ref = send_segment(self.context, self.handle, cid, "grasp", "cycle", goal, deadline)
                ref = self.ref
            while time.monotonic_ns() < deadline:
                snap = ref.snapshot()
                if snap["state"] == snap["durable_outcome"] and snap["done"]:
                    result = ref.result()
                    if result and result.command_id == cid and result.engine_session == session:
                        details = json.loads(result.evidence_json)
                        outcome = result.outcome
                        if result.stopped and details.get("ros_goal_id") == ref.goal_id:
                            proof = StopEvidence(cid, True, "simulation_gateway", ref.goal_id)
                            status = {"canceled": "canceled", "aborted": "failed",
                                      "succeeded": "succeeded"}.get(snap["state"], "unknown")
                            if status == "succeeded" and outcome != "GRASP_PASS":
                                status = "failed"
                    break
                if snap["done"] and snap["state"] in {"unknown", "expired", "unavailable"}:
                    break
                time.sleep(.025)
            else:
                ref.cancel()
        except Exception as exc:
            details = {"cause": str(exc)[:200]}
        finally:
            try:
                self.context.actions.report(cid, status, reason_code=outcome[:100], details=details,
                    stop_evidence=proof if status in ("failed", "canceled") else None).result(timeout=3)
            finally:
                with self.lock:
                    self.job = self.ref = self.thread = None

    def on_action_cancel(self, command_id, reason):
        with self.lock:
            if self.job and self.job["command_id"] == command_id:
                self.canceling = True
                if self.ref:
                    self.ref.cancel()
                return True
        return False

    def on_runtime_stop(self, reason="runtime_stop"):
        with self.lock:
            if self.job:
                self.on_action_cancel(self.job["command_id"], reason)

    on_unload = on_runtime_stop
