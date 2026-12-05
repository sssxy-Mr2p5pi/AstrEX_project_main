"""Trusted A.E.B. client for a single local AstrBot session."""
import argparse
import asyncio
from contextlib import closing
import json
from pathlib import Path
import sqlite3
import sys
import time

from contract import ACTION, WORK, load, save
sys.path.insert(0, str(WORK.parents[2] / "apps/adapters/astrbot/A.E.B"))
from astrbot_plugin_astrbotex_interaction.control_channel import ControlChannel
from astrbot_plugin_astrbotex_interaction.jetmax_client import JetMaxClient, RequestJournal, JetMaxError


def active_segment(run):
    log = run / "gateway/gateway.jsonl"
    if not log.exists():
        return None
    active = set()
    for line in log.read_bytes().splitlines(keepends=True):
        if not line.endswith(b"\n"):
            break
        event = json.loads(line)
        if event["event"] == "action_accepted":
            active.add(event["command_id"])
        elif event["event"] == "result":
            active.discard(event["command_id"])
    return next(iter(active), None)


def motion_receipt(run):
    db_path = run / "ex-data/execution/segments.sqlite3"
    with closing(sqlite3.connect(db_path.as_uri() + "?mode=ro", uri=True)) as db:
        goals = [row[0] for row in db.execute("SELECT goal_id FROM segments ORDER BY rowid")]
    with (run / "gateway/gateway.jsonl").open("rb") as stream:
        actions = [event["command_id"] for line in stream if line.endswith(b"\n")
                   and (event := json.loads(line))["event"] == "action_accepted"]
    return {"ros_goals": goals, "accepted_motion_commands": actions}


async def exercise(run, text, cancel=False, reconcile=False, record_motion=False):
    upper = ControlChannel(peer_id="jetmax-sim-ex", robot_id="jetmax-sim", bind_host="127.0.0.1", port=8771)
    await upper.start()
    journal = RequestJournal(run / "aeb.sqlite3")
    client = JetMaxClient(upper, peer_id="jetmax-sim-ex", robot_id="jetmax-sim",
                          route_ref="jetmax-simulation", journal=journal, enabled=True)
    caller = dict(caller_ref="fake-astrbot-session")
    try:
        end = time.monotonic() + 90
        cat = None
        while time.monotonic() < end:
            if upper.online_peers():
                try:
                    cat = await client.catalog_get(**caller)
                    if cat["execution_gate"] or reconcile:
                        break
                except JetMaxError:
                    pass
            await asyncio.sleep(.15)
        if not cat or not (cat["execution_gate"] or reconcile):
            raise RuntimeError(f"Simulation catalog unavailable: {cat}")
        if reconcile:
            before = load(run / "frontend.json")["execution"]
            after = await client.get(before["execution_ref"], **caller)
            for key in ("execution_ref", "terminal_event_id", "command_refs", "physical"):
                if before[key] != after[key]:
                    raise ValueError("restarted_ledger_mismatch:" + key)
            prior_motion = load(run / "motion-before-restart.json")
            current_motion = motion_receipt(run)
            if current_motion != prior_motion:
                raise ValueError("restarted_motion_mismatch")
            save(run / "motion-after-restart.json", current_motion)
            save(run / "reconciled.json", after)
            return {"execution": after}
        entry, = cat["actions"]
        if entry["action_id"] != ACTION:
            raise ValueError("unexpected_simulation_catalog")
        skill = await client.skill_get(entry["skill_ref"], cat["catalog_version"], **caller)
        args = ([dict(text=text)], cat["catalog_version"], cat["prompt_version"])
        rid = "grasp-" + run.parent.name
        first = await client.submit(*args, request_id=rid, **caller)
        replay = await client.submit(*args, request_id=rid, **caller)
        if first["execution_ref"] != replay["execution_ref"]:
            raise ValueError("idempotency_conflict")
        ref = first["execution_ref"]
        try:
            await client.get(ref, caller_ref="different-session")
        except JetMaxError as exc:
            if exc.code != "execution_unavailable":
                raise
        else:
            raise ValueError("foreign_caller_read_result")
        end = time.monotonic() + 315
        canceled = False
        while time.monotonic() < end:
            info = await client.get(ref, **caller)
            if info.get("terminal_event_id"):
                break
            if info["state"] in {"rejected", "wait_observation", "need_intent", "blocked", "unsupported", "recovery_review"}:
                save(run / "frontend.json", info)
                return info
            if cancel and not canceled and (segment := active_segment(run)):
                await client.cancel(ref, "cancel the simulated grasp", request_id="cancel-once", **caller)
                save(run / "cancel-sent.json", {"execution_ref": ref, "inflight_command": segment})
                canceled = True
            await asyncio.sleep(.2)
        if not info.get("terminal_event_id"):
            raise TimeoutError(f"Missing ledger terminal: {info}")
        physical = info["physical"]
        verdict = {"succeeded": "success", "failed": "failure", "canceled": "failure"}.get(physical["status"], "unknown")
        verdict_body = dict(execution_ref=ref, step_ref=info["current_step_ref"],
              terminal_event_id=info["terminal_event_id"], verdict=verdict, reason=physical["reason"] or physical["status"],
              evidence_refs=physical["details"].get("evidence_refs", []))
        try:
            await client.assess(verdict_body, caller_ref="different-session")
        except JetMaxError as exc:
            if exc.code != "execution_unavailable":
                raise
        else:
            raise ValueError("foreign_caller_assessed_execution")
        assessment = await client.assess(verdict_body, **caller)
        receipt = dict(text=text, skill=skill, first=first, duplicate=replay, execution=info, assessment=assessment)
        save(run / "frontend.json", receipt)
        if record_motion:
            save(run / "motion-before-restart.json", motion_receipt(run))
        return receipt
    finally:
        await client.close()
        journal.close()
        await upper.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("run", type=Path)
    parser.add_argument("text")
    parser.add_argument("--cancel", action="store_true")
    parser.add_argument("--reconcile", action="store_true")
    parser.add_argument("--record-motion", action="store_true")
    args = parser.parse_args()
    result = asyncio.run(exercise(args.run.resolve(), args.text, args.cancel, args.reconcile, args.record_motion))
    if "execution" not in result:
        raise SystemExit(str(result))
    info = result["execution"]
    print(info["execution_ref"], info["terminal_event_id"], info["physical"]["status"], info["physical"]["reason"])
