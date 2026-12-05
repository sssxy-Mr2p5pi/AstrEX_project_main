"""Freeze the original receipt IDs and selection before any repaired-controller run."""
import argparse
import csv
import hashlib
import json
import math
from collections import Counter
from pathlib import Path


def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def read(path):
    return json.loads(path.read_text())


def indexed(path):
    with path.open() as stream:
        rows = list(csv.DictReader(stream, delimiter="\t"))
    result = {r["task"]: r for r in rows}
    if len(result) != len(rows):
        raise ValueError("duplicate task in " + str(path))
    return result


def audit(old, output):
    root = old / "ablation"
    manifest = read(root / "manifest.json")
    checkpoint = read(root / "checkpoint.json")
    cells = indexed(old / "ablation-cells.tsv")
    physics = indexed(old / "physical-telemetry.tsv")
    tasks = manifest["selection"]
    if not (len(tasks) == 996 and set(cells) == set(physics) == set(checkpoint["tasks"])
            == {t["task_id"] for t in tasks}):
        raise ValueError("incomplete original campaign")
    rows, selected = [], []
    for task in tasks:
        key = task["task_id"]
        c, p = cells[key], physics[key]
        terminal = old / c["receipt"]
        attempt = checkpoint["tasks"][key]["attempts"][-1]
        evidence = read(terminal)
        row = evidence["row"]
        path = terminal.parent / task["case"]["id"] / "result.json"
        actual = read(path)
        if (sha(terminal) != attempt["receipt_sha256"] or evidence["task_id"] != key
                or row["outcome"] != c["outcome"] or row["controller_outcome"] != actual["outcome"]
                or actual["arm_joints"] != ["arm_base", "arm_shoulder", "arm_elbow"]):
            raise ValueError(key)
        outcome = c["outcome"]
        diagnostic = (actual.get("details") or {}).get("diagnostic") or {}
        include = True
        if outcome == "stale_frame":
            reason = "camera_freshness"
        elif outcome == "PRELIFT_TARGET_NOT_VISIBLE":
            reason = diagnostic["reason"]
        elif outcome == "GRASP_EMPTY_OR_TOO_NARROW":
            include = c["positive"] == "True" or p["empty_truth"] != "measured_empty_closure"
            reason = "positive_with_contact_or_uncertain" if include else "negative_empty_independently_confirmed"
        elif outcome == "REQUIRES_BASE_REPOSITION":
            # Check the known *initial* angle and real specimen dimensions offline.
            # Do not classify the reason from the measured visual yaw alone.
            case = task["case"]
            xy = case["world_xy_m"]
            heading = math.atan2(xy[1], xy[0])
            relative = abs((math.radians(case["yaw_deg"]) - heading + math.pi/2) % math.pi-math.pi/2)
            L, W, _ = case["dimensions_m"]
            projected = L*math.sin(relative) + W*math.cos(relative)
            detail = actual["details"]
            limit = manifest["matrix"]["strategy"]["direct_grasp_yaw_limit_deg"]
            confirmed = (math.degrees(relative) > limit and projected > detail["critical_width_m"]-.006
                         and not int(c["descend"]) and abs(relative-detail["relative_yaw_rad"]) < math.radians(3))
            include = not confirmed
            reason = "geometry_refusal_uncertain" if include else "independent_fixed_wrist_limit"
        elif outcome == "GRASP_PASS":
            include = c["positive"] == "True" and (p["physical_readback_04s"] != "True" or c["C"] != "True")
            reason = "physical_or_run_disagreement" if include else "confirmed_lift_or_following_slip_fixture"
        else:
            reason = {"CONTROL_STAGE_FAILED":"control_using_measured_geometry", "UNREACHABLE_IK":"ik_from_visual_target",
                      "GRASP_SLIP_OR_DROP_AT_PRELIFT":"prelift_grasp_geometry_or_visual_decision",
                      "GRIPPER_HOLD_TIMEOUT":"perception_latency_not_excluded"}.get(outcome,"perception_not_excluded")
        rows.append(dict(task=key, include=include, reason=reason, outcome=outcome, diagnostic=diagnostic,
                         controller_detail=actual.get("details",{}).get("detail"), positive=c["positive"],
                         physical_prelift=p["prelift_truth"], empty_evidence=p["empty_truth"],
                         receipt=c["receipt"], receipt_sha256=attempt["receipt_sha256"], result_sha256=sha(path)))
        if include:
            selected.append(task)
    office = read(old/"office-v2/score.json")
    for row in office:
        row["result_sha256"] = sha(Path(row["source"])/"result.json")
    value = dict(schema="jetmax.perception.retest.v1", source=str(old.resolve()), original_manifest=checkpoint["manifest_sha256"],
                 total=len(rows), reasons=dict(Counter(r["reason"] for r in rows)), review=rows,
                 selection=selected, historical_office=office)
    with output.open("x") as stream:
        json.dump(value,stream,ensure_ascii=False,indent=1)
    print("reviewed",len(rows),"selected",len(selected),"historical",len(office),sha(output),value["reasons"])


if __name__ == "__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("old",type=Path)
    cli.add_argument("output",type=Path)
    args=cli.parse_args()
    audit(args.old,args.output)
