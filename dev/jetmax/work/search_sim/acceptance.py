"""Run the eight reference scenes through the same trusted client."""
import argparse
import sqlite3
from contextlib import closing
from pathlib import Path

from contract import DOMAINS, HERE, WORDS, digest, load, save
from run import start


def verify(run):
    run = Path(run).resolve()
    info = load(run / "frontend.json")
    exe = info["execution"]
    fact = exe["physical"]
    native = load(run / "terminal.json")
    admission = load(run / "admission.json")
    db_path, = (run / "ex-data").rglob("segments.sqlite3")
    with closing(sqlite3.connect(db_path.as_uri() + "?mode=ro", uri=True)) as db:
        segments = db.execute("SELECT parent_id, segment_id, goal_id FROM segments").fetchall()
    if segments != [(fact["command_id"], "cycle", native["ros_goal_id"])]:
        raise ValueError("unexpected_native_goals")
    if not (exe["terminal_event_id"] == fact["event_id"] and len(exe["command_refs"]) == 1
            and fact["command_id"] == admission["command_id"] == native["command_id"]
            and info["assessment"]["physical"]["event_id"] == fact["event_id"]
            and info["first"]["execution_ref"] == info["duplicate"]["execution_ref"] == exe["execution_ref"]
            and fact["details"]["engine_session"] == native["engine_session"]
            and fact["details"]["evidence_refs"] == ["sim-" + digest(run / "terminal.json")]
            and fact["details"]["outcome"] == native["outcome"] and native["stopped"]
            and not fact["held_resources"] and fact["status"] in {"succeeded", "failed", "canceled"}
            and (fact["status"] == "succeeded") == (native["outcome"] == "GRASP_PASS")):
        raise ValueError("physical_ledger_mismatch")
    return dict(execution=exe["execution_ref"], event=exe["terminal_event_id"], command=fact["command_id"],
                ros_goal=native["ros_goal_id"], engine_session=native["engine_session"],
                status=fact["status"], outcome=native["outcome"], physical=native["physical"],
                released=native["released"], phases=native["accepted_phases"],
                goal_count=len(segments), evidence=fact["details"]["evidence_refs"][0], path=str(run))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("report", type=Path)
    parser.add_argument("--engines", nargs="+", choices=DOMAINS, default=list(DOMAINS))
    args = parser.parse_args()
    rows = load(args.report) if args.report.is_file() else []
    done = {(r["engine"], r["scene"]) for r in rows if r.get("event")}
    for engine in args.engines:
        for case in load(HERE / "config/eight-scenes.json")["cases"]:
            if (engine, case["id"]) in done:
                continue
            row = dict(engine=engine, scene=case["id"])
            try:
                run = start(engine, case["id"], "抓起桌上的" + WORDS[case["requested_class"]])
                row.update(verify(run))
            except Exception as exc:
                row["error"] = str(exc)[-1400:]
                rows.append(row)
                save(args.report, rows)
                raise
            rows.append(row)
            save(args.report, rows)
            print(engine, case["id"], row["status"], row["outcome"], flush=True)

if __name__ == "__main__":
    main()
