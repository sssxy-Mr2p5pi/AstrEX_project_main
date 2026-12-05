"""Start the bundled EX in an isolated simulation data directory."""
import argparse
import os
from pathlib import Path
import shutil
import signal
import threading
import time

from contract import DOMAINS, HERE, WORK, domain, load, save
import sys
sys.path.insert(0, str(WORK.parents[2] / "apps/AstrBotEX"))
from astrbot_ex.core.api_server import build_server
from astrbot_ex.core.decision.backends.structured import StructuredBackend
from sim_runtime import SimRuntime


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("run", type=Path)
    parser.add_argument("engine", choices=DOMAINS)
    args = parser.parse_args()
    run, engine = args.run, args.engine
    domain(engine)
    session = load(run / "engine_readback.json")
    session = session.get("engine_session") or session["isaac_session"]
    root = run / "ex-data"
    profile = root / "profiles/default"
    profile.mkdir(parents=True, exist_ok=True)
    owner = root / "plugins/control/jetmax_sim"
    shutil.copytree(HERE / "owner", owner, dirs_exist_ok=True)
    entry, = load(HERE / "catalog/registry.json")["actions"]
    save(owner / "config.json", dict(enabled=True, entry=entry, engine_session=session,
                                  ros2={"bindings": {"grasp": {"enabled": True}}}))
    save(profile / "environments.json", dict(selected_mode="ros2", ros2={"domain_id": DOMAINS[engine]}))
    os.environ["ASTRBOTEX_DATA_DIR"] = str(root)
    def runtime_factory(srv, path):
        return SimRuntime(srv, path, run, engine, session)
    runtime_factory.goal_lease_ms = SimRuntime.goal_lease_ms
    runtime_factory.owner_ids = SimRuntime.owner_ids
    server = build_server("127.0.0.1", 0, 40, jetmax_runtime_factory=runtime_factory)
    quit_event = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: quit_event.set())
    try:
        server.local_plugins.set_enabled("jetmax_sim", True)
        server.controller.change_mode("decision")
        server.controller.start()
        server.decision_service.backend = StructuredBackend()
        server.decision_service.set_mode("execute")
        # Connections are persistent. Reuse the stored binding on restart.
        if not (root / "trusted-route-created").exists():
            server.connections.create(dict(id="jetmax-sim-control", name="JetMax Simulation",
                type="zmq_client", enabled=True, config=dict(endpoint="tcp://127.0.0.1:8771",
                identity="jetmax-sim-ex", protocol_profile="astrbotex", channel="control",
                upper_robot_id="jetmax-sim", upper_route_refs=["jetmax-simulation"])))
            (root / "trusted-route-created").touch()
        print("Simulation EX ready", session, flush=True)
        quit_event.wait()
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
