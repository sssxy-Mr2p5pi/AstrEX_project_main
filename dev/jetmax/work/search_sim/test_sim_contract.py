import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from contract import DOMAINS, WORK, domain, measured_success, step_class

sys.path.insert(0, str(WORK.parents[2] / "apps/AstrBotEX"))
from astrbot_ex.jetmax_language.models import ObservationUnavailable
from sim_runtime import SimRuntime


@pytest.mark.parametrize("engine", DOMAINS)
def test_isolated_domain(engine, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(DOMAINS[engine]))
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("JETMAX_SIM_BACKEND", engine)
    domain(engine)
    monkeypatch.setenv("ROS_DOMAIN_ID", "87")
    with pytest.raises(ValueError, match="domain_mismatch"):
        domain(engine)


@pytest.mark.parametrize("origin,session", [("real", "same"), ("sim_isaac", "same"), ("sim_mujoco", "old")])
def test_readback_must_match_engine_and_session(tmp_path, origin, session):
    (tmp_path / "live.json").write_text(json.dumps(dict(origin=origin, session=session, ready=True, stamp=100)))
    instance = SimpleNamespace(run=tmp_path, sensor_origin="sim_mujoco", session="same")
    with pytest.raises(ObservationUnavailable, match="source_changed"):
        SimRuntime.read_worldstate(instance)


def test_success_requires_release_and_measured_lift():
    lift = dict(contacts=["left", "right"], lift_m=.04, relative_slip_m=.02, hold_s=.5)
    result = dict(outcome="GRASP_PASS", released=True, physical={"lift": lift})
    assert measured_success(result)
    for field, value in (("contacts", ["left"]), ("lift_m", float("inf")), ("lift_m", .039),
                         ("hold_s", .49), ("relative_slip_m", .021)):
        assert not measured_success({**result, "physical": {"lift": {**lift, field: value}}})
    assert not measured_success({**result, "released": False})


def test_binder_uses_caller_class():
    assert step_class("抓起桌上的杯子") == "cup"
    assert step_class("抓取纸盒。") == "carton"
    assert step_class("抓取杯子和瓶子") is None

