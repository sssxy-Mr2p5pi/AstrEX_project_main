from pathlib import Path
import time

from astrbot_ex.jetmax_language.live import LiveObservations
from astrbot_ex.jetmax_language.models import ObservationUnavailable, binding_result
from astrbot_ex.jetmax_language.registry import Registry
from astrbot_ex.jetmax_language.runtime import Runtime
from contract import ACTION, HERE, domain, load, step_class


from astrbot_ex.jetmax_language.step import JetMaxStep


class SimObservations(LiveObservations):
    def ready_reading(self, policy=None):
        # The gateway publishes at 10 Hz. Wait for a new sample before binding;
        # validation of this reading must inspect the latest sample without waiting.
        deadline = time.monotonic() + 2
        while True:
            sample = self.read(policy)
            try:
                self.check_source(sample, "sim_state", max_age_ms=100)
                return sample
            except ObservationUnavailable:
                if time.monotonic() >= deadline:
                    raise
                time.sleep(.01)


class SimStep(JetMaxStep):
    @classmethod
    def capture(cls, catalog, backend, observations, group, policy=None):
        reading = observations.ready_reading(policy)
        return cls(catalog, observations, backend, group, reading, backend.epoch)

    def binder_recheck(self, binding):
        # Only the requested class is bound. Each admission checks current engine
        # readiness. The controller obtains its own fresh RGB-D before motion.
        current = self.observations.ready_reading(self.reading.policy)
        if (current.session, current.generation) != (self.reading.session, self.reading.generation):
            raise ObservationUnavailable("simulation_source_changed")
        self.reading = current
        super().binder_recheck(binding)


class SimRuntime(Runtime):
    owner_ids = {"jetmax_sim"}
    step_type = SimStep
    goal_lease_ms = 300_000

    def __init__(self, server, data_root, run, engine, session):
        super().__init__(server, data_root)
        domain(engine)
        self.run, self.engine, self.session = Path(run), engine, session
        self.sensor_origin = "sim_" + engine
        self.observations = SimObservations(self.read_worldstate, expected_origin=self.sensor_origin)

    def read_worldstate(self):
        try:
            raw = load(self.run / "live.json")
        except FileNotFoundError:
            return None
        if raw["session"] != self.session or raw["origin"] != self.sensor_origin:
            raise ObservationUnavailable("simulation_source_changed")
        port = "sim_state"
        state = dict(source_epoch=self.session, sensor_origin=self.sensor_origin,
                     status="ok" if raw["ready"] else "unavailable", fresh_limit_ms=200)
        return dict(session=self.session, generation=1, images={},
                    received_monotonic_ns={port: raw["stamp"]}, snapshot={"sources": {port: state},
                    "conditions": {"fresh_sim_state": {"value": raw["ready"], "source": port}}})

    def catalog(self):
        registry = Registry.load(HERE / "catalog", [self.data_root / "plugins/control/jetmax_sim/plugin.json"])
        return registry.freeze(dict(sensor_origin=self.sensor_origin, engine_session=self.session, group="C"))

    def project(self, catalog, identity):
        projection = super().project(catalog, identity)
        try:
            if (self.run / "admission.json").exists():
                raise ObservationUnavailable("simulation_scene_already_used")
            self.observations.ready_reading()
        except ObservationUnavailable as exc:
            projection["execution_gate"] = False
            for entry in projection["actions"]:
                entry["readiness"]["permitted"] = False
                entry["readiness"]["blocked_reasons"].append(str(exc))
        return projection

    def bind_step(self, work, text):
        target = step_class(text)
        if not target:
            return binding_result(work.catalog, work.reading, "need_intent", "specify_one_supported_target_class")
        work.reading.policy.update(required_sources=["sim_state"], max_age_ms=200)
        return work.bind(text, structured_action={"action_id": ACTION, "params": {"target_class": target}})
