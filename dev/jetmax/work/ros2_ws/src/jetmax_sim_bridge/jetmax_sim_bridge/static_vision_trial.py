"""Sensor-only static hover planning and independent, observation-only scoring.

This module has no ROS import. The planner cannot access physical truth; the
observer cannot submit commands. Captured packets remain immutable evidence.
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
import time
import uuid
from pathlib import Path

import numpy as np

from jetmax_core import ArmGeometry, ArmLimits, JetMaxKinematics


CASES = ('position_a', 'position_b', 'no_depth', 'stale', 'wrist_occluded')
EXPECTED_GOALS = dict(position_a=2, position_b=2, no_depth=0, stale=0, wrist_occluded=1)


class TrialRejected(ValueError):
    def __init__(self, code, detail=''):
        self.code = code
        super().__init__(code + (': ' + detail if detail else ''))


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write_json(path, value):
    Path(path).write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')


def vector(value, count, label):
    if not isinstance(value, (list, tuple)) or len(value) != count:
        raise TrialRejected('invalid_' + label)
    values = [float(v) for v in value]
    if not all(math.isfinite(v) for v in values):
        raise TrialRejected('invalid_' + label)
    return values


class FrameTransport:
    """Request newly rendered, atomic NPZ packets without touching the scene."""
    def __init__(self, run_dir, pump, timeout_s=20., clock=time.monotonic, *, require_engine_identity=False):
        self.require_engine_identity = require_engine_identity
        self.directory = Path(run_dir) / 'vision'
        self.directory.mkdir(exist_ok=True)
        self.pump, self.timeout_s, self.clock = pump, timeout_s, clock
        self.previous_ids = {}
        self.burst_references = {}
        readback = Path(run_dir) / 'engine_readback.json'
        engine = json.loads(readback.read_text()) if readback.is_file() else {}
        self.engine_session = engine.get('engine_session')
        self.backend = engine.get('backend')
        # Isaac v5 readbacks predate the cross-engine fields. Explicit backend
        # identity wins; Gazebo/MuJoCo also carry isaac_session for compatibility.
        if self.backend is None and isinstance(engine.get('isaac_session'),str) and engine['isaac_session']:
            self.backend='isaac'
            self.engine_session=engine['isaac_session']

    def capture(self, camera):
        return self._receive(*self._request(camera))

    def capture_pair(self):
        pending = [self._request(camera) for camera in ('base', 'wrist')]
        return [self._receive(*request) for request in pending]

    def request_burst(self, camera, count):
        """Request 2–3 distinct rendered frames after one freshness barrier."""
        if camera not in ('base', 'wrist') or type(count) is not int or not 2 <= count <= 3:
            raise TrialRejected('invalid_capture_burst')
        if self.backend != 'isaac':
            raise TrialRejected('capture_burst_backend')
        request_id = uuid.uuid4().hex
        responses = [uuid.uuid4().hex for _ in range(count)]
        requested = self.clock()
        request = self.directory / ('request-' + request_id + '.json')
        temporary = request.with_suffix('.tmp')
        with temporary.open('x') as stream:
            json.dump(dict(request_id=request_id, camera=camera, response_ids=responses), stream)
        temporary.rename(request)
        for index, response in enumerate(responses):
            self.burst_references[response] = dict(burst_request_id=request_id,
                                                  burst_index=index, burst_count=count)
        return [(camera, response, requested) for response in responses]

    def response_ready(self, request):
        _, request_id, _ = request
        parent=self.burst_references.get(request_id,{}).get('burst_request_id',request_id)
        return ((self.directory/(request_id+'.npz')).is_file()
                or (self.directory/(request_id+'.error.json')).is_file()
                or (self.directory/(parent+'.error.json')).is_file())

    def capture_pair_burst(self, count=3):
        if self.backend != 'isaac':
            for _ in range(count):
                yield self.capture_pair()
            return
        base = self.request_burst('base', count)
        wrist = self.request_burst('wrist', count)
        # Consume and validate each pair on arrival, not after the oldest frame
        # has aged while the final frame renders. No cached frame is reused.
        for b, w in zip(base, wrist, strict=True):
            yield self._receive(*b), self._receive(*w)

    def _request(self, camera):
        if camera not in ('base', 'wrist'):
            raise TrialRejected('invalid_camera')
        request_id = uuid.uuid4().hex
        request = self.directory / ('request-' + request_id + '.json')
        temporary = request.with_suffix('.tmp')
        requested = self.clock()
        with temporary.open('x') as stream:
            json.dump({'request_id': request_id, 'camera': camera}, stream)
        temporary.rename(request)
        return camera, request_id, requested

    def _receive(self, camera, request_id, requested):
        response = self.directory / (request_id + '.npz')
        failure = self.directory / (request_id + '.error.json')
        deadline = requested + self.timeout_s
        while not response.exists():
            group=self.burst_references.get(request_id,{})
            parent_failure=self.directory/(group.get('burst_request_id',request_id)+'.error.json')
            if failure.is_file() or parent_failure.is_file():
                raise TrialRejected('capture_failed', (failure if failure.is_file() else parent_failure).read_text())
            if self.clock() >= deadline:
                raise TrialRejected('capture_timeout', camera + ':' + request_id)
            self.pump(.01)
        dequeued = self.clock()
        with np.load(response, allow_pickle=False) as data:
            required = {'rgb', 'K', 'base_from_optical', 'sim_time', 'frame_id', 'camera', 'capture_monotonic'}
            if not required.issubset(data.files):
                raise TrialRejected('invalid_packet_keys', str(sorted(required - set(data.files))))
            packet = {name: np.array(data[name], copy=True) for name in data.files}
        for name in ('sim_time', 'frame_id', 'camera', 'capture_monotonic'):
            if packet[name].shape != ():
                raise TrialRejected('invalid_packet_scalar', name)
            packet[name] = packet[name].item()
        if packet['camera'] != camera or type(packet['frame_id']) is not int:
            raise TrialRejected('invalid_packet_identity')
        capture = float(packet['capture_monotonic'])
        if not math.isfinite(capture) or capture < requested or capture > self.clock() + .02:
            raise TrialRejected('capture_not_fresh', camera)
        if not math.isfinite(float(packet['sim_time'])):
            raise TrialRejected('invalid_packet_time')
        if packet['frame_id'] <= self.previous_ids.get(camera, -1):
            raise TrialRejected('reused_frame', camera)
        self.previous_ids[camera] = packet['frame_id']
        packet['reference'] = {'path': str(response), 'sha256': sha256(response),
            'request_id': request_id, 'requested_monotonic': requested,
            'capture_monotonic': capture, 'dequeued_monotonic': dequeued, 'received_monotonic': self.clock(),
            'sim_time': packet['sim_time'],
            'frame_id': packet['frame_id'], 'camera': camera}
        packet['reference'].update(self.burst_references.pop(request_id, {}))
        if self.require_engine_identity or self.backend in ('gazebo', 'mujoco'):
            if self.backend not in ('isaac', 'gazebo', 'mujoco'):
                raise TrialRejected('camera_engine_identity')
            identity = {'backend': self.backend, 'sensor_origin': 'sim_' + self.backend,
                        'engine_session': self.engine_session}
            if not self.engine_session or any(key not in packet or packet[key].shape != ()
                                              or packet[key].item() != value for key, value in identity.items()):
                raise TrialRejected('camera_engine_identity')
            packet['reference'].update(identity)
        return packet


def inject_fault(packet, fault, config, evidence_dir):
    """Change a copy after capture; preserve raw NPZ and explicit provenance."""
    effective = copy.deepcopy(packet)
    if fault == 'no_depth':
        effective['depth'] = np.full(effective['rgb'].shape[:2], np.nan, dtype=np.float32)
        change = {'depth': 'all values replaced with NaN after capture'}
    elif fault == 'stale':
        delta = max(1., config['vision']['max_age_s'] * 4.)
        effective['capture_monotonic'] -= delta
        change = {'capture_monotonic_subtract_s': delta}
    elif fault == 'wrist_occluded':
        effective['rgb'] = np.zeros_like(effective['rgb'])
        change = {'rgb': 'all pixels replaced with black after capture'}
    else:
        raise TrialRejected('unknown_injected_fault')
    stem = 'injection-' + packet['reference']['request_id']
    effective_path = Path(evidence_dir) / (stem + '.npz')
    np.savez_compressed(effective_path, **{k: v for k, v in effective.items() if k != 'reference'})
    provenance = {'schema': 'jetmax.vision_injection.v1', 'kind': 'test_input_injection_after_capture',
        'fault': fault, 'source': packet['reference'], 'change': change,
        'effective_packet': str(effective_path), 'effective_sha256': sha256(effective_path)}
    provenance_path = Path(evidence_dir) / (stem + '.json')
    write_json(provenance_path, provenance)
    effective['reference'] = {**packet['reference'], 'effective_capture_monotonic': effective['capture_monotonic'],
        'injection': str(provenance_path), 'effective_packet': str(effective_path),
        'effective_sha256': provenance['effective_sha256']}
    return effective


class VisionPlanner:
    """Only calibration, RGBD, fixed fixtures and kinematics enter this object."""
    def __init__(self, profile, config, locate_cube, check_wrist, clock=time.monotonic):
        self.profile = profile
        # Scene-start object cases and scoring truth must never enter planning.
        keys = ('vision', 'pregrasp_offset_m', 'hover_offset_m', 'tool_yaw_rad',
                'static_objects_base', 'object_id')
        self.config = {key: copy.deepcopy(config[key]) for key in keys}
        self.locate_cube, self.check_wrist, self.clock = locate_cube, check_wrist, clock
        names = profile.arm_joint_names[:3]
        self.ik = JetMaxKinematics(ArmGeometry(**profile.raw['arm_geometry']),
            ArmLimits(tuple(profile.joint_limits[n].lower for n in names),
                      tuple(profile.joint_limits[n].upper for n in names)))

    def observation_config(self, packet, depth):
        cfg = copy.deepcopy(self.config['vision'])
        stamp = float(packet['capture_monotonic'])
        cfg['observation'] = {'now_s': self.clock(), 'rgb_stamp_s': stamp}
        if depth:
            cfg['observation'].update(depth_stamp_s=stamp, pose_stamp_s=stamp)
        return cfg

    def locate(self, packet):
        if packet['camera'] != 'base':
            raise TrialRejected('base_camera_required')
        if 'depth' not in packet:
            raise TrialRejected('missing_depth')
        return self.locate_cube(packet['rgb'], packet['depth'], packet['K'],
                                packet['base_from_optical'], self.observation_config(packet, True))

    def confirm(self, packet):
        if packet['camera'] != 'wrist':
            raise TrialRejected('wrist_camera_required')
        result = self.check_wrist(packet['rgb'], self.observation_config(packet, False))
        if result.get('accepted') is not True:
            raise TrialRejected('wrist_not_accepted')
        return result

    def assert_fresh(self, packets):
        for packet in packets:
            age = self.clock() - float(packet['capture_monotonic'])
            if age < -.02:
                raise TrialRejected('future_frame')
            if age > self.config['vision']['max_age_s']:
                raise TrialRejected('stale_frame', packet['camera'])

    def arm_payload(self, estimate, phase):
        if phase not in ('pregrasp', 'hover'):
            raise TrialRejected('invalid_phase')
        center = vector(estimate['center_base_m'], 3, 'sensor_center')
        offset = vector(self.config[phase + '_offset_m'], 3, 'waypoint_offset')
        point = [a + b for a, b in zip(center, offset)]
        local = [a - b for a, b in zip(point, self.profile.raw['arm_mount']['xyz_m'])]
        q = self.ik.inverse(local)
        targets = dict(zip(self.profile.arm_joint_names[:3], q))
        targets['tool_yaw'] = self.config['tool_yaw_rad'] - q[0]
        limit = self.profile.joint_limits['tool_yaw']
        if not limit.lower <= targets['tool_yaw'] <= limit.upper:
            raise TrialRejected('tool_yaw_limit')
        objects = copy.deepcopy(self.config['static_objects_base'])
        yaw = float(estimate.get('top_yaw_rad', 0.))
        if not math.isfinite(yaw):
            raise TrialRejected('invalid_sensor_yaw')
        objects.append({'id': self.config['object_id'], 'shape': 'box',
            'dimensions': [self.config['vision']['cube_size_m']] * 3,
            'position': center, 'orientation': [0., 0., math.sin(yaw/2), math.cos(yaw/2)]})
        scene = {'objects': objects, 'attached': [{'id': self.config['object_id'], 'remove': True}],
            'allow_contacts': [{'object_id': self.config['object_id'],
                'links': self.profile.raw['gripper_touch_links'], 'allowed': False}],
            'support_contacts': [{'object_id': a, 'support_id': b, 'allowed': b == 'table'}
                for a, b in self.profile.raw['allowed_support_contacts']]}
        return {'joint_targets': targets, 'scene': scene}, point


def goal_ids(outcome):
    """Only count UUIDs actually reported by the gateway/action transport."""
    values = []
    for row in [outcome.get('ack'), outcome.get('result'), *outcome.get('feedback', [])]:
        if isinstance(row, dict) and row.get('ros_goal_uuid') is not None:
            value = row['ros_goal_uuid']
            values.append(json.dumps(value, sort_keys=True) if not isinstance(value, str) else value)
    return sorted(set(values))


def audit_gateway(path, started_monotonic, command_ids):
    """Count accepted actions from the gateway ledger, including unexpected IDs."""
    path = Path(path)
    if not path.is_file():
        raise TrialRejected('gateway_ledger_missing')
    rows = [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
    accepted = [row for row in rows if row.get('event') == 'action_accepted'
                and row.get('monotonic', -math.inf) >= started_monotonic]
    ids = sorted({row['ros_goal_uuid'] for row in accepted})
    unexpected = [row for row in accepted if row.get('command_id') not in command_ids]
    return {'path': str(path), 'sha256': sha256(path), 'actual_ros_goal_ids': ids,
            'actual_ros_goal_count': len(ids), 'accepted_actions': accepted,
            'unexpected_actions': unexpected}


def validate_run_records(run_dir, case, scene_hash, artifacts, approval_validator):
    run_dir = Path(run_dir).resolve()
    if run_dir.parent != Path(artifacts).resolve():
        raise TrialRejected('run_outside_static_artifacts')
    record = json.loads((run_dir / 'run.json').read_text())
    freeze = json.loads((run_dir / 'freeze.json').read_text())
    if (record.get('mode') != 'control' or record.get('scene') != 'jetmax_static_vision'
            or record.get('case') != case or freeze.get('case') != case
            or record.get('scene_sha256') != scene_hash or freeze.get('scene_sha256') != scene_hash
            or record.get('gripper_actuation') is not False or record.get('chassis_actuation') is not False):
        raise TrialRejected('static_run_mismatch')
    approval = approval_validator(freeze.get('approval_file'), scene_hash)
    engine = json.loads((run_dir / 'engine_readback.json').read_text())
    session = engine.get('isaac_session')
    if not isinstance(session, str) or not session:
        raise TrialRejected('engine_session_missing')
    return {'isaac_session': session, 'scene_sha256': scene_hash, 'approval_file': str(approval),
            'run_dir': str(run_dir), 'record_hashes': {name: sha256(run_dir / name)
                for name in ('run.json', 'freeze.json', 'engine_readback.json')}}


def validate_stop_evidence(outcome, command_id, config):
    result = outcome.get('result') or {}
    evidence = result.get('stop_evidence') or {}
    if not evidence.get('stopped') or evidence.get('command_id') != command_id:
        raise TrialRejected('gateway_stop_not_proven')
    path = Path(evidence.get('reference', ''))
    if not path.is_file():
        raise TrialRejected('gateway_stop_reference_missing')
    data = json.loads(path.read_text())
    if data.get('command_id') != command_id or data.get('stopped') is not True:
        raise TrialRejected('gateway_stop_identity')
    if data.get('window_seconds', 0) < config['tolerances']['stop_window_s']:
        raise TrialRejected('gateway_stop_window')
    rates = data.get('dq', {})
    if not rates or any(not math.isfinite(float(v)) or abs(v) > config['tolerances']['joint_stop_rad_s'] for v in rates.values()):
        raise TrialRejected('gateway_stop_velocity')
    return {'path': str(path), 'sha256': sha256(path), 'data': data}


def verify_engine_identity(final_sample, final_received, physical_session, physical_received,
                           expected_session, profile, sample_age_s, now):
    data = final_sample or {}
    if (data.get('isaac_session') != expected_session or physical_session != expected_session
            or now-final_received > profile.state_age or now-physical_received > sample_age_s
            or not data.get('control_enabled') or data.get('robot_config_hash') != profile.profile_hash):
        raise TrialRejected('engine_identity_or_freshness')


def run_sequence(case, planner, capture, perform, evidence_dir, events):
    """Arm stages only. No base, jaw, object setters or physical-truth handle."""
    if case not in CASES:
        raise TrialRejected('unknown_case')
    base = capture('base')
    if case in ('no_depth', 'stale'):
        base = inject_fault(base, case, planner.config, evidence_dir)
    events.append({'kind': 'sensor_frame', 'phase': 'initial', 'reference': base['reference']})
    estimate = planner.locate(base)
    events.append({'kind': 'sensor_estimate', 'phase': 'pregrasp', 'value': estimate, 'frame': base['reference']})
    payload, point = planner.arm_payload(estimate, 'pregrasp')
    planner.assert_fresh([base])
    perform('arm', 'pregrasp', payload, [base['reference']], point)
    # Reacquire RGBD after arm motion. Old captures never authorize final motion.
    final_base = capture('base')
    events.append({'kind': 'sensor_frame', 'phase': 'final', 'reference': final_base['reference']})
    final_estimate = planner.locate(final_base)
    events.append({'kind': 'sensor_estimate', 'phase': 'hover', 'value': final_estimate, 'frame': final_base['reference']})
    wrist = capture('wrist')
    if case == 'wrist_occluded':
        wrist = inject_fault(wrist, case, planner.config, evidence_dir)
    events.append({'kind': 'sensor_frame', 'phase': 'confirmation', 'reference': wrist['reference']})
    confirmation = planner.confirm(wrist)
    events.append({'kind': 'wrist_confirmation', 'value': confirmation, 'frame': wrist['reference']})
    payload, point = planner.arm_payload(final_estimate, 'hover')
    planner.assert_fresh([final_base, wrist])
    perform('arm', 'hover', payload, [final_base['reference'], wrist['reference']], point)
    return {'initial_estimate': estimate, 'final_estimate': final_estimate, 'wrist': confirmation}


class IndependentTruthObserver:
    """Scores engine samples only. Never provides target coordinates to planning."""
    def __init__(self, config, profile):
        self.config, self.profile = config, profile
        self.t = config['tolerances']
        self.samples, self.errors = [], []
        self.latest = self.baseline = None
        self.session, self.received, self.stamp = None, -math.inf, -math.inf
        self.stop_begin = self.stop_stamp = self.still_since = self.still_stamp = None
        self.maxima = dict(base_translation_m=0., base_yaw_rad=0., jaw_rad=0., pad_spacing_m=0.,
            cube_translation_m=0., cube_rotation_rad=0., joint_speed_rad_s=0.)
        self.contacts = []

    def _fail(self, reason):
        if reason not in self.errors:
            self.errors.append(reason)

    def update(self, row, now):
        try:
            return self._update(row, now)
        except (ValueError, KeyError, TypeError, OverflowError) as exc:
            self._fail('truth_invalid:' + str(exc))
            return False

    def _update(self, row, now):
        if row.get('schema') != 'jetmax.physical.v1' or not row.get('isaac_session'):
            raise TrialRejected('truth_schema')
        if self.session is not None and self.session != row['isaac_session']:
            raise TrialRejected('truth_process_restart')
        stamp = float(row['source_stamp'])
        if not math.isfinite(stamp) or stamp < self.stamp:
            raise TrialRejected('truth_stamp_reversed')
        if stamp == self.stamp:
            return False
        obj = row['object']
        if obj.get('id') != self.config['object_id']:
            raise TrialRejected('truth_object_id')
        base = vector(row['base_pose'], 3, 'truth_base')
        center = vector(obj['position'], 3, 'truth_center')
        tcp = vector(row['tcp_world'], 3, 'truth_tcp')
        quaternion = vector(obj['quaternion'], 4, 'truth_quaternion')
        norm = math.sqrt(sum(x*x for x in quaternion))
        if not .99 < norm < 1.01:
            raise TrialRejected('truth_quaternion_norm')
        quaternion = [x / norm for x in quaternion]
        positions, rates = row['joint_positions'], row['joint_velocities']
        names = self.profile.arm_joint_names + self.profile.gripper_joint_names
        for name in names:
            if not math.isfinite(float(positions[name])) or not math.isfinite(float(rates[name])):
                raise TrialRejected('truth_joint')
        jaw = positions[self.profile.gripper_joint_names[0]]
        spacing = float(row['pad_spacing_m'])
        if not math.isfinite(spacing) or spacing <= 0:
            raise TrialRejected('truth_pad_spacing')
        speed = max(abs(float(rates[name])) for name in names)
        sample = {'received_monotonic': now, 'source_stamp': stamp, 'base': base,
            'cube': center, 'cube_quaternion': quaternion, 'tcp': tcp,
            'jaw': jaw, 'pad_spacing_m': spacing, 'joint_positions': copy.deepcopy(positions),
            'joint_velocities': copy.deepcopy(rates), 'max_joint_speed_rad_s': speed}
        if self.latest is not None and now - self.received > self.t['sample_age_s']:
            self._fail('truth_sample_gap')
            self.still_since = self.still_stamp = None
        if self.baseline is None:
            self.baseline = copy.deepcopy(sample)
        first = self.baseline
        yaw = abs(math.atan2(math.sin(base[2]-first['base'][2]), math.cos(base[2]-first['base'][2])))
        rotation = 2. * math.acos(min(1., abs(sum(a*b for a,b in zip(quaternion, first['cube_quaternion'])))))
        measurements = {'base_translation_m': math.dist(base[:2], first['base'][:2]),
            'base_yaw_rad': yaw, 'jaw_rad': abs(jaw-first['jaw']),
            'pad_spacing_m': abs(spacing-first['pad_spacing_m']),
            'cube_translation_m': math.dist(center, first['cube']),
            'cube_rotation_rad': rotation, 'joint_speed_rad_s': speed}
        for key, value in measurements.items():
            self.maxima[key] = max(self.maxima[key], value)
        # Only object/table support is expected. Any object/robot contact fails hover.
        for contact in row.get('contacts', []):
            bodies = [str(contact.get('body0', '')), str(contact.get('body1', ''))]
            if any('gripper' in body or '/Robot/' in body for body in bodies):
                self.contacts.append({'source_stamp': stamp, 'contact': contact})
                self._fail('object_robot_contact')
        if self.stop_begin is not None and stamp > self.stop_stamp:
            if speed <= self.t['joint_stop_rad_s']:
                if self.still_since is None:
                    self.still_since, self.still_stamp = now, stamp
            else:
                self.still_since = self.still_stamp = None
        self.session, self.received, self.stamp = row['isaac_session'], now, stamp
        self.latest = sample
        self.samples.append(sample)
        return True

    def begin_stop(self, now):
        self.stop_begin, self.stop_stamp = now, self.stamp
        self.still_since = self.still_stamp = None

    def stopped(self, now):
        return (self.latest is not None and now-self.received <= self.t['sample_age_s']
            and self.still_since is not None and now-self.still_since >= self.t['stop_window_s']
            and self.stamp-self.still_stamp >= self.t['stop_window_s'])

    def _world_point(self, base_point):
        # Used only for scoring; the planner never calls this function.
        x, y, yaw = self.baseline['base']
        c, s = math.cos(yaw), math.sin(yaw)
        return [x+c*base_point[0]-s*base_point[1], y+s*base_point[0]+c*base_point[1],
                self.config['root_height_m']+base_point[2]]

    def score(self, now, estimates, positive):
        if self.latest is None:
            self._fail('truth_samples_missing')
            return {'passed': False, 'errors': self.errors, 'samples': 0}
        if now-self.received > self.t['sample_age_s']:
            self._fail('truth_feedback_stale')
        limits = {'base_translation_m': 'base_translation_m', 'base_yaw_rad': 'base_yaw_rad',
            'pad_spacing_m': 'pad_spacing_drift_m',
            'jaw_rad': 'jaw_motion_rad', 'cube_translation_m': 'cube_motion_m',
            'cube_rotation_rad': 'cube_rotation_rad'}
        for metric, limit in limits.items():
            if self.maxima[metric] > self.t[limit]:
                self._fail(metric + '_exceeded')
        if not self.stopped(now):
            self._fail('independent_stop_window_not_proven')
        target_errors = [math.dist(self._world_point(e['center_base_m']), self.baseline['cube']) for e in estimates]
        if target_errors and max(target_errors) > self.t['target_error_m']:
            self._fail('target_error_exceeded')
        tcp_error = None
        if positive:
            desired = [a+b for a,b in zip(self.latest['cube'], self.config['hover_offset_m'])]
            tcp_error = math.dist(self.latest['tcp'], desired)
            if tcp_error > self.t['tcp_error_m']:
                self._fail('tcp_error_exceeded')
        return {'passed': not self.errors, 'errors': list(self.errors), 'samples': len(self.samples),
            'source': 'independent_engine_physical_state_no_planner_access',
            'isaac_session': self.session, 'first_source_stamp': self.samples[0]['source_stamp'],
            'last_source_stamp': self.stamp, 'maxima': dict(self.maxima),
            'target_errors_m': target_errors, 'tcp_hover_error_m': tcp_error,
            'stop': {'passed': self.stopped(now), 'required_s': self.t['stop_window_s'],
                'wall_duration_s': None if self.still_since is None else now-self.still_since,
                'source_duration_s': None if self.still_stamp is None else self.stamp-self.still_stamp},
            'object_robot_contacts': list(self.contacts)}

