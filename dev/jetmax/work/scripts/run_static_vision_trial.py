#!/usr/bin/env python3
"""Coordinator-launched, static-base RGBD hover trial. No Isaac startup here."""
import argparse
import json
import time
import uuid
from pathlib import Path

import rclpy
from std_msgs.msg import String

from jetmax_core.static_vision import locate_cube, check_wrist
from jetmax_sim_bridge.client import GatewayClient
from jetmax_sim_bridge.core import RobotProfile
from jetmax_sim_bridge.static_vision_trial import (
    CASES, EXPECTED_GOALS, FrameTransport, VisionPlanner, IndependentTruthObserver,
    TrialRejected, run_sequence, goal_ids, audit_gateway, validate_stop_evidence, validate_run_records,
    verify_engine_identity, sha256, write_json,
)
from static_session import ARTIFACTS, scene_identity, validate_approval


ROOT = Path(__file__).resolve().parents[4]
CHECKOUT = Path('/home/sssxy/Projects/AstrEX_worktrees/jetmax-ros2-isaac')


class StaticVisionTrial(GatewayClient):
    def __init__(self, profile_path, config, run_dir, evidence_dir, context):
        super().__init__(str(profile_path))
        self.config = config
        self.events, self.commands = [], []
        self.scorer = IndependentTruthObserver(config, self.profile)
        self.evidence_dir = evidence_dir
        self.run_context, self.final_sample, self.final_received = context, None, -float('inf')
        self.truth_log = (evidence_dir / 'physical-observations.jsonl').open('x', buffering=1)
        self.create_subscription(String, '/jetmax_sim/physical_state', self.physical, 10)
        self.create_subscription(String, '/jetmax_sim/final_status', self.final_status, 10)
        self.frames = FrameTransport(run_dir, self.pump, config['capture_timeout_s'])

    def pump(self, duration=.02):
        rclpy.spin_once(self, timeout_sec=duration)

    def physical(self, msg):
        now = time.monotonic()
        try:
            data = json.loads(msg.data)
            if data.get('isaac_session') != self.run_context['isaac_session']:
                self.scorer._fail('truth_wrong_engine_session')
                return
            fresh = self.scorer.update(data, now)
            self.truth_log.write(json.dumps({'received_monotonic': now, 'fresh': fresh, 'data': data}, allow_nan=False) + '\n')
        except Exception as exc:
            self.scorer._fail('truth_callback:' + str(exc))

    def final_status(self, msg):
        try:
            data = json.loads(msg.data)
            if data.get('source_stamp', -1) > (self.final_sample or {}).get('source_stamp', -1):
                self.final_sample, self.final_received = data, time.monotonic()
        except (ValueError, TypeError):
            self.scorer._fail('final_status_invalid')

    def verify_engine(self):
        verify_engine_identity(self.final_sample, self.final_received, self.scorer.session,
            self.scorer.received, self.run_context['isaac_session'], self.profile,
            self.config['tolerances']['sample_age_s'], time.monotonic())

    def perform(self, op, phase, payload, references, tcp_point):
        if op != 'arm':
            raise TrialRejected('static_trial_arm_only')
        # Readiness does not use the independent truth subscriber.
        self.wait_ready(self.config['ready_timeout_s'])
        self.verify_engine()
        now = time.monotonic()
        if any(now-ref.get('effective_capture_monotonic', ref['capture_monotonic']) > self.config['vision']['max_age_s'] for ref in references):
            raise TrialRejected('stale_frame', 'at_command_dispatch')
        command_id = uuid.uuid4().hex
        record = {'kind': 'command', 'phase': phase, 'op': 'arm', 'command_id': command_id,
            'dispatch_monotonic': now, 'sensor_frames': references, 'planned_tcp_base_m': tcp_point, 'payload': payload}
        self.commands.append(record)
        self.events.append(record)
        outcome = self.execute(op, payload, command_id=command_id, timeout=self.config['command_timeout_s'])
        record.update(finished_monotonic=time.monotonic(), command=dict(self.current), outcome=outcome, actual_ros_goal_ids=goal_ids(outcome))
        write_json(self.evidence_dir / ('command-' + command_id + '.json'), record)
        result = outcome.get('result') or {}
        if result.get('status') != 'succeeded' or not record['actual_ros_goal_ids']:
            raise TrialRejected('control_stage_failed', json.dumps(outcome))
        record['verified_gateway_stop'] = validate_stop_evidence(outcome, command_id, self.config)
        if record['verified_gateway_stop']['data'].get('final_gate', {}).get('isaac_session') != self.run_context['isaac_session']:
            raise TrialRejected('stop_wrong_engine_session')
        write_json(self.evidence_dir / ('command-' + command_id + '.json'), record)

    def initial_observation(self):
        self.wait_ready(self.config['ready_timeout_s'])
        deadline = time.monotonic() + self.config['truth_timeout_s']
        while self.scorer.latest is None and time.monotonic() < deadline:
            self.pump()
        if self.scorer.latest is None:
            raise TrialRejected('truth_samples_missing')
        while self.final_sample is None and time.monotonic() < deadline:
            self.pump()
        self.verify_engine()

    def observe_stop(self):
        self.scorer.begin_stop(time.monotonic())
        deadline = time.monotonic() + self.config['truth_timeout_s']
        while time.monotonic() < deadline:
            self.pump()
            if self.scorer.stopped(time.monotonic()):
                return


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', required=True, type=Path)
    parser.add_argument('--case', required=True, choices=CASES)
    parser.add_argument('--config', type=Path, default=ROOT / 'dev/jetmax/work/config/ros_static_vision.json')
    parser.add_argument('--profile', type=Path, default=ROOT / 'dev/jetmax/work/config/robot_profile.json')
    args = parser.parse_args()
    if ROOT != CHECKOUT:
        raise SystemExit('Static trial requires the approved checkout')
    mount = json.loads((args.run_dir/'freeze.json').read_text())['rgbd_mount']
    context = validate_run_records(args.run_dir, args.case, scene_identity(mount), ARTIFACTS, validate_approval)
    config = json.loads(args.config.read_text())
    profile = RobotProfile.load(str(args.profile))
    if config.get('status') != 'FROZEN_BEFORE_RUN' or config.get('robot_config_hash') != profile.profile_hash:
        raise SystemExit('Static vision configuration/profile must be frozen before the run')
    if config.get('scope') != 'static_base_fixed_green_jaw_sensor_hover':
        raise SystemExit('Static vision scope mismatch')
    evidence_dir = args.run_dir / ('vision-trial-' + args.case + '-' + uuid.uuid4().hex[:10])
    evidence_dir.mkdir()
    started = time.monotonic()
    result = {'schema': 'jetmax.static_vision_trial.v1', 'case': args.case, 'status': 'FAIL',
        'started_monotonic': started, 'scope': config['scope'], 'config': config,
        'run_context': context,
        'source_hashes': {str(path): sha256(path) for path in (Path(__file__), args.config, args.profile)},
        'evidence_dir': str(evidence_dir), 'user_gate2': 'PENDING'}
    node = None
    reason, rejection_code = None, None
    rclpy.init()
    try:
        node = StaticVisionTrial(args.profile, config, args.run_dir, evidence_dir, context)
        node.initial_observation()
        planner = VisionPlanner(profile, config, locate_cube, check_wrist)
        run_sequence(args.case, planner, node.frames.capture, node.perform, evidence_dir, node.events)
    except Exception as exc:
        reason = str(exc)
        rejection_code = getattr(exc, 'code', str(exc).split(':', 1)[0])
    finally:
        if node is not None:
            try:
                node.observe_stop()
                estimates = [event['value'] for event in node.events if event['kind'] == 'sensor_estimate']
                result['independent_score'] = node.scorer.score(time.monotonic(), estimates,
                    positive=args.case in ('position_a', 'position_b'))
                result['gateway_audit'] = audit_gateway(args.run_dir / 'gateway/gateway.jsonl', started,
                    [command['command_id'] for command in node.commands])
                result['command_count'] = len(node.commands)
                result['command_ids'] = [command['command_id'] for command in node.commands]
                result['events'] = node.events
                result['actual_ros_goal_ids'] = result['gateway_audit']['actual_ros_goal_ids']
                result['actual_ros_goal_count'] = result['gateway_audit']['actual_ros_goal_count']
                result['expected_goal_count'] = EXPECTED_GOALS[args.case]
                negative = args.case not in ('position_a', 'position_b')
                rejection_ok = rejection_code in config['expected_rejections'].get(args.case, []) if negative else reason is None
                counts_ok = len(node.commands) == EXPECTED_GOALS[args.case] == result['actual_ros_goal_count']
                receipt_ids = sorted({goal for command in node.commands for goal in command.get('actual_ros_goal_ids', [])})
                counts_ok = counts_ok and receipt_ids == result['actual_ros_goal_ids']
                passed = (rejection_ok and counts_ok and result['independent_score']['passed']
                    and not result['gateway_audit']['unexpected_actions'])
                result['status'] = 'PASS' if passed else 'FAIL'
                result['expected_rejection_observed'] = bool(negative and rejection_ok)
                result['exact_goal_count_verified'] = counts_ok
            except Exception as exc:
                result['scoring_error'] = str(exc)
            node.truth_log.close()
            node.destroy_node()
        result.update(reason=reason, rejection_code=rejection_code, finished_monotonic=time.monotonic())
        if rclpy.ok():
            rclpy.shutdown()
        write_json(evidence_dir / 'result.json', result)
        print(json.dumps(result, indent=2, allow_nan=False))
    return 0 if result['status'] == 'PASS' else 1


if __name__ == '__main__':
    raise SystemExit(main())
