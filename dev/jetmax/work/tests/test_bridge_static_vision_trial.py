"""ROS-free visual sequence, immutable packet, ID audit and truth-score checks."""
import copy
import importlib.util
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

WORK = Path(__file__).resolve().parents[1]
SOURCE = Path(os.environ.get('JETMAX_SOURCE_WORK', str(WORK)))
sys.path[:0] = [str(SOURCE / 'python'), str(SOURCE / 'ros2_ws/src/jetmax_sim_bridge'), str(WORK / 'tests')]
import jetmax_core
jetmax_core.__path__.insert(0, str(WORK / 'python/jetmax_core'))
from jetmax_core.static_vision import locate_cube, check_wrist
from jetmax_sim_bridge.core import RobotProfile
from test_core_static_vision import scene, wrist_image

spec = importlib.util.spec_from_file_location('static_trial_subject',
    WORK / 'ros2_ws/src/jetmax_sim_bridge/jetmax_sim_bridge/static_vision_trial.py')
trial = importlib.util.module_from_spec(spec)
spec.loader.exec_module(trial)


def config():
    return {'object_id': 'red_cube', 'root_height_m': .005, 'tool_yaw_rad': 0.,
        'pregrasp_offset_m': [0., 0., .060], 'hover_offset_m': [0., 0., .035],
        'static_objects_base': [{'id': 'table', 'shape': 'box', 'dimensions': [.25, .46, .15],
            'position': [.33, 0., .070], 'orientation': [0., 0., 0., 1.]}],
        'vision': {'cube_size_m': .03, 'table_top_base_m': .145, 'max_age_s': .25,
            'max_stamp_skew_s': .02, 'roi_xyxy': [.05, .05, .95, .95], 'finger_mode': 'fiducials'},
        'tolerances': {'sample_age_s': .2, 'target_error_m': .01, 'tcp_error_m': .012,
            'base_translation_m': .001, 'base_yaw_rad': .005, 'jaw_motion_rad': .002,
            'pad_spacing_drift_m': .001, 'cube_motion_m': .002, 'cube_rotation_rad': .03,
            'stop_window_s': .5, 'joint_stop_rad_s': .02}}


class SequenceTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.directory = Path(self.tmp.name)
        self.profile = RobotProfile.load(str(SOURCE / 'config/robot_profile.json'))
        self.cfg = config()
        self.now = 10.
        self.center = [.255, -.045, .16]
        self.index = 0
        self.commands, self.events, self.raw = [], [], []
        self.planner = trial.VisionPlanner(self.profile, self.cfg, locate_cube, check_wrist, lambda: self.now)

    def tearDown(self):
        self.tmp.cleanup()

    def capture(self, camera):
        self.index += 1
        rgb, depth, K, pose = scene(center=self.center)
        if camera == 'wrist':
            rgb = wrist_image()
        packet = dict(rgb=rgb, depth=depth, K=K, base_from_optical=pose, sim_time=float(self.index),
            frame_id=self.index, camera=camera, capture_monotonic=self.now-.01)
        path = self.directory / (str(self.index)+'.npz')
        np.savez_compressed(path, **packet)
        packet['reference'] = {'path': str(path), 'request_id': str(self.index), 'frame_id': self.index,
            'capture_monotonic': packet['capture_monotonic'], 'camera': camera, 'sha256': trial.sha256(path)}
        self.raw.append(packet['reference'])
        return packet

    def perform(self, op, phase, payload, references, point):
        self.commands.append(dict(phase=phase, op=op, payload=payload, references=references, point=point))
        self.now += .1

    def run_case(self, case):
        return trial.run_sequence(case, self.planner, self.capture, self.perform, self.directory, self.events)

    def test_two_positions_use_fresh_images_and_exactly_two_arm_commands(self):
        previous = None
        for case, center in [('position_a', [.255, -.045, .16]), ('position_b', [.268, -.065, .16])]:
            self.center, self.commands, self.events = center, [], []
            result = self.run_case(case)
            self.assertEqual([r['phase'] for r in self.commands], ['pregrasp', 'hover'])
            self.assertEqual([r['op'] for r in self.commands], ['arm', 'arm'])
            self.assertEqual([len(r['references']) for r in self.commands], [1, 2])
            for command in self.commands:
                payload = command['payload']
                self.assertEqual(set(payload['joint_targets']), set(self.profile.arm_joint_names))
                self.assertFalse(payload['scene']['allow_contacts'][0]['allowed'])
                self.assertEqual(payload['scene']['attached'], [{'id': 'red_cube', 'remove': True}])
                cube = next(x for x in payload['scene']['objects'] if x['id'] == 'red_cube')
                np.testing.assert_allclose(cube['position'], center, atol=.0015)
                q = [payload['joint_targets'][n] for n in self.profile.arm_joint_names[:3]]
                xyz = np.array(self.planner.ik.forward(q)) + self.profile.raw['arm_mount']['xyz_m']
                np.testing.assert_allclose(xyz, np.array(center)+self.cfg[command['phase']+'_offset_m'], atol=.0015)
            self.assertTrue(result['wrist']['accepted'])
            if previous is not None:
                self.assertNotEqual(previous, self.commands[0]['payload']['joint_targets'])
            previous = self.commands[0]['payload']['joint_targets']

    def test_exact_rejections_zero_zero_one_with_unmodified_sources(self):
        for case, code, count in [('no_depth', 'insufficient_depth', 0),
                ('stale', 'stale_frame', 0), ('wrist_occluded', 'no_red_target', 1)]:
            with self.subTest(case=case):
                self.commands, self.events = [], []
                with self.assertRaises(ValueError) as caught:
                    self.run_case(case)
                self.assertEqual(caught.exception.code, code)
                self.assertEqual(len(self.commands), count)
                for reference in self.raw:
                    self.assertEqual(trial.sha256(reference['path']), reference['sha256'])
                injected = [e['reference']['injection'] for e in self.events
                    if e['kind'] == 'sensor_frame' and 'injection' in e['reference']]
                self.assertEqual(len(injected), 1)
                provenance = json.loads(Path(injected[0]).read_text())
                self.assertEqual(provenance['kind'], 'test_input_injection_after_capture')
                self.assertEqual(provenance['fault'], case)

    def test_planner_discards_scene_truth_and_excludes_scorer(self):
        cfg = copy.deepcopy(self.cfg)
        cfg['fixtures_world_m'] = {'position_a': [99., 99., 99.]}
        cfg['object_truth'] = [-100., 22., 7.]
        planner = trial.VisionPlanner(self.profile, cfg, locate_cube, check_wrist, lambda: self.now)
        self.assertNotIn('fixtures_world_m', planner.config)
        self.assertNotIn('object_truth', planner.config)
        self.assertFalse(hasattr(planner, 'scorer'))
        estimate = planner.locate(self.capture('base'))
        self.assertEqual(planner.arm_payload(estimate, 'hover'), self.planner.arm_payload(estimate, 'hover'))

    def test_expired_estimate_rejected_immediately_before_dispatch(self):
        frame = self.capture('base')
        self.now += 1.
        with self.assertRaisesRegex(trial.TrialRejected, 'stale_frame'):
            self.planner.assert_fresh([frame])


class PacketAndAuditTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.path = Path(self.tmp.name)
    def tearDown(self):
        self.tmp.cleanup()

    def test_transport_requests_unique_new_frame_and_retains_packet_hash(self):
        clock = [20.]
        number = [0]
        def pump(duration):
            clock[0] += duration
            for request in (self.path/'vision').glob('request-*.json'):
                data = json.loads(request.read_text())
                response = request.parent/(data['request_id']+'.npz')
                if response.exists():
                    continue
                number[0] += 1
                rgb, depth, K, pose = scene()
                np.savez(response, rgb=rgb, depth=depth, K=K, base_from_optical=pose,
                    sim_time=number[0]*.02, frame_id=number[0], camera=data['camera'], capture_monotonic=clock[0])
        transport = trial.FrameTransport(self.path, pump, clock=lambda:clock[0])
        first, second = transport.capture('base'), transport.capture('base')
        self.assertNotEqual(first['reference']['request_id'], second['reference']['request_id'])
        self.assertGreater(second['frame_id'], first['frame_id'])
        self.assertEqual(first['reference']['sha256'], trial.sha256(first['reference']['path']))

    def test_camera_packet_must_match_the_selected_physics_session(self):
        readback = {'backend': 'gazebo', 'engine_session': 'running-world'}
        (self.path/'engine_readback.json').write_text(json.dumps(readback))
        identity = dict(readback, sensor_origin='sim_gazebo')
        rgb, depth, K, pose = scene()
        frame_id = 0

        def pump(_):
            nonlocal frame_id
            request, = (self.path/'vision').glob('request-*.json')
            uid = json.loads(request.read_text())['request_id']
            request.unlink()
            frame_id += 1
            np.savez(request.parent/(uid+'.npz'), rgb=rgb, K=K, depth=depth, base_from_optical=pose,
                     sim_time=.1*frame_id, frame_id=frame_id, camera='base', capture_monotonic=1., **identity)

        transport = trial.FrameTransport(self.path, pump, clock=lambda: 1.)
        self.assertEqual(transport.capture('base')['reference']['engine_session'], 'running-world')
        for key, bad_value in (('backend','mujoco'), ('sensor_origin','real'), ('engine_session','old-world')):
            old = identity[key]
            identity[key] = bad_value
            with self.subTest(key=key), self.assertRaisesRegex(trial.TrialRejected,'camera_engine_identity'):
                transport.capture('base')
            identity[key] = old

        (self.path/'engine_readback.json').write_text(json.dumps({'isaac_session':'running-world'}))
        identity.update(backend='isaac', sensor_origin='sim_isaac')
        transport = trial.FrameTransport(self.path, pump, clock=lambda:1., require_engine_identity=True)
        self.assertEqual(transport.capture('base')['reference']['sensor_origin'], 'sim_isaac')
        for key in ('engine_session', 'sensor_origin', 'backend'):
            value = identity.pop(key)
            with self.assertRaisesRegex(trial.TrialRejected, 'camera_engine_identity'):
                transport.capture('base')
            identity[key] = value

    def test_gateway_audit_counts_actual_unique_ids_and_unexpected_commands(self):
        rows = [{'event':'action_accepted','monotonic':2.,'command_id':'ours','ros_goal_uuid':'id1'},
                {'event':'action_accepted','monotonic':2.1,'command_id':'ours','ros_goal_uuid':'id1'},
                {'event':'action_accepted','monotonic':2.2,'command_id':'other','ros_goal_uuid':'id2'},
                {'event':'feedback','monotonic':2.3,'command_id':'other','ros_goal_uuid':'phantom'},
                {'event':'action_accepted','monotonic':.5,'command_id':'past','ros_goal_uuid':'past'}]
        path = self.path/'gateway.jsonl'
        path.write_text('\n'.join(json.dumps(row) for row in rows))
        audit = trial.audit_gateway(path, 1., ['ours'])
        self.assertEqual(audit['actual_ros_goal_ids'], ['id1', 'id2'])
        self.assertEqual(audit['actual_ros_goal_count'], 2)
        self.assertEqual(len(audit['unexpected_actions']), 1)
        self.assertEqual(trial.goal_ids({'result':{'ros_goal_uuid':'id1'},'feedback':[{'ros_goal_uuid':'id1'}]}), ['id1'])

    def test_run_identity_rejects_wrong_mode_case_scene_or_engine(self):
        run = self.path/'run';run.mkdir()
        record = {'mode':'control','scene':'jetmax_static_vision','case':'position_a',
            'scene_sha256':'digest','gripper_actuation':False,'chassis_actuation':False}
        trial.write_json(run/'run.json', record)
        trial.write_json(run/'freeze.json', {'case':'position_a','scene_sha256':'digest','approval_file':'approval'})
        trial.write_json(run/'engine_readback.json', {'isaac_session':'engine'})
        approval = lambda path,digest:path
        context = trial.validate_run_records(run,'position_a','digest',self.path,approval)
        self.assertEqual(context['isaac_session'], 'engine')
        for key,value in [('mode','inspect'),('case','position_b'),('scene_sha256','wrong'),('gripper_actuation',True)]:
            trial.write_json(run/'run.json', {**record,key:value})
            with self.assertRaisesRegex(trial.TrialRejected, 'static_run_mismatch'):
                trial.validate_run_records(run,'position_a','digest',self.path,approval)
        trial.write_json(run/'run.json', record)
        trial.write_json(run/'engine_readback.json', {})
        with self.assertRaisesRegex(trial.TrialRejected, 'engine_session_missing'):
            trial.validate_run_records(run,'position_a','digest',self.path,approval)

    def test_real_stop_reference_identity_window_and_velocity_are_required(self):
        path=self.path/'stop.json'
        record={'command_id':'command','stopped':True,'window_seconds':.5,'dq':{'arm_base':0.}}
        trial.write_json(path,record)
        outcome={'result':{'stop_evidence':{'command_id':'command','stopped':True,'reference':str(path)}}}
        self.assertEqual(trial.validate_stop_evidence(outcome,'command',config())['data'],record)
        for changed,code in [({'command_id':'other'},'gateway_stop_identity'),
                ({'window_seconds':.2},'gateway_stop_window'),({'dq':{'arm_base':.03}},'gateway_stop_velocity')]:
            trial.write_json(path,{**record,**changed})
            with self.assertRaisesRegex(trial.TrialRejected,code):
                trial.validate_stop_evidence(outcome,'command',config())

    def test_command_admission_requires_fresh_matching_engine_feedback(self):
        profile=RobotProfile.load(str(SOURCE/'config/robot_profile.json'))
        final={'isaac_session':'engine','control_enabled':True,'robot_config_hash':profile.profile_hash}
        trial.verify_engine_identity(final,10.,'engine',10.,'engine',profile,.2,10.1)
        for observed,received,physical,physical_received in [({**final,'isaac_session':'wrong'},10.,'engine',10.),
                (final,9.,'engine',10.),(final,10.,'wrong',10.),(final,10.,'engine',9.)]:
            with self.assertRaisesRegex(trial.TrialRejected,'engine_identity_or_freshness'):
                trial.verify_engine_identity(observed,received,physical,physical_received,'engine',profile,.2,10.1)


class IndependentObserverTests(unittest.TestCase):
    def setUp(self):
        self.cfg = config()
        self.profile = RobotProfile.load(str(SOURCE/'config/robot_profile.json'))
        self.observer = trial.IndependentTruthObserver(self.cfg,self.profile)
        self.row = {'schema':'jetmax.physical.v1','isaac_session':'engine','source_stamp':1.,
            'object':{'id':'red_cube','position':[.255,-.045,.165],'quaternion':[0.,0.,0.,1.]},
            'tcp_world':[.255,-.045,.200], 'base_pose':[0.,0.,0.], 'pad_spacing_m':.050,
            'joint_positions':{n:0. for n in self.profile.names},
            'joint_velocities':{n:0. for n in self.profile.names}, 'contacts':[]}
        self.now = 10.
        self.observer.update(copy.deepcopy(self.row),self.now)

    def sample(self):
        self.now += .1; self.row['source_stamp'] += .1
        self.observer.update(copy.deepcopy(self.row),self.now)

    def finish(self):
        self.observer.begin_stop(self.now)
        for _ in range(8):self.sample()
        return self.observer.score(self.now,[{'center_base_m':[.255,-.045,.160]}],True)

    def test_fresh_independent_stationary_window_and_error_score(self):
        result=self.finish()
        self.assertTrue(result['passed'], result)
        self.assertAlmostEqual(result['tcp_hover_error_m'],0.)
        self.assertAlmostEqual(result['target_errors_m'][0],0.)
        self.assertGreaterEqual(result['stop']['source_duration_s'],.5)

    def test_excursion_then_return_of_base_jaw_spacing_or_cube_still_fails(self):
        mutations=[('base_translation_m_exceeded',lambda r:r['base_pose'].__setitem__(0,.003)),
            ('jaw_rad_exceeded',lambda r:r['joint_positions'].__setitem__('gripper_drive',.01)),
            ('pad_spacing_m_exceeded',lambda r:r.__setitem__('pad_spacing_m',.055)),
            ('cube_translation_m_exceeded',lambda r:r['object']['position'].__setitem__(0,.260))]
        for reason,mutate in mutations:
            with self.subTest(reason=reason):
                self.setUp();original=copy.deepcopy(self.row);mutate(self.row);self.sample()
                stamp=self.row['source_stamp'];self.row=original;self.row['source_stamp']=stamp;self.sample()
                result=self.finish()
                self.assertFalse(result['passed']);self.assertIn(reason,result['errors'])

    def test_cached_source_cannot_prove_stop(self):
        self.observer.begin_stop(self.now)
        for i in range(10):self.observer.update(copy.deepcopy(self.row),self.now+i*.1)
        self.assertFalse(self.observer.stopped(self.now+1.))

    def test_joint_motion_resets_stop_and_contact_rejects_hover(self):
        self.observer.begin_stop(self.now)
        for _ in range(4):self.sample()
        self.row['joint_velocities']['arm_base']=.1;self.sample()
        self.assertFalse(self.observer.stopped(self.now))
        self.row['joint_velocities']['arm_base']=0.
        self.row['contacts']=[{'body0':'/World/Task/Object','body1':'/World/Robot/gripper_left_finger'}]
        result=self.finish()
        self.assertIn('object_robot_contact',result['errors'])


if __name__ == '__main__':
    unittest.main()
