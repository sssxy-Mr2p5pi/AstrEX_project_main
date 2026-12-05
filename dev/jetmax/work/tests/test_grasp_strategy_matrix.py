import json
import sys
import unittest
from pathlib import Path

WORK=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(WORK/'scripts'))
from grasp_strategy_matrix import engine_task,load_matrix
from grasp_strategy_physics import validate_physics
from fixed_wrist_model import fixed_profile,configuration_files


class StrategyMatrix(unittest.TestCase):
    def test_physics_contact_keeps_per_point_threshold_and_header_range(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        from simulation import JetMaxSimulation

        def header(start, count, left, right):
            return SimpleNamespace(contact_data_offset=start, num_contact_data=count,
                                   actor0=left, actor1=right)

        vectors = [(0., 0., 0.), (1e-8, 0., 0.), (0., 1e-8, 0.),
                   (3., 4., 0.), (0., -5., 12.)]
        data = [SimpleNamespace(impulse=vector) for vector in vectors]
        headers = [header(0, 0, 1, 2), header(1, 2, 2, 3), header(3, 2, 4, 1)]
        schema = SimpleNamespace(intToSdfPath=lambda actor: '/World/' + str(actor))
        state = SimpleNamespace(contacts={}, sim_time=2.5)
        with patch.dict(sys.modules, {'pxr': SimpleNamespace(PhysicsSchemaTools=schema)}):
            JetMaxSimulation.on_contacts(state, headers, data)
        self.assertEqual(state.contacts, {('/World/1','/World/4'): {'time':2.5,'impulse_ns':18.}})

    def test_controller_cannot_see_stress_parameters(self):
        matrix=load_matrix(WORK/'config/fixed_wrist_strategy.json')
        cases={c['id']:c for c in matrix['cases']}
        normal,common=engine_task(matrix,cases['M01'])
        for name in ('S-SLIP-1','S-EMPTY-1'):
            fixture,task=engine_task(matrix,cases[name])
            self.assertEqual(task,common)
            self.assertNotEqual(fixture,normal)
        self.assertNotIn('mass_kg',common['strategy'])
        self.assertNotIn('world_xy_m',common)
        self.assertEqual(cases['M05']['expected'],'REQUIRES_BASE_REPOSITION')

    def test_balanced_envelope_and_rates(self):
        matrix=load_matrix(WORK/'config/fixed_wrist_strategy.json',envelope=True)
        self.assertEqual(len({x['id'] for x in matrix['cases']}),6*3*3*4*2)
        for c in matrix['cases']:
            scene,task=engine_task(matrix,c)
            validate_physics(scene['physics'])
            self.assertEqual(task['strategy']['friction_estimate'],.6)
        with self.assertRaises(ValueError):
            validate_physics(dict(matrix['physics'],step_hz=480))

    def test_encoder_velocity_preserves_physical_motion_and_rejects_bad_timing(self):
        from grasp_strategy_physics import encoder_velocity
        q={'jaw':.21}
        residual={'jaw':.048}
        self.assertEqual(encoder_velocity(None,1.,q,residual,.01),residual)
        self.assertEqual(encoder_velocity((1.,q),1.01,q,residual,.01),{'jaw':0.})
        self.assertAlmostEqual(encoder_velocity((1.,q),1.01,{'jaw':.207},residual,.01)['jaw'],-.3)
        for stamp in (1.,.99,1.03):
            with self.assertRaises(ValueError):
                encoder_velocity((1.,q),stamp,q,residual,.01)

    def test_old_profiles_keep_original_timing(self):
        import yaml
        strategy=load_matrix(WORK/'config/fixed_wrist_strategy.json')['strategy']
        original=json.loads(fixed_profile(WORK/'config/robot_profile.json'))
        changed=json.loads(fixed_profile(WORK/'config/robot_profile.json',strategy))
        self.assertEqual(original['arm_joint_names'],changed['arm_joint_names'])
        self.assertEqual(original['joint_limits'],changed['joint_limits'])
        self.assertEqual(original['velocity_scale'],.15)
        self.assertEqual(changed['velocity_scale'],strategy['arm_velocity_scale'])
        gripper=yaml.safe_load(configuration_files(WORK,strategy)['controllers.yaml'])['/jetmax_sim/gripper_controller']['ros__parameters']
        self.assertEqual(gripper['stall_velocity_threshold'],strategy['gripper_stall_velocity_rad_s'])
