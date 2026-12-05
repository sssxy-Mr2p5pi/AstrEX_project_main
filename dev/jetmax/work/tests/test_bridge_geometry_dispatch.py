"""Factory integration only, using synthetic profiles; no scene or trajectory."""
import math,unittest
from types import SimpleNamespace
from jetmax_core import GearedJawGeometry,GripperGeometry
from jetmax_sim_bridge.bounded import geometry_from_profile,gripper_target,trial_gripper_settings
from jetmax_sim_bridge.core import Rejected

def profile(spec,upper=1.0653480487288793):
    return SimpleNamespace(raw={'gripper_geometry':spec},gripper_joint_names=['drive'],
        joint_limits={'drive':SimpleNamespace(lower=0.,upper=upper,effort=.6)})

class DispatchTests(unittest.TestCase):
    def test_large_opening_is_not_routed_to_legacy_geometry(self):
        p=profile({'type':'geared_large'})
        self.assertIsInstance(geometry_from_profile(p),GearedJawGeometry)
        q,_=gripper_target({'width_m':.1,'max_effort':.3},p)
        self.assertAlmostEqual(geometry_from_profile(p).joint_to_width(q),.1)
        with self.assertRaises(ValueError):
            gripper_target({'width_m':.1,'max_effort':.3},profile({'type':'parallel_linkage'},.8))

    def test_legacy_profile_remains_explicitly_supported(self):
        self.assertIsInstance(geometry_from_profile(profile({'max_joint':.8})),GripperGeometry)

    def test_unknown_model_and_fields_fail_closed(self):
        for spec in ({'type':'unknown'},{'type':'geared_large','max_joint':.8},{}):
            with self.assertRaises(Rejected): geometry_from_profile(profile(spec))

    def test_operational_limit_still_bounds_large_geometry(self):
        with self.assertRaisesRegex(Rejected,'ANGLE_LIMIT'):
            gripper_target({'width_m':.1,'max_effort':.3},profile({'type':'geared_large'},upper=.5))

    def test_trial_requires_refrozen_widths(self):
        cfg={'object_size':[.03,.03,.03],'gripper_open_m':None,'gripper_close_m':0.,
             'gripper_effort_nm':.3,'tolerances':{'release_width_min_m':None}}
        with self.assertRaises(Rejected): trial_gripper_settings(cfg,profile({'type':'geared_large'}))

    def test_actual_pad_alignment_does_not_use_contact_reference_depth(self):
        cfg={'object_size':[.03,.03,.03],'gripper_open_m':.1,'gripper_close_m':0.,
             'gripper_effort_nm':.3,'tolerances':{'release_width_min_m':.04}}
        values=trial_gripper_settings(cfg,profile({'type':'geared_large'}))
        q=values['expected_contact_joint_rad']
        self.assertAlmostEqual(values['contact_reference_down_m']-values['pad_center_down_m'],.001*math.sin(q))
        self.assertAlmostEqual(values['tcp_alignment_delta_m'],values['pad_center_down_m']-.082)
        self.assertNotEqual(values['contact_reference_down_m'],values['pad_center_down_m'])

class DestinationTests(unittest.TestCase):
    def test_missing_or_invalid_destination_fails_before_task(self):
        from jetmax_sim_bridge.bounded import validate_trial_destination
        valid={'place_center':[.2,.1,.17],'place_region_size':[.065,.065],'object_size':[.03,.03,.03]}
        validate_trial_destination(valid)
        for changed in [{**valid,'place_center':None},{**valid,'place_center':[.2,float('nan'),.17]},{**valid,'place_region_size':[.02,.065]}]:
            with self.assertRaises(ValueError):validate_trial_destination(changed)

if __name__=='__main__': unittest.main()
