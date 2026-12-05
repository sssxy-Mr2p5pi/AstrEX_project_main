"""Model/config/approval revision guards; temporary files only."""
import hashlib,json,tempfile,unittest
from pathlib import Path
from jetmax_sim_bridge.configuration import validate_generated_config,validate_gui_acceptance
from jetmax_sim_bridge.core import Rejected

class ConfigurationTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory(); self.root=Path(self.temp.name)
        self.work=self.root/'dev/jetmax/work'; self.config=self.work/'config'
        self.model=self.work/'models/jetmax_composite'; self.evidence=self.root/'dev/jetmax/evidence'
        for directory in (self.config,self.model,self.evidence/'s2',self.evidence/'s3'): directory.mkdir(parents=True)
        self.paths={name:self.config/name for name in ['robot_profile.json','ros_robot.urdf','ros_robot.srdf','controllers.yaml','ros_moveit.yaml']}
        self.paths.update(model=self.model/'robot.urdf',absolute=self.model/'robot_absolute.urdf')
        for name,path in self.paths.items(): path.write_text(name)
        self.sha=lambda path:hashlib.sha256(path.read_bytes()).hexdigest()
        manifest={'profile_sha256':self.sha(self.paths['robot_profile.json']),'source_urdf_sha256':self.sha(self.paths['model']),
            'generated':{n:self.sha(self.paths[n]) for n in ['ros_robot.urdf','ros_robot.srdf','controllers.yaml','ros_moveit.yaml']}}
        (self.evidence/'s3/generated_config.json').write_text(json.dumps(manifest))
        self.approval={'accepted':True,'source':'user','profile_sha256':self.sha(self.paths['robot_profile.json']),
                       'model_sha256':self.sha(self.paths['absolute'])}
        (self.evidence/'s2/gui_approval.json').write_text(json.dumps(self.approval))
    def tearDown(self): self.temp.cleanup()
    def test_matching_generated_configuration_is_readable(self): validate_generated_config(self.root)
    def test_profile_revision_requires_regeneration(self):
        self.paths['robot_profile.json'].write_text('new profile')
        with self.assertRaisesRegex(Rejected,'STALE_PROFILE'): validate_generated_config(self.root)
    def test_model_revision_requires_regeneration(self):
        self.paths['model'].write_text('new model')
        with self.assertRaisesRegex(Rejected,'STALE_MODEL'): validate_generated_config(self.root)
    def test_generated_mutation_is_detected(self):
        self.paths['ros_robot.urdf'].write_text('modified planner model')
        with self.assertRaisesRegex(Rejected,'MODIFIED'): validate_generated_config(self.root)
    def test_gui_acceptance_is_bound_to_exact_model_and_profile(self):
        validate_gui_acceptance(self.root); self.paths['absolute'].write_text('new visible model')
        with self.assertRaisesRegex(Rejected,'ACCEPTANCE_STALE'): validate_gui_acceptance(self.root)
    def test_non_user_acceptance_cannot_open_gate(self):
        self.approval['source']='automated_test'; (self.evidence/'s2/gui_approval.json').write_text(json.dumps(self.approval))
        with self.assertRaisesRegex(Rejected,'ACCEPTANCE_REQUIRED'): validate_gui_acceptance(self.root)

class ModelGroupTests(unittest.TestCase):
    def test_mimic_joints_follow_their_active_planning_group(self):
        import xml.etree.ElementTree as ET
        root=Path(__file__).resolve().parents[1]
        model=ET.parse(root/'config/ros_robot.urdf').getroot()
        semantic=ET.parse(root/'config/ros_robot.srdf').getroot()
        profile=json.loads((root/'config/robot_profile.json').read_text())
        for group_name,active in [(profile['group_name'],profile['arm_joint_names']),('gripper',profile['gripper_joint_names'])]:
            members={j.get('name') for j in semantic.find(f"group[@name='{group_name}']").findall('joint')}
            mimic={j.get('name') for j in model.findall('joint') if j.find('mimic') is not None and j.find('mimic').get('joint') in active}
            self.assertEqual(members,set(active)|mimic)

if __name__=='__main__': unittest.main()
