"""Static model tests: independent XML tree FK, contact gap and pinned provenance.

No renderer, ROS process, hardware or imported upstream Python is executed.
"""
import hashlib
import json
import math
from pathlib import Path
import random
import sys
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[4]
MODEL = ROOT/'dev/jetmax/work/models/jetmax_composite'
sys.path.insert(0, str(ROOT/'dev/jetmax/work/python'))
from jetmax_core import ArmGeometry, GearedJawGeometry, JetMaxKinematics, geometry_from_spec


def ident():
    return [[float(i == j) for j in range(4)] for i in range(4)]


def mul(a, b):
    return [[sum(a[i][k]*b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def rot(axis, angle):
    length = math.sqrt(sum(x*x for x in axis))
    x, y, z = [n/length for n in axis]
    c, s, v = math.cos(angle), math.sin(angle), 1-math.cos(angle)
    return [[c+x*x*v, x*y*v-z*s, x*z*v+y*s, 0],
            [y*x*v+z*s, c+y*y*v, y*z*v-x*s, 0],
            [z*x*v-y*s, z*y*v+x*s, c+z*z*v, 0], [0, 0, 0, 1]]


def floats(text):
    return [float(x) for x in text.split()]


def frame(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    r, p, y = rpy
    result = mul(mul(rot((0, 0, 1), y), rot((0, 1, 0), p)), rot((1, 0, 0), r))
    for i, value in enumerate(xyz):
        result[i][3] = value
    return result


def point(transform, xyz=(0, 0, 0)):
    return tuple(sum(transform[i][j]*((*xyz, 1)[j]) for j in range(4)) for i in range(3))


def tree_fk(xml, positions):
    joints = {node.attrib['name']: node for node in xml.findall('joint')}
    links = {node.attrib['name'] for node in xml.findall('link')}
    if not links:  # upstream joint-only XML
        links = {node.find('parent').attrib['link'] for node in joints.values()}
        links |= {node.find('child').attrib['link'] for node in joints.values()}
    child = {node.find('child').attrib['link'] for node in joints.values()}
    roots = links-child
    if len(roots) != 1:
        raise ValueError('URDF must have one root')
    result = {roots.pop(): ident()}
    pending = list(joints.values())

    def qvalue(name, stack=()):
        if name in stack:
            raise ValueError('mimic cycle')
        node = joints[name]
        m = node.find('mimic')
        if m is not None:
            return float(m.attrib.get('multiplier', 1))*qvalue(m.attrib['joint'], stack+(name,)) + float(m.attrib.get('offset', 0))
        return positions.get(name, 0.)

    while pending:
        progress = False
        for node in pending[:]:
            parent, child = node.find('parent').attrib['link'], node.find('child').attrib['link']
            if parent not in result:
                continue
            origin = node.find('origin')
            transform = frame(floats(origin.attrib.get('xyz', '0 0 0')), floats(origin.attrib.get('rpy', '0 0 0'))) if origin is not None else ident()
            if node.attrib['type'] in ('revolute', 'continuous'):
                transform = mul(transform, rot(floats(node.find('axis').attrib['xyz']), qvalue(node.attrib['name'])))
            result[child] = mul(result[parent], transform)
            pending.remove(node)
            progress = True
        if not progress:
            raise ValueError('cycle or missing parent')
    return result


class ModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.xml = ET.parse(MODEL/'robot.urdf').getroot()
        cls.profile = json.loads((ROOT/'dev/jetmax/work/config/robot_profile.json').read_text())
        cls.joints = {n.attrib['name']: n for n in cls.xml.findall('joint')}
        cls.links = {n.attrib['name']: n for n in cls.xml.findall('link')}

    def test_pinned_asset_and_generated_output_hashes(self):
        for filename, key in [('assets.json', 'assets'), ('model_generation.json', 'outputs')]:
            records = json.loads((ROOT/'dev/jetmax/evidence/s2'/filename).read_text())[key]
            for row in records:
                self.assertEqual(hashlib.sha256((ROOT/row['path']).read_bytes()).hexdigest(), row['sha256'], row['path'])
        self.assertEqual({r['commit'] for r in json.loads((ROOT/'dev/jetmax/evidence/s2/assets.json').read_text())['assets']},
                         {'6af53956777483841928a01e7a267b6e2bcbf0b9', '569b77d3ed5ae4a581cdd8e341f29eb8476284da'})

    def test_tree_and_mesh_references(self):
        transforms = tree_fk(self.xml, self.profile['initial_joint_positions'])
        self.assertEqual(set(transforms), set(self.links))
        self.assertNotIn('world', self.links)
        self.assertEqual(len(self.links), len(self.joints)+1)
        for mesh in self.xml.findall('.//mesh'):
            path = MODEL/mesh.attrib['filename']
            self.assertTrue(path.is_file(), path)
            self.assertGreater(path.stat().st_size, 84)
        self.assertFalse(any(word in n.lower() for n in self.links for word in ('suction', 'camera', 'lidar')))

    def test_active_joints_and_limits(self):
        active = {n for n, j in self.joints.items() if j.attrib['type'] != 'fixed' and j.find('mimic') is None}
        self.assertEqual(active, set(self.profile['arm_joint_names']+self.profile['gripper_joint_names']+self.profile['base']['wheel_order']))
        for name, node in self.joints.items():
            if node.attrib['type'] == 'fixed':
                continue
            limit = {k: float(v) for k, v in node.find('limit').attrib.items()}
            self.assertTrue(all(math.isfinite(v) for v in limit.values()))
            self.assertTrue(0 < limit['effort'] <= 3.)
            self.assertGreater(limit['velocity'], 0.)
            q = self.profile['initial_joint_positions'][name]
            if node.attrib['type'] != 'continuous':
                self.assertLess(limit['lower'], limit['upper'])
                self.assertLessEqual(limit['lower']-1e-12, q)
                self.assertLessEqual(q, limit['upper']+1e-12)
            if name in self.profile['joint_limits']:
                for key in ('lower', 'upper', 'velocity', 'effort'):
                    self.assertAlmostEqual(limit[key], self.profile['joint_limits'][name][key], places=12)

    def test_positive_inertias(self):
        for name, node in self.links.items():
            inertia = node.find('inertial')
            self.assertIsNotNone(inertia, name)
            self.assertGreater(float(inertia.find('mass').attrib['value']), 0)
            values = {k: float(v) for k, v in inertia.find('inertia').attrib.items()}
            for axis in ('ixx', 'iyy', 'izz'):
                self.assertGreater(values[axis], 0)
            self.assertGreater(values['ixx']*values['iyy']-values['ixy']**2, 0)
            self.assertGreater(values['ixx']*values['iyy']*values['izz']+2*values['ixy']*values['ixz']*values['iyz']-values['ixx']*values['iyz']**2-values['iyy']*values['ixz']**2-values['izz']*values['ixy']**2, 0)

    def test_xml_fk_agrees_with_independent_core(self):
        core = JetMaxKinematics(ArmGeometry(**self.profile['arm_geometry']))
        rng = random.Random(7152)
        samples = [(0, 0, 0)] + [tuple(rng.uniform(self.profile['joint_limits'][n]['lower'], self.profile['joint_limits'][n]['upper']) for n in self.profile['arm_joint_names'][:3]) for _ in range(80)]
        for q in samples:
            positions = dict(zip(self.profile['arm_joint_names'][:3], q))
            positions['tool_yaw'] = rng.uniform(-1.5, 1.5)
            actual = point(tree_fk(self.xml, positions)['tool_tcp'])
            expected = core.forward(q)
            for index in range(3):
                self.assertAlmostEqual(actual[index], expected[index]+(.15 if index == 2 else 0), places=12)
            tcp = tree_fk(self.xml, positions)['tool_tcp']
            self.assertAlmostEqual(tcp[2][0], 0., places=12)
            self.assertAlmostEqual(tcp[2][1], 0., places=12)
            self.assertAlmostEqual(tcp[2][2], -1., places=12)

    def test_source_cad_transform_residual_is_documented(self):
        source = ET.parse(MODEL/'sources/jetmax/jetmax_description/urdf/jetmax_joints.xml').getroot()
        # Source authored -Y forward and Joint2 negative for positive alpha2.
        # Its CAD offset is independently checked, not silently treated as exact SDK geometry.
        for q2, q3 in [(0., 0.), (.25, .5), (-.4, .2), (.8, 1.)]:
            source_positions = {'Joint1': 0., 'Joint2': -q2, 'Joint3': q3-q2, 'Joint8': -q3}
            original = point(mul(rot((0, 0, 1), math.pi/2), tree_fk(source, source_positions)['Link8']))
            expected = (.00814+.1284*math.sin(q2)+.138*math.cos(q3), 0., .0844+.1284*math.cos(q2)-.138*math.sin(q3))
            self.assertLess(abs(original[0]-expected[0]), .002)
            self.assertLess(abs(original[1]), .008)
            self.assertLess(abs(original[2]-expected[2]), .002)

    def test_gripper_actual_pad_gap_matches_core(self):
        geometry = geometry_from_spec(self.profile['gripper_geometry'])
        self.assertIsInstance(geometry, GearedJawGeometry)
        for q in (0., .1, .3, .65, geometry.max_joint):
            transforms = tree_fk(self.xml, {'gripper_drive': q})
            left = point(transforms['gripper_left_finger'], (0, -.016, .066))
            right = point(transforms['gripper_right_finger'], (0, .016, .066))
            self.assertAlmostEqual(math.dist(right,left), geometry.joint_to_width(q), places=12)
            nominal_wrist_z = .15+.0844+.1284
            self.assertAlmostEqual((right[2]+left[2])/2, nominal_wrist_z-geometry.contact_reference_down(q), places=12)
            centers = [point(transforms['gripper_'+side+'_finger'],(0,sign*.015,.066)) for side,sign in [('left',-1),('right',1)]]
            self.assertAlmostEqual(sum(c[2] for c in centers)/2, nominal_wrist_z-geometry.pad_center_down(q), places=12)
            for contact in (left,right):
                self.assertAlmostEqual(contact[0], .16294, places=12)
            # Rigid jaws tilt. They must not silently use the old leveling law.
            self.assertAlmostEqual(abs(transforms['gripper_left_finger'][1][2]),math.sin(q),places=12)
        self.assertAlmostEqual(geometry.joint_to_width(self.profile['initial_joint_positions']['gripper_drive']),.050,places=12)
        self.assertAlmostEqual(geometry.max_width,.132,places=12)

    def test_restored_passive_source_bars_and_transform_relations(self):
        source = ET.parse(MODEL/'sources/jetmax/jetmax_description/urdf/jetmax_joints.xml').getroot()
        names = {'Link4':'arm_elbow_frame','Link5':'arm_upper_rear','Link6':'arm_elbow_crank','Link7':'arm_transfer_bar','Link9':'arm_forearm_parallel'}
        for q2,q3 in [(0,0),(.25,.5),(-.4,.2),(.8,1.)]:
            actual=tree_fk(self.xml,{'arm_shoulder':q2,'arm_elbow':q3})
            original=tree_fk(source,{'Joint1':0,'Joint2':-q2,'Joint3':q3-q2,'Joint4':-q2,'Joint5':-q2,'Joint6':-q3,'Joint7':q3-q2,'Joint8':-q3,'Joint9':-q3})
            for src,name in names.items():
                body=self.links[name]
                self.assertIsNotNone(body.find('collision'),name)
                mesh_node=body.find('visual/geometry/mesh')
                self.assertTrue(mesh_node.attrib['filename'].endswith(src+'.STL'))
                visual_origin=body.find('visual/origin')
                model_mesh=mul(actual[name],frame(floats(visual_origin.attrib['xyz']),floats(visual_origin.attrib['rpy'])))
                source_mesh=mul(frame((0,0,.15),(0,0,math.pi/2)),original[src])
                for i in range(3):
                    self.assertLess(abs(model_mesh[i][3]-source_mesh[i][3]),.002,name)
                    for j in range(3):
                        self.assertLess(abs(model_mesh[i][j]-source_mesh[i][j]),.0013,name)
            for name,angle in [('arm_upper_rear',q2),('arm_elbow_crank',q3),('arm_transfer_bar',q2),('arm_forearm_parallel',q3)]:
                expected=rot((0,1,0),angle)
                for i in range(3):
                    for j in range(3):
                        self.assertAlmostEqual(actual[name][i][j],expected[i][j],places=12)
        self.assertEqual(len(self.profile['mimic_joints']),8)

    def test_green_provenance_envelope_and_frame_mass(self):
        import struct
        rows=json.loads((ROOT/'dev/jetmax/evidence/s2/green_gripper_sources.json').read_text())['sources']
        for row in rows:
            self.assertEqual(hashlib.sha256((ROOT/row['path']).read_bytes()).hexdigest(),row['sha256'])
        vertices=[]
        for side,offset in [('left',.016),('right',-.016)]:
            raw=(MODEL/'meshes'/('green_large_'+side+'_jaw.stl')).read_bytes()
            count=struct.unpack('<I',raw[80:84])[0]
            self.assertEqual(len(raw),84+50*count)
            for i in range(count):
                for j in range(3):
                    x,y,z=struct.unpack('<3f',raw[84+i*50+12+j*12:84+i*50+24+j*12])
                    vertices.append((x,y+offset,z+.016))
        self.assertAlmostEqual(max(v[0] for v in vertices)-min(v[0] for v in vertices),.060,places=8)
        self.assertAlmostEqual(max(v[1] for v in vertices)-min(v[1] for v in vertices),.057,places=8)
        self.assertAlmostEqual(max(v[2] for v in vertices),.088,places=8)
        self.assertAlmostEqual(sum(float(self.links[n].find('inertial/mass').attrib['value']) for n in ['gripper_mount','gripper_left_finger','gripper_right_finger']),.136,places=12)
        for name in self.profile['computational_frame_inertias']:
            self.assertAlmostEqual(float(self.links[name].find('inertial/mass').attrib['value']),.001,places=12)

    def test_initial_collision_boxes_and_pad_clearance(self):
        transforms = tree_fk(self.xml, self.profile['initial_joint_positions'])
        # Conservative OBBs enclose each primitive cylinder. This verifies only
        # the frozen initial pose; trajectory collision checks remain separate.
        obbs = {}
        for name, body in self.links.items():
            for collision_index,collision in enumerate(body.findall('collision')):
                o = collision.find('origin')
                transform = mul(transforms[name], frame(floats(o.attrib['xyz']), floats(o.attrib['rpy'])))
                geom = collision.find('geometry')
                box = geom.find('box')
                if box is not None:
                    half = [v/2 for v in floats(box.attrib['size'])]
                else:
                    cylinder = geom.find('cylinder')
                    radius = float(cylinder.attrib['radius'])
                    half = [radius, radius, float(cylinder.attrib['length'])/2]
                axes = [tuple(transform[i][j] for i in range(3)) for j in range(3)]
                obbs[(name,collision_index)] = (point(transform), axes, half)
        excluded = {frozenset(pair) for pair in self.profile['structural_collision_exclusions']}
        excluded |= {frozenset((j.find('parent').attrib['link'], j.find('child').attrib['link'])) for j in self.joints.values()}
        def dot(a, b):
            return sum(x*y for x, y in zip(a, b))
        def overlaps(a, b):
            ca, aa, ha = a
            cb, ab, hb = b
            axes = aa+ab+[(u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0]) for u in aa for v in ab]
            delta = tuple(x-y for x,y in zip(ca, cb))
            for axis in axes:
                length = math.sqrt(dot(axis, axis))
                if length < 1e-10:
                    continue
                axis = tuple(x/length for x in axis)
                bound = sum(h*abs(dot(axis,v)) for h,v in zip(ha,aa))+sum(h*abs(dot(axis,v)) for h,v in zip(hb,ab))
                if abs(dot(delta,axis)) >= bound-1e-8:
                    return False
            return True
        for i, (name, a) in enumerate(obbs.items()):
            for other, b in list(obbs.items())[i+1:]:
                if name[0]!=other[0] and frozenset((name[0],other[0])) not in excluded:
                    self.assertFalse(overlaps(a,b), (name,other))
        self.assertFalse(overlaps(obbs[('gripper_left_finger',0)], obbs[('gripper_right_finger',0)]))

    def test_wheel_geometry_and_initial_pose(self):
        transforms = tree_fk(self.xml, self.profile['initial_joint_positions'])
        for name, x, y in [('fl', .103, .097), ('fr', .103, -.097), ('rl', -.103, .097), ('rr', -.103, -.097)]:
            center = point(transforms['wheel_'+name+'_link'])
            self.assertEqual(center, (x, y, .04325))
            self.assertAlmostEqual(center[2]+.005-.04825, 0.)
            self.assertEqual(floats(self.joints['wheel_'+name].find('axis').attrib['xyz']), [0, 1, 0])
        actual = point(transforms['tool_tcp'])
        for i, value in enumerate(actual):
            self.assertAlmostEqual(value+self.profile['initial_base_pose']['position_m'][i], self.profile['initial_tool_tcp_world_m'][i], places=12)


if __name__ == '__main__':
    unittest.main()
