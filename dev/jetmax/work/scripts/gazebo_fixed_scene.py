"""Generate a Harmonic / Bullet Featherstone world from the audited JetMax MJCF and frozen matrix fixtures."""
from copy import deepcopy
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


def tag(parent, kind, value=None, **attrs):
    node = ET.SubElement(parent, kind, attrs)
    if value is not None:
        node.text = str(value)
    return node


def numbers(seq):
    return ' '.join(format(float(v), '.16g') for v in seq)


def values(node, attr, default='0 0 0'):
    return np.fromstring(node.get(attr, default), sep=' ')


def pose(node, source, relative_to=None):
    attrs = {'relative_to': relative_to} if relative_to else {}
    if 'quat' in source.attrib:
        w, x, y, z = values(source, 'quat')
        euler = Rotation.from_quat([x, y, z, w]).as_euler('xyz')
    else:
        # Source compiler eulerseq=XYZ is extrinsic xyz, as is SDF RPY.
        euler = values(source, 'euler')
    tag(node, 'pose', numbers([*values(source, 'pos'), *euler]), **attrs)


def shape(parent, geom, meshes, assets):
    kind = geom.get('type')
    node = tag(tag(parent, 'geometry'), kind)
    size = values(geom, 'size')
    if kind == 'box':
        tag(node, 'size', numbers(2 * size))
    elif kind == 'cylinder':
        tag(node, 'radius', size[0])
        tag(node, 'length', 2 * size[1])
    elif kind == 'mesh':
        item = meshes[geom.get('mesh')]
        tag(node, 'uri', (assets / 'meshes' / item.get('file')).resolve().as_uri())
        tag(node, 'scale', item.get('scale'))
    elif kind == 'plane':
        tag(node, 'normal', '0 0 1')
        tag(node, 'size', numbers(2 * size[:2]))
    else:
        raise ValueError(f'Unknown geometry {kind}')


def contact_masks(robot, source):
    # SDF collides two bodies iff their masks share a bit. Cover the allowed
    # pair graph by cliques to preserve the source exclusions in 16 bits.
    names = sorted(b.get('name') for b in robot.iter('body')
                   if b.find("geom[@class='collision']") is not None)
    names += ['ground', 'red_cube', 'table', 'test_obstacle']
    exclusions = {frozenset((e.get('body1'), e.get('body2'))) for e in source.findall('contact/exclude')}
    exclusions.update(frozenset(('ground', n)) for n in names if n.startswith('wheel_'))
    adjacency = {n: {m for m in names if n != m and frozenset((n, m)) not in exclusions} for n in names}
    cliques = []

    def enumerate_cliques(chosen, remaining, excluded):
        if not remaining and not excluded:
            cliques.append(frozenset(chosen))
            return
        pivot = max(sorted(remaining | excluded), key=lambda n: len(remaining & adjacency[n]))
        for n in sorted(remaining - adjacency[pivot]):
            enumerate_cliques(chosen | {n}, remaining & adjacency[n], excluded & adjacency[n])
            remaining.remove(n)
            excluded.add(n)
    enumerate_cliques(set(), set(names), set())

    def pairs(c): return {tuple(sorted((a, b))) for a in c for b in c if a < b}
    uncovered = {(a, b) for a in names for b in adjacency[a] if a < b}
    candidates = [(c, pairs(c)) for c in cliques]
    masks = dict.fromkeys(names, 0)
    bit = 1
    while uncovered:
        chosen, edges = max(candidates, key=lambda candidate: len(candidate[1] & uncovered))
        if bit > 32768:
            raise ValueError('Collision pair table exceeds SDF bitmask capacity')
        for n in chosen:
            masks[n] |= bit
        uncovered -= edges
        bit <<= 1
    return masks


def camera_pose(source):
    right, up = values(source, 'xyaxes').reshape(2, 3)
    # SDF camera X forward, Y left, Z up. MJCF camera X right, Y up, -Z forward.
    rotation = np.column_stack((-np.cross(right, up), -right, up))
    return np.r_[values(source, 'pos'), Rotation.from_matrix(rotation).as_euler('xyz')]


def build_world(work, assets, case, hz, path, *, fixed_wrist=True):
    work, assets, path = Path(work), Path(assets), Path(path)
    source = ET.parse(assets / 'jetmax.xml').getroot()
    profile = json.loads((assets / 'robot_profile.json').read_text())
    base = source.find("worldbody/body[@name='base_link']")
    masks = contact_masks(base, source)
    meshes = {n.get('name'): n for n in source.findall('asset/mesh')}
    couplings = {n.get('joint1'): n for n in source.findall('equality/joint')}
    sdf = ET.Element('sdf', version='1.11')
    world = tag(sdf, 'world', name='jetmax')
    for system in ['Physics', 'Sensors', 'Contact', 'SceneBroadcaster', 'UserCommands']:
        filename = {'SceneBroadcaster': 'scene-broadcaster',
                    'UserCommands': 'user-commands'}.get(system, system.lower())
        plugin = tag(world, 'plugin', filename='gz-sim-' + filename +
                     '-system', name='gz::sim::systems::' + system)
        if system == 'Sensors':
            tag(plugin, 'render_engine', 'ogre2')
    physics = tag(world, 'physics', name='bullet_featherstone', type='bullet')
    tag(physics, 'max_step_size', format(1 / hz, '.17g'))
    tag(physics, 'real_time_factor', 1)
    tag(world, 'gravity', source.find('option').get('gravity'))
    scene = tag(world, 'scene')
    tag(scene, 'ambient', '.8 .8 .8 1')
    tag(scene, 'background', '.7 .7 .7 1')
    tag(scene, 'shadows', 'false')
    light = tag(world, 'light', type='directional', name='sun')
    tag(light, 'direction', '-.3 .2 -1')
    tag(light, 'diffuse', '.6 .6 .6 1')
    tag(light, 'cast_shadows', 'false')
    robot = tag(world, 'model', name='jetmax')
    tag(robot, 'self_collide', 'true')

    def geometry(link, g, mode, body):
        node = tag(link, mode, name=g.get('name') + ('_' + mode if g.get('class') is None else ''))
        pose(node, g)
        shape(node, g, meshes, assets)
        if mode == 'visual':
            material = tag(node, 'material')
            color = g.get('rgba', '.6 .6 .6 1')
            tag(material, 'diffuse', color)
            tag(material, 'ambient', color)
            tag(material, 'specular', '0 0 0 1')
        else:
            surface = tag(node, 'surface')
            tag(tag(surface, 'contact'), 'collide_bitmask', masks[body])
            ode = tag(tag(surface, 'friction'), 'ode')
            mu = values(g, 'friction', '1 .005 .0001')[0]
            tag(ode, 'mu', mu)
            tag(ode, 'mu2', mu)
            if 'mu' in case.get('physics',{}) and body in ('red_cube','gripper_left_finger','gripper_right_finger'):
                # Bullet Featherstone reads <bullet> and stores a link-wide material.
                # Its symmetric contact coefficient is a product of the two bodies.
                coefficient=math.sqrt(case['physics']['mu'])
                bullet=tag(surface.find('friction'),'bullet')
                tag(bullet,'friction',coefficient)
                tag(bullet,'friction2',coefficient)
        return node

    def sensor(link, c):
        name = c.get('name')
        s = tag(link, 'sensor', name=name, type='camera')
        tag(s, 'pose', numbers(camera_pose(c)))
        tag(s, 'topic', '/jetmax/camera/' + name + ('/image' if name == 'base' else ''))
        tag(s, 'update_rate', '30')
        tag(s, 'always_on', 'true')
        tag(s, 'visualize', 'false')
        cam = tag(s, 'camera')
        width, height = map(int, c.get('resolution').split())
        hfov = 2 * math.atan(math.tan(math.radians(float(c.get('fovy')) / 2)) * width / height)
        tag(cam, 'horizontal_fov', hfov)
        im = tag(cam, 'image')
        tag(im, 'width', width)
        tag(im, 'height', height)
        tag(im, 'format', 'R8G8B8')
        clip = tag(cam, 'clip')
        tag(clip, 'near', '.005')
        tag(clip, 'far', '3')
        if name == 'base':
            depth = deepcopy(s)
            depth.set('name', 'base_depth')
            depth.set('type', 'depth_camera')
            depth.find('topic').text = '/jetmax/camera/base/depth_image'
            link.append(depth)

    def inertia(link, inert):
        i = tag(link, 'inertial')
        pose(i, inert)
        tag(i, 'mass', inert.get('mass'))
        ii = tag(i, 'inertia')
        diagonal = values(inert, 'diaginertia')
        for key, value in zip(('ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz'), (*diagonal, 0, 0, 0)):
            tag(ii, key, value)
    markers = []

    def body(b, parent='world'):
        name = b.get('name')
        link = tag(robot, 'link', name=name)
        pose(link, b, parent if parent != 'world' else '__model__')
        inertia(link, b.find('inertial'))
        for g in b.findall('geom'):
            geometry(link, g, g.get('class'), name)
        for marker in markers:
            if name == 'gripper_' + marker['side'] + '_finger':
                g = ET.Element('geom', {'name': marker['name'], 'pos': numbers(marker['center']), 'size': numbers(np.array(
                    marker['size']) / 2), 'type': 'box', 'class': 'visual', 'rgba': numbers([*(np.array(marker['rgb']) / 255), 1])})
                geometry(link, g, 'visual', name)
        for c in b.findall('camera'):
            sensor(link, c)
        j = b.find('joint')
        is_fixed = j is None or (fixed_wrist and j.get('name') == 'tool_yaw')
        jname = ('tool_mount_fixed' if j is not None else 'fix_' + name) if is_fixed else j.get('name')
        joint = tag(robot, 'joint', name=jname, type='fixed' if is_fixed else 'revolute')
        tag(joint, 'parent', parent)
        tag(joint, 'child', name)
        if not is_fixed:
            axis = tag(joint, 'axis')
            tag(axis, 'xyz', j.get('axis'))
            limit = tag(axis, 'limit')
            lower, upper = values(j, 'range', '-1e16 1e16')
            tag(limit, 'lower', lower)
            tag(limit, 'upper', upper)
            if jname in profile['joint_limits']:
                jl = profile['joint_limits'][jname]
                tag(limit, 'effort', jl['effort'])
                tag(limit, 'velocity', jl['velocity'])
            tag(tag(axis, 'dynamics'), 'friction', j.get('frictionloss', '0'))
            if jname in couplings:
                e = couplings[jname]
                coeff = values(e, 'polycoef')
                m = tag(axis, 'mimic', joint=e.get('joint2'))
                tag(m, 'multiplier', coeff[1])
                tag(m, 'offset', coeff[0])
                tag(m, 'reference', 0)
        for child in b.findall('body'):
            body(child, name)
    body(base)
    third = tag(world, 'model', name='third_rig')
    tag(third, 'static', 'true')
    sensor(tag(third, 'link', name='mount'), source.find("worldbody/camera[@name='third']"))
    fixtures = ['ground', 'table', 'red_cube'] + \
        (['test_obstacle'] if case['neighbor'] or not fixed_wrist else [])
    if not fixed_wrist:
        fixtures.append('place_region')
        masks['place_region'] = masks['table']
    for name in fixtures:
        model = tag(world, 'model', name=name)
        tag(model, 'static', str(name != 'red_cube').lower())
        link = tag(model, 'link', name='body')
        if name == 'ground':
            g = source.find("worldbody/geom[@name='ground']")
        else:
            b = source.find(f"worldbody/body[@name='{name}']")
            g = b.find('geom')
            if name == 'red_cube':
                length, width, height = case['dimensions_m']
                b.set('pos', numbers([*case['world_xy_m'], .15 + height / 2]))
                b.set('euler', numbers([0, 0, math.radians(case['yaw_deg'])]))
                g.set('type', case['shape'])
                physics=case.get('physics',{})
                mass = physics.get('mass_kg',float(b.find('inertial').get('mass')))
                b.find('inertial').set('mass',numbers([mass]))
                b.find('inertial').set('pos',numbers(physics.get('com_offset_m',[0.,0.,0.])))
                if case['shape'] == 'cylinder':
                    r = width / 2
                    g.set('size', numbers([r, height / 2]))
                    a = mass * (3 * r * r + height * height) / 12
                    d = [a, a, mass * r * r / 2]
                else:
                    g.set('size', numbers(np.array([length, width, height]) / 2))
                    d = mass / 12 * np.array([width**2 + height**2, length **
                                              2 + height**2, length**2 + width**2])
                b.find('inertial').set('diaginertia', numbers(d))
                inertia(link, b.find('inertial'))
            pose(model, b)
        geometry(link, g, 'visual', name)
        collider = geometry(link, g, 'collision', name)
        if name == 'red_cube':
            s = tag(link, 'sensor', name='object_contacts', type='contact')
            tag(s, 'topic', '/jetmax/contact/object')
            tag(s, 'always_on', 'true')
            tag(tag(s, 'contact'), 'collision', collider.get('name'))
    ET.indent(sdf)
    ET.ElementTree(sdf).write(path, encoding='utf-8', xml_declaration=True)
