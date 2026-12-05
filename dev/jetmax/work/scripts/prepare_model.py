#!/usr/bin/env python3
"""Build the pinned, camera-free JetMax + approximate JetAuto model offline.

Run from the isolated checkout: python3 dev/jetmax/work/scripts/prepare_model.py.
All source bytes are verified against evidence/s2/assets.json before generation.
--download restores only missing pinned files; it never imports upstream code,
runs xacro, installs a package, or starts ROS/Isaac. URDF mesh paths are relative
to robot.urdf. The companion absolute-path URDF supports importers that do not
resolve relative mesh paths. Model geometry and drive limits are simulation
assumptions, not measured hardware specifications.
"""
from __future__ import annotations
import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
import struct
import urllib.request
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[4]
EXPECTED_ROOT = Path('/home/sssxy/Projects/AstrEX_worktrees/jetmax-ros2-isaac')
MODEL = ROOT / 'dev/jetmax/work/models/jetmax_composite'
CONFIG = ROOT / 'dev/jetmax/work/config/robot_profile.json'
EVIDENCE = ROOT / 'dev/jetmax/evidence/s2'
GREEN = {'type': 'geared_large', 'pivot_half_span': .016, 'contact_inward': .016,
         'contact_down': .066, 'pivot_depth': .016, 'pad_center_inward': .015,
         'max_width': .132, 'tcp_down': .082}
GREEN_MAX_Q = math.asin((.132/2-.016)/math.hypot(.016,.066))+math.atan2(.016,.066)
GREEN_INITIAL_Q = math.asin((.050/2-.016)/math.hypot(.016,.066))+math.atan2(.016,.066)
# Approximate jaw outline, inferred from official photographs, in pivot-local Y/Z.
JAW_POLYGON = [(0,-.012),(.010,-.010),(.0125,.002),(.009,.015),
               (.0125,.024),(.0125,.052),(-.003,.071),(-.014,.072),
               (-.016,.069),(-.016,.064),(-.002,.050),(-.002,.026),
               (-.010,.018),(-.010,.004)]
LIMITS = {
    'arm_base': (-math.radians(120), math.radians(120), .6, 1.2, 3.),
    'arm_shoulder': (-math.radians(48), 1.2, .5, 1.2, 3.),
    'arm_elbow': (-math.radians(7.2), 1.35, .6, 1.2, 2.),
    'tool_yaw': (-math.pi/2, math.pi/2, .8, 1.2, 1.),
    'gripper_drive': (0., GREEN_MAX_Q, .8, 1.2, .6),
}


def nums(values):
    return ' '.join(format(x, '.15g') for x in values)


def origin(parent, xyz=(0, 0, 0), rpy=(0, 0, 0)):
    ET.SubElement(parent, 'origin', xyz=nums(xyz), rpy=nums(rpy))


def inertia(link, mass, size=(.01, .01, .01), xyz=(0, 0, 0)):
    block = ET.SubElement(link, 'inertial')
    origin(block, xyz)
    ET.SubElement(block, 'mass', value=str(mass))
    x, y, z = size
    ET.SubElement(block, 'inertia', ixx=str(mass*(y*y+z*z)/12),
                  iyy=str(mass*(x*x+z*z)/12), izz=str(mass*(x*x+y*y)/12),
                  ixy='0', ixz='0', iyz='0')


def shape(link, kind, geometry, xyz=(0, 0, 0), rpy=(0, 0, 0), color=(.15, .2, .25, 1)):
    node = ET.SubElement(link, kind)
    origin(node, xyz, rpy)
    geom = ET.SubElement(node, 'geometry')
    tag, attrs = geometry
    ET.SubElement(geom, tag, **attrs)
    if kind == 'visual':
        material = ET.SubElement(node, 'material', name='')
        ET.SubElement(material, 'color', rgba=nums(color))
    return node


def box(link, kind, size, xyz=(0, 0, 0), color=(.15, .2, .25, 1)):
    return shape(link, kind, ('box', {'size': nums(size)}), xyz, color=color)


def mesh(link, filename, xyz=(0, 0, 0), rpy=(0, 0, 0), scale=(1, 1, 1), color=(.12, .55, .18, 1)):
    shape(link, 'visual', ('mesh', {'filename': 'meshes/'+filename, 'scale': nums(scale)}), xyz, rpy, color)


def link(robot, name, mass=None, size=(.01, .01, .01), xyz=(0, 0, 0)):
    node = ET.SubElement(robot, 'link', name=name)
    if mass is not None:
        inertia(node, mass, size, xyz)
    return node


def joint(robot, name, parent, child, xyz=(0, 0, 0), rpy=(0, 0, 0), axis=(0, 1, 0), mimic=None, continuous=False, limit=None):
    moving = name in LIMITS or mimic is not None or continuous
    node = ET.SubElement(robot, 'joint', name=name, type=('continuous' if continuous else 'revolute') if moving else 'fixed')
    ET.SubElement(node, 'parent', link=parent)
    ET.SubElement(node, 'child', link=child)
    origin(node, xyz, rpy)
    if moving:
        ET.SubElement(node, 'axis', xyz=nums(axis))
        lo, hi, vel, accel, effort = limit or LIMITS.get(name, (-3.2, 3.2, 1., 1.2, 1.))
        attrs = {'velocity': str(vel), 'effort': str(effort)}
        if not continuous:
            attrs.update(lower=str(lo), upper=str(hi))
        ET.SubElement(node, 'limit', **attrs)
        ET.SubElement(node, 'dynamics', damping='.05', friction='.01')
    if mimic:
        ET.SubElement(node, 'mimic', joint=mimic[0], multiplier=str(mimic[1]), offset=str(mimic[2]))
    return node


def copy_sources(download=False):
    manifest = json.loads((EVIDENCE/'assets.json').read_text())
    green_manifest=json.loads((EVIDENCE/'green_gripper_sources.json').read_text())
    for row in manifest['assets']+green_manifest['sources']:
        path = ROOT/row['path']
        if not path.exists() and download:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(urllib.request.urlopen(row['url'], timeout=30).read())
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != row['sha256']:
            raise ValueError('Pinned asset is missing or changed: '+row['path'])
    meshdir = MODEL/'meshes'
    meshdir.mkdir(parents=True, exist_ok=True)
    selected = ['Link1.STL', 'Link2.STL', 'Link3.STL', 'Link4.STL',
                'Link5.STL', 'Link6.STL', 'Link7.STL', 'Link9.STL', 'base_link.stl',
                'wheel_left_front_link.stl', 'wheel_right_front_link.stl',
                'wheel_left_back_link.stl', 'wheel_right_back_link.stl']
    for name in selected:
        source = list((MODEL/'sources').rglob(name))
        if len(source) != 1:
            raise ValueError('Ambiguous mesh source: '+name)
        shutil.copyfile(source[0], meshdir/name)


def write_jaw_mesh(filename, sign):
    """Triangulate two thin plates from the inferred photographed silhouette.

    This is original procedural geometry, not manufacturer CAD. Collision uses
    separate bars and pads; the visual mesh never serves as an unverified hull.
    """
    polygon = JAW_POLYGON
    def cross(a, b, c):
        return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    ids = list(range(len(polygon)))
    if sum(polygon[i][0]*polygon[(i+1)%len(ids)][1]-polygon[(i+1)%len(ids)][0]*polygon[i][1] for i in ids) < 0:
        ids.reverse()
    triangles = []
    while len(ids) > 3:
        for k, b in enumerate(ids):
            a, c = ids[k-1], ids[(k+1)%len(ids)]
            if cross(polygon[a], polygon[b], polygon[c]) <= 1e-12:
                continue
            def inside(v):
                return min(cross(polygon[a],polygon[b],v),cross(polygon[b],polygon[c],v),cross(polygon[c],polygon[a],v)) >= -1e-12
            if any(inside(polygon[i]) for i in ids if i not in (a,b,c)):
                continue
            triangles.append((a,b,c)); ids.remove(b); break
        else:
            raise ValueError('Jaw polygon cannot be triangulated')
    triangles.append(tuple(ids))
    faces = []
    for lo, hi in [(-.030,-.0275),(.0275,.030)]:
        verts = [(x,sign*y,z) for x in (lo,hi) for y,z in polygon]
        n = len(polygon)
        for a,b,c in triangles:
            faces.extend([(verts[c],verts[b],verts[a]), (verts[a+n],verts[b+n],verts[c+n])])
        for i in range(n):
            j=(i+1)%n
            faces.extend([(verts[i],verts[j],verts[j+n]),(verts[i],verts[j+n],verts[i+n])])
    payload = bytearray(b'JetMax green large approximate procedural plates'.ljust(80,b' '))
    payload.extend(struct.pack('<I',len(faces)))
    for vertices in faces:
        if sign < 0:
            vertices = tuple(reversed(vertices))
        a,b,c = vertices
        u=[b[i]-a[i] for i in range(3)]; v=[c[i]-a[i] for i in range(3)]
        normal=[u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0]]
        norm=math.sqrt(sum(t*t for t in normal))
        payload.extend(struct.pack('<12fH',*(t/norm for t in normal),*a,*b,*c,0))
    (MODEL/'meshes'/filename).write_bytes(payload)


def axle(body, xyz, radius=.012, length=.008, color=(.65,.67,.69,1)):
    shape(body,'visual',('cylinder',{'radius':str(radius),'length':str(length)}),xyz,(math.pi/2,0,0),color)


def collision_bar(body, start, end, width, depth):
    """Box along a Y/Z segment; X is the plate depth direction."""
    delta=[end[i]-start[i] for i in range(3)]
    center=tuple((start[i]+end[i])/2 for i in range(3))
    length=math.hypot(delta[1],delta[2])
    shape(body,'collision',('box',{'size':nums((depth,width,length))}),center,(-math.atan2(delta[1],delta[2]),0,0))


def build():
    robot = ET.Element('robot', name='jetmax_mecanum_lab')
    robot.append(ET.Comment('Generated by prepare_model.py. Approximate simulation model; see robot_profile.json and evidence/s2.'))
    base = link(robot, 'base_link', 2.0, (.27, .145, .105), (0, 0, .084))
    # Source body is narrowed to fit the explicitly selected 0.194 m track.
    mesh(base, 'base_link.stl', scale=(.91, .70, .93), color=(.16, .38, .24, 1))
    box(base, 'collision', (.27, .145, .105), (0, 0, .084))
    for short, source, x, y in [('fl', 'left_front', .103, .097), ('fr', 'right_front', .103, -.097),
                                 ('rl', 'left_back', -.103, .097), ('rr', 'right_back', -.103, -.097)]:
        body = link(robot, 'wheel_'+short+'_link', .1, (.0965, .04, .0965))
        # Wheel source +Z is along its axle; canonical positive joint axis +Y.
        center_offset = .020835 if y > 0 else -.020835
        mesh(body, 'wheel_'+source+'_link.stl', (0, center_offset, 0), (-math.pi/2, 0, 0),
             (.04825/.049, .04825/.049, 1), (.08, .08, .09, 1))
        shape(body, 'collision', ('cylinder', {'radius': '.04825', 'length': '.04'}), rpy=(-math.pi/2, 0, 0))
        joint(robot, 'wheel_'+short, 'base_link', body.attrib['name'], (x, y, .04325),
              continuous=True, limit=(-math.pi, math.pi, 8., 10., 1.))
    mount = link(robot, 'arm_mount', .22, (.09, .09, .064273), (0, 0, .0321365))
    for kind in ('visual', 'collision'):
        shape(mount, kind, ('cylinder', {'radius': '.045', 'length': '.064273'}), (0, 0, .0321365))
    joint(robot, 'arm_mount_fixed', 'base_link', 'arm_mount', (0, 0, .15))
    rotor = link(robot, 'arm_rotor', .18, (.08, .07, .04), (0, 0, .018))
    mesh(rotor, 'Link1.STL', rpy=(0, 0, math.pi/2))
    shape(rotor, 'collision', ('cylinder', {'radius': '.042', 'length': '.04'}), (0, 0, .018))
    joint(robot, 'arm_base', 'arm_mount', 'arm_rotor', (0, 0, .064273), axis=(0, 0, 1))
    # The source meshes carry the physical bars. The SDK lengths set the
    # centerline FK; sub-millimetre CAD skew is explicitly normalized below.
    for y in (-.035,.035):
        box(rotor,'visual',(.032,.025,.039),(.00814,y,.020127),(.08,.085,.09,1))
    upper = link(robot, 'arm_upper', .12, (.016,.015,.1284), (0,.00336,.0642))
    mesh(upper,'Link2.STL',(0,-.0041395,0),rpy=(0,0,math.pi/2))
    box(upper,'collision',(.014,.010,.116),(0,.00336,.0642))
    for z in (0,.1284):
        axle(upper,(0,.002,z))
    joint(robot,'arm_shoulder','arm_rotor','arm_upper',(.00814,0,.0844-.064273))
    rocker=link(robot,'arm_elbow_frame',.025,(.08,.005,.025),(0,.0257,.012))
    mesh(rocker,'Link4.STL',(0,.0281675,.00008),rpy=(0,0,math.pi/2))
    box(rocker,'collision',(.076,.005,.022),(0,.0256675,.012))
    joint(robot,'shoulder_level','arm_upper','arm_elbow_frame',(0,0,.1284),
          mimic=('arm_shoulder',-1,0),limit=(-1.2,math.radians(48),.5,1.2,3.))
    forearm=link(robot,'arm_forearm',.10,(.138,.023,.018),(.069,.004,.005))
    mesh(forearm,'Link3.STL',(0,-.0075277,0),rpy=(0,0,math.pi/2))
    box(forearm,'collision',(.130,.014,.016),(.069,.004,.005))
    for x in (0,.138):
        axle(forearm,(x,.004,0),radius=.010,length=.025)
    joint(robot,'arm_elbow','arm_elbow_frame','arm_forearm')
    wrist=link(robot,'arm_wrist_level',.035,(.025,.035,.018))
    box(wrist,'visual',(.025,.035,.018))
    box(wrist,'collision',(.025,.035,.018))
    # Link8's upstream visual is the excluded suction assembly. A rigid inferred
    # wrist bracket visibly closes the restored Link9 support at its pivot.
    bracket_length=math.hypot(.034122,.024493)
    for kind in ('visual','collision'):
        shape(wrist,kind,('box',{'size':nums((bracket_length,.006,.010))}),
              (.034122/2,.0241673,.024493/2),(0,-math.atan2(.024493,.034122),0),(.12,.55,.18,1))
        box(wrist,kind,(.012,.030,.010),(0,.012,0),(.12,.55,.18,1))
    axle(wrist,(.034122,.0241673,.024493),radius=.009,length=.010)
    joint(robot,'forearm_level','arm_forearm','arm_wrist_level',(.138,0,0),
          mimic=('arm_elbow',-1,0),limit=(-1.35,math.radians(7.2),.6,1.2,2.))
    rear=link(robot,'arm_upper_rear',.035,(.014,.006,.1284),(0,.003,.0642))
    mesh(rear,'Link5.STL',rpy=(0,0,math.pi/2))
    box(rear,'collision',(.014,.006,.116),(0,.003,.0642))
    joint(robot,'upper_rear_follow','arm_rotor','arm_upper_rear',(-.026256,.018067,.044437),
          mimic=('arm_shoulder',1,0),limit=LIMITS['arm_shoulder'])
    crank=link(robot,'arm_elbow_crank',.025,(.0432,.006,.012),(-.0216,-.00325,0))
    mesh(crank,'Link6.STL',rpy=(0,0,math.pi/2))
    box(crank,'collision',(.0432,.006,.012),(-.0216,-.00325,0))
    axle(crank,(0,-.008,0))
    joint(robot,'elbow_crank_follow','arm_rotor','arm_elbow_crank',(.00814,-.0060277,.020127),
          mimic=('arm_elbow',1,0),limit=LIMITS['arm_elbow'])
    # URDF mimic accepts one input, so q2-q3 uses two exact revolute transforms.
    # This virtual frame has explicit simulation-only mass and no geometry.
    link(robot,'arm_crank_level_frame',.001,(.002,.002,.002))
    joint(robot,'crank_level','arm_elbow_crank','arm_crank_level_frame',(-.0432,0,0),
          mimic=('arm_elbow',-1,0),limit=(-1.35,math.radians(7.2),.6,1.2,2.))
    transfer=link(robot,'arm_transfer_bar',.035,(.012,.006,.1284),(0,.0031,.0642))
    mesh(transfer,'Link7.STL',rpy=(0,0,math.pi/2))
    box(transfer,'collision',(.012,.006,.116),(0,.0031,.0642))
    joint(robot,'transfer_bar_follow','arm_crank_level_frame','arm_transfer_bar',
          mimic=('arm_shoulder',1,0),limit=LIMITS['arm_shoulder'])
    parallel=link(robot,'arm_forearm_parallel',.035,(.138,.006,.012),(-.069,-.003,0))
    mesh(parallel,'Link9.STL',rpy=(0,0,math.pi/2))
    box(parallel,'collision',(.130,.006,.012),(-.069,-.003,0))
    axle(parallel,(0,-.003,0),radius=.008,length=.008)
    joint(robot,'forearm_parallel_follow','arm_wrist_level','arm_forearm_parallel',(.034122,.0241673,.024493),
          mimic=('arm_elbow',1,0),limit=LIMITS['arm_elbow'])
    tool=link(robot,'tool_rotor',.025,(.025,.025,.012))
    shape(tool,'visual',('cylinder',{'radius':'.012','length':'.012'}),(0,0,-.006))
    joint(robot,'tool_yaw','arm_wrist_level','tool_rotor',(.0168,0,0),axis=(0,0,1))
    # Green SKU21070099: original procedural two-jaw dimensional proxy.
    # 136 g is official total including servo; provisional split is 86+25+25 g.
    palm=link(robot,'gripper_mount',.086,(.056,.032,.026),(0,0,.008))
    box(palm,'visual',(.052,.032,.003),(0,0,.0015),(.45,.47,.49,1))
    box(palm,'visual',(.040,.020,.020),(0,0,.010),(.07,.075,.08,1))
    box(palm,'collision',(.052,.030,.018),(0,0,.009))
    for x in (-.02875,.02875):
        box(palm,'visual',(.0025,.048,.016),(x,0,.008),(.10,.55,.12,1))
    joint(robot,'gripper_mount_fixed','tool_rotor','gripper_mount',rpy=(math.pi,0,0))
    link(robot,'tool_tcp',.001,(.002,.002,.002))
    joint(robot,'tool_tcp_fixed','gripper_mount','tool_tcp',(0,0,GREEN['tcp_down']))
    for side,sign in [('left',1),('right',-1)]:
        name='gripper_'+side+'_finger'
        finger=link(robot,name,.025,(.060,.029,.084),(0,sign*.001,.030))
        filename='green_large_'+side+'_jaw.stl'
        write_jaw_mesh(filename,sign)
        mesh(finger,filename,color=(.10,.57,.12,1))
        # Rounded gear disks and pivot screws are visual approximations. The
        # exact opposite mimic represents gearing, not a tooth-contact solver.
        for x in (-.027,.027):
            shape(finger,'visual',('cylinder',{'radius':'.012','length':'.003'}),(x,0,0),(0,math.pi/2,0),(.10,.52,.12,1))
            shape(finger,'visual',('cylinder',{'radius':'.0035','length':'.007'}),(x,0,0),(0,math.pi/2,0),(.65,.67,.69,1))
            for tooth in range(-3,4):
                angle=tooth*math.radians(12)
                shape(finger,'visual',('box',{'size':nums((.003,.003,.003))}),
                      (x,-sign*.0145*math.cos(angle),.0145*math.sin(angle)),
                      (-sign*angle,0,0),(.10,.52,.12,1))
        box(finger,'visual',(.052,.002,.012),(0,-sign*.015,.066),(.12,.13,.14,1))
        box(finger,'collision',(.052,.002,.012),(0,-sign*.015,.066))
        box(finger,'visual',(.055,.006,.006),(0,sign*.006,.030),(.10,.57,.12,1))
        # Thin plate rails preserve the hollow hexagonal outline in collision.
        # Pads are the only full-depth fingertip collision solids.
        for x in (-.02875,.02875):
            for (y1,z1),(y2,z2) in [((.002,.005),(.005,.025)),((.005,.025),(.005,.051)),((.005,.051),(-.012,.068))]:
                collision_bar(finger,(x,sign*y1,z1),(x,sign*y2,z2),.008,.0025)
        if sign==1:
            joint(robot,'gripper_drive','gripper_mount',name,(0,.016,.016),axis=(-1,0,0))
        else:
            joint(robot,'gripper_opposite','gripper_mount',name,(0,-.016,.016),axis=(-1,0,0),
                  mimic=('gripper_drive',-1,0),limit=(-GREEN_MAX_Q,0,.8,1.2,.6))
    return robot


def profile(robot):
    active = list(LIMITS)
    positions = dict.fromkeys(active + ['wheel_fl', 'wheel_fr', 'wheel_rl', 'wheel_rr'], 0.)
    positions['gripper_drive'] = GREEN_INITIAL_Q
    couplings = {}
    for node in robot.findall('joint'):
        m = node.find('mimic')
        if m is not None:
            couplings[node.attrib['name']] = {'joint': m.attrib['joint'], 'multiplier': float(m.attrib['multiplier']), 'offset': float(m.attrib['offset'])}
            positions[node.attrib['name']] = float(m.attrib['multiplier'])*positions[m.attrib['joint']] + float(m.attrib['offset'])
    return {
        'model_revision': 'green-large-v2', 'model_name': 'jetmax_mecanum_lab', 'model_status': 'APPROXIMATE_STATIC_GENERATED_NOT_SIMULATION_VALIDATED',
        'arm_joint_names': active[:4], 'gripper_joint_names': active[4:],
        'joint_limits': {n: dict(zip(('lower', 'upper', 'velocity', 'acceleration', 'effort'), lim)) for n, lim in LIMITS.items()},
        'gripper_touch_links': ['gripper_left_finger', 'gripper_right_finger'],
        'allowed_support_contacts': [['red_cube', 'table'], ['red_cube', 'place_region']],
        'group_name': 'jetmax_arm', 'base_frame': 'base_link', 'tcp_frame': 'tool_tcp',
        'arm_action': '/jetmax_sim/arm_controller/follow_joint_trajectory',
        'gripper_action': '/jetmax_sim/gripper_controller/gripper_cmd', 'moveit_namespace': '/jetmax_sim',
        'velocity_scale': .15, 'acceleration_scale': .15, 'state_age': .2, 'lease_seconds': .5,
        'stop_window': .5, 'stop_velocity': .02, 'planner_budget': 2., 'start_tolerance': .02,
        'gripper_velocity': .4, 'initial_joint_positions': positions, 'mimic_joints': couplings,
        'initial_base_pose': {'position_m': [0., 0., .005], 'quaternion_wxyz': [1., 0., 0., 0.]},
        'initial_tool_tcp_world_m': [.16294, 0., .2858], 'initial_gripper_width_m': .050,
        'base': {'model': 'ideal_holonomic', 'wheel_diameter_m': .0965, 'wheelbase_m': .206,
                 'track_m': .194, 'wheel_order': ['wheel_fl', 'wheel_fr', 'wheel_rl', 'wheel_rr'],
                 'max_linear_velocity': .10, 'max_angular_velocity': .4,
                 'root_is_unfixed': True, 'urdf_root_strategy': 'unfixed root link; no world joint',
                 'initial_isaac_import_fix_base': True, 'runtime_base_strategy': 'coordinator-owned ideal_holonomic fixed-base parent motion',
                 'physics_contact_traction_validated': False},
        'arm_geometry': {'base_height': .0844, 'shoulder_radius': .00814, 'upper_arm': .1284,
                         'forearm': .138, 'tcp_radial': .0168, 'tcp_down': .082},
        'arm_mount': {'parent': 'base_link', 'child': 'arm_mount', 'xyz_m': [0., 0., .15], 'rpy_rad': [0., 0., 0.]},
        'arm_legacy_mapping': {'alpha1_deg': 'degrees(arm_base)+120', 'alpha2_deg': 'degrees(arm_shoulder)+90',
                               'alpha3_deg': 'degrees(arm_elbow)', 'source_gazebo_visual_yaw_rad': math.pi/2},
        'gripper_geometry': dict(GREEN),
        'gripper_geometry_metadata': {
            'product': 'Hiwonder green robot gripper SKU21070099',
            'source_url': 'https://www.hiwonder.com/products/green-robot-gripper',
            'source_record': 'dev/jetmax/evidence/s2/green_gripper_sources.json',
            'model_kind': 'original procedural dimensional proxy; no original CAD found',
            'topology': 'two rigid counterrotating geared jaws; one active joint and opposite 1:1 mimic',
            'official_dimensions_m': {'closed_height': .088, 'closed_width': .057, 'depth': .060, 'pivot_separation': .032, 'maximum_opening': .132},
            'official_mass_kg_including_servo': .136,
            'inferred_parameters': ['contact_inward','contact_down','pivot_depth','pad_center_inward','tcp_down','jaw contour','pad dimensions'],
            'jaw_outline_yz_m': JAW_POLYGON, 'jaw_plate_thickness_m': .0025,
            'drive_min_rad': 0., 'drive_max_rad': GREEN_MAX_Q,
            'width_formula': '2*(pivot_half_span-contact_inward*cos(q)+contact_down*sin(q))',
            'opening_convention': 'separation of inner-face midpoint references, not the minimum distance of rotated pad corners',
            'contact_reference_depth_formula_m': 'pivot_depth+contact_inward*sin(q)+contact_down*cos(q)',
            'pad_center_depth_formula_m': 'pivot_depth+pad_center_inward*sin(q)+contact_down*cos(q)',
            'pad_size_m': [.052,.002,.012], 'nominal_tcp_depth_m': .082,
            'contact_friction_assumption': 1.0, 'hardware_calibrated': False},
        'computational_frame_inertias': {'arm_crank_level_frame': {'mass_kg':.001,'box_size_m':[.002,.002,.002]},
                                         'tool_tcp': {'mass_kg':.001,'box_size_m':[.002,.002,.002]}},
        'arm_passive_source_mapping': {
            'Link4': {'target':'arm_elbow_frame','absolute_angle':'0'},
            'Link5': {'target':'arm_upper_rear','absolute_angle':'arm_shoulder'},
            'Link6': {'target':'arm_elbow_crank','absolute_angle':'arm_elbow'},
            'Link7': {'target':'arm_transfer_bar','absolute_angle':'arm_shoulder','relative_angle':'arm_shoulder-arm_elbow, split across crank_level and transfer_bar_follow'},
            'Link9': {'target':'arm_forearm_parallel','absolute_angle':'arm_elbow'}},
        'structural_collision_exclusions': [
            ['base_link','arm_mount'], ['arm_mount','arm_rotor'], ['arm_rotor','arm_upper'],
            ['arm_upper','arm_forearm'], ['arm_forearm','arm_wrist_level'],
            ['arm_wrist_level','gripper_mount'], ['arm_forearm','gripper_mount'],
            ['arm_elbow_crank','arm_transfer_bar'], ['arm_rotor','arm_transfer_bar'],
            ['arm_elbow_frame','arm_upper_rear']],
        'collision_policy': {
            'self_collision_enabled': True,
            'arm': 'source mesh visuals with per-bar slender box collision proxies; joint shafts overlap only at structural connections',
            'gripper': 'palm box, thin front/rear jaw rails and full-depth contact pads; no visual mesh hull or fake attachment',
            'exclusions_scope': 'adjacent links and the listed specific structural pairs only',
            'nonadjacent_restored_bar_reasons': {'arm_rotor:arm_transfer_bar': 'rotor cylinder proxy encloses the elbow-crank and lower transfer-bar pivot',
                                               'arm_elbow_frame:arm_upper_rear': 'rear upper bar meets the source Link4 elbow rocker pivot',
                                               'arm_elbow_crank:arm_transfer_bar': 'two physical bars meet across a computational level frame'}},
        'assumptions': [
            'All arm/base masses, box inertias, drive efforts and friction are provisional simulation values, not hardware measurements.',
            'JetAuto base visual is scaled x=.91,y=.70,z=.93; wheel radius changed .049 to .04825 m and wheel joints changed fixed to continuous.',
            'Ideal holonomic base does not model roller contact, slip or traction.',
            'JetMax source Link1-7 and Link9 meshes restore passive rods and joint supports. Black servo housings and silver pivot cylinders are inferred visual details.',
            'JetMax pedestal is a cylinder; the source electronics tray is omitted from this camera-free mobile assembly.',
            'Absolute upper/forearm angles use exact 1:1 mimic transforms. The two-input Link7 relative angle is represented by a level-frame cascade, without another independent DOF.',
            'JetMax CAD shoulder z=.085865, radial=.0081353 and upper=.12845 are normalized to SDK .0844,.00814,.1284 m; tiny CAD roll offsets are removed; physical bar lateral offsets are retained.',
            'Suction visual and vacuum plugin are absent. Upstream commented collision references missing Link8.STL; an inferred rigid wrist bracket connects the forearm and Link9 pivots and replaces its support geometry.',
            'Green large gripper uses official 88x57x60 mm envelope, 32 mm pivot spacing and 132 mm maximum opening; jaw contact offsets and contour are inferred, not original CAD or measured calibration.',
            'Green jaws rotate and their pads tilt; no parallel-finger leveling is claimed. Opening is inner-face reference-point separation; corner clearance can be smaller.',
            'Gripper TCP is fixed at .082 m nominal closed contact depth; actual pad center and contact reference depths vary with opening.',
            'Official gripper total 136 g including servo is provisionally distributed as palm 86 g and jaws 25 g each; hardware drive capacity is unverified.',
            'Empty computational frames arm_crank_level_frame and tool_tcp each have simulation-only mass 1 g and 2 mm box inertia to avoid importer fallback mass/inertia.',
            'Camera, lidar, microphone, screen and unused JetAuto arm are absent.',
            'No physical grasp, torque capability, trajectory clearance or revised Isaac import result is established by static model generation.'
        ],
        'license_observations': {'jetmax_description': 'package.xml license=TODO; no repository root license found at pinned commit',
                                 'jetauto_description': 'package.xml license=BSD; no repository root license found at pinned commit',
                                 'green_gripper': 'Official product photographs are reference material; no original CAD or CAD redistribution license found. New proxy meshes are generated by local code.'},
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--download', action='store_true')
    args = parser.parse_args()
    if ROOT != EXPECTED_ROOT or not Path.cwd().resolve().is_relative_to(ROOT):
        raise RuntimeError('Run only from the approved isolated checkout')
    copy_sources(args.download)
    robot = build()
    ET.indent(robot, space='  ')
    ET.ElementTree(robot).write(MODEL/'robot.urdf', encoding='utf-8', xml_declaration=True)
    data = profile(robot)
    from fixed_wrist_model import fixed_profile_data
    CONFIG.write_text(fixed_profile_data(data))
    for node in robot.findall('.//mesh'):
        node.attrib['filename'] = str(MODEL/node.attrib['filename'])
    ET.ElementTree(robot).write(MODEL/'robot_absolute.urdf', encoding='utf-8', xml_declaration=True)
    outputs = [MODEL/'robot.urdf', MODEL/'robot_absolute.urdf', CONFIG, Path(__file__).resolve()] + sorted((MODEL/'meshes').iterdir())
    record = {'status': 'STATIC_GENERATED', 'simulation_status': 'NOT_RUN',
              'generator': str(Path(__file__).relative_to(ROOT)), 'source_manifest': 'dev/jetmax/evidence/s2/assets.json', 'revision': 'green-large-v2',
              'replaces_rejected_snapshot': 'dev/jetmax/evidence/s2/rejected-small-gripper-v1/snapshot_manifest.json',
              'gripper_source_manifest': 'dev/jetmax/evidence/s2/green_gripper_sources.json',
              'outputs': [{'path': str(p.relative_to(ROOT)), 'sha256': hashlib.sha256(p.read_bytes()).hexdigest(), 'bytes': p.stat().st_size} for p in outputs],
              'assumptions': data['assumptions'], 'license_observations': data['license_observations']}
    (EVIDENCE/'model_generation.json').write_text(json.dumps(record, indent=2)+'\n')
    print(json.dumps({'urdf': str(MODEL/'robot.urdf'), 'profile': str(CONFIG), 'active_joints': list(LIMITS),
                      'initial_tcp_world_m': data['initial_tool_tcp_world_m'], 'mimic_joint_count': len(data['mimic_joints'])}))


if __name__ == '__main__':
    main()
