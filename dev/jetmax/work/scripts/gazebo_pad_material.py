"""Bind the fixed-grasp profile to the two physical pad colliders in native Bullet."""
import ctypes
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def pad_boxes(world):
    boxes = {}
    for model in ET.parse(world).findall('world/model'):
        for link in model.findall('link'):
            for col in link.findall('collision'):
                size = col.findtext('geometry/box/size')
                if size:
                    key = (model.get('name'), link.get('name'), col.get('name'))
                    boxes[key] = tuple(float(v) / 2 for v in size.split())
    pads = [('jetmax', f'gripper_{side}_finger', f'gripper_{side}_finger_collision_0')
            for side in ('left', 'right')]
    if not all(p in boxes for p in pads):
        raise ValueError('Missing a physical Gazebo finger-pad box')
    size = boxes[pads[0]]
    if len(size) != 3 or not all(math.isfinite(x) and x > 0 for x in size) or size != boxes[pads[1]]:
        raise ValueError('Finger pads must have matching finite positive dimensions')
    matched = {name for name, value in boxes.items() if len(value)==3
               and max(abs(x-y) for x,y in zip(size,value)) <= 1e-6}
    if matched != set(pads):
        raise ValueError('The two pad colliders must have unique native box dimensions in this scene')
    return pads, size


def bind(world, prefix, physics, sha):
    pads, size = pad_boxes(world)
    manifest = json.loads((prefix / 'build.json').read_text())
    patch = Path(__file__).with_name('gazebo-pad-contact.patch')
    if sha(patch) != manifest.get('pad_patch_sha256'):
        raise ValueError('Fixed-grasp Bullet pad material build does not match its source')
    handle = ctypes.CDLL(str((prefix / manifest['library']).resolve()))
    setup = handle.astrex_jetmax_pad_material_v1
    setup.argtypes = [ctypes.c_double] * 5
    setup.restype = None
    k, d = physics['pad_stiffness_n_m'], physics['pad_damping_ns_m']
    if not all(math.isfinite(x) and x > 0 for x in (k, d)):
        raise ValueError('Invalid pad stiffness or damping')
    setup(*size, k, d)
    rows = handle.astrex_jetmax_pad_contact_rows_v1
    rows.argtypes = []
    rows.restype = ctypes.c_ulonglong
    return ({'bindings': ['/'.join(p) for p in pads], 'half_extents_m': size,
             'stiffness_n_m': k, 'damping_ns_m': d, 'other_contacts': 'native Bullet normal law',
             'patch_sha256': sha(patch), 'library_sha256': manifest['library_sha256']}, rows)
