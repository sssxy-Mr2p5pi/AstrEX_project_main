from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from gazebo_pad_material import pad_boxes


def make_world(path, third):
    world = ET.Element('world')
    robot = ET.SubElement(world, 'model', name='jetmax')
    names = [f'gripper_{side}_finger' for side in ('left','right')]
    if third:
        names.append('spare')
    for part in names:
        link = ET.SubElement(robot, 'link', name=part)
        collision = ET.SubElement(link, 'collision', name=part+'_collision_0')
        box = ET.SubElement(ET.SubElement(collision, 'geometry'), 'box')
        ET.SubElement(box, 'size').text = '.052 .002 .012'
    sdf = ET.Element('sdf')
    sdf.append(world)
    ET.ElementTree(sdf).write(path)


def test_resolves_two_native_pad_shapes(tmp_path):
    path = tmp_path/'model.sdf'
    make_world(path, False)
    pads, size = pad_boxes(path)
    assert len(pads) == 2
    assert size == (.026, .001, .006)


def test_refuses_unrelated_shape_with_same_dimensions(tmp_path):
    path = tmp_path/'ambiguous.sdf'
    make_world(path, True)
    with pytest.raises(ValueError, match='unique'):
        pad_boxes(path)
