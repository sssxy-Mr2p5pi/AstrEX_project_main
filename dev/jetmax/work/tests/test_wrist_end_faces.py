import json
from pathlib import Path

import numpy as np
import pytest

from jetmax_core.visual_grasp_perception import GraspRejected
from jetmax_core.wrist_end_faces import measured_pad_edges


def calibrated_packet(width_index=5):
    profile=json.loads((Path(__file__).resolve().parents[1]/'config/fixed_wrist_end_faces.json').read_text())
    rgb=np.zeros((240,320,3),np.uint8)
    for side, color in [('left',(30,60,255)),('right',(255,205,0))]:
        x,y=np.rint(profile['samples'][width_index][side]['end_xy']).astype(int)
        rgb[y-2:y+3,x-3:x+4]=color
    return {'K':np.array(profile['K']),'rgb':rgb},profile


def test_both_end_faces_measure_same_aperture_without_inner_surface():
    packet,profile=calibrated_packet()
    points, sides=measured_pad_edges(packet,profile)
    assert len(sides)==2 and 40 < points[1][0][0]-points[0][0][0] < 50
    assert all(abs(v['reference_width_m']-.030)<.001 for v in sides.values())


def test_occluded_or_ambiguous_end_face_is_never_inferred_from_other_side():
    packet,profile=calibrated_packet()
    packet['rgb'][:,160:]=0
    with pytest.raises(GraspRejected,match='NOT_RESOLVED'):
        measured_pad_edges(packet,profile)
    packet,profile=calibrated_packet()
    packet['rgb'][112:117,202:209]=(255,205,0)
    with pytest.raises(GraspRejected,match='NOT_RESOLVED'):
        measured_pad_edges(packet,profile)


def test_lens_change_and_inconsistent_pair_are_rejected():
    packet,profile=calibrated_packet()
    packet['K'][0,2]+=1.
    with pytest.raises(GraspRejected,match='MISMATCH'):
        measured_pad_edges(packet,profile)
    packet,profile=calibrated_packet()
    packet['rgb'][:,160:]=np.roll(packet['rgb'][:,160:],20,axis=1)
    with pytest.raises(GraspRejected,match='DISAGREE'):
        measured_pad_edges(packet,profile)
