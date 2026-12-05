"""Apply archived camera optics to colour, optical depth and separate scoring rasters."""
import json
import math
from pathlib import Path
import sys

import numpy as np

WORK=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(WORK/'python'))
from jetmax_core.office_optics import intrinsic_matrix, sensor_image


def optics():
    return json.loads((WORK/'config/office_camera_pair.json').read_text())


def configure(specs):
    pair=optics()
    b=pair['base']['intrinsics']
    specs['base'].update(resolution=(b['width'],b['height']),
                         hfov_deg=math.degrees(2*math.atan(b['width']/(2*b['fx']))))
    wrist=pair['wrist']
    specs['wrist'].update(resolution=(wrist['width'],wrist['height']),hfov_deg=wrist['hfov_deg'])
    from static_cameras import optical_pose
    for name, up in [('wrist', [0, 0, -1]), ('base', [0, 0, 1])]:
        mount = pair[name]['mount']
        expected = optical_pose(mount['position_m'], mount['forward_local'], up)
        if not np.allclose(specs[name]['parent_from_optical'], expected, rtol=0, atol=1e-10):
            raise ValueError(f'{name} mount changed since the office camera profile was frozen')
    return specs


def sensor_packet(packet,lens):
    source=packet['K']
    packet['rgb']=sensor_image(packet['rgb'],source,lens)
    packet['depth']=sensor_image(packet['depth'],source,lens,categorical=True,missing=float('nan'))
    packet['K']=intrinsic_matrix(lens)
    packet['distortion']=np.asarray(lens['coeff'])
    return packet


def instance_labels(raw):
    """Return target=1 and distractor=2 from the same rendered sensor event."""
    ids=np.asarray(raw['data']).squeeze()
    if ids.ndim!=2 or not np.issubdtype(ids.dtype,np.integer):
        raise ValueError('invalid renderer instance raster')
    result=np.zeros(ids.shape,dtype=np.uint8)
    mapping=raw['info']['idToLabels']
    for key,label in mapping.items():
        path=str(label)
        for instance,prefix in enumerate(('/World/Task/Object','/World/Task/Second'),1):
            if path==prefix or path.startswith(prefix+'/'):
                result[ids==int(key)]=instance
    return result

