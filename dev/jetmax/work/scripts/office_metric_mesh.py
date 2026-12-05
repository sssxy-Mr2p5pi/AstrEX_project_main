"""Convert native-metre scans to textured USD without changing scale."""
import argparse
import hashlib
import json
import math
from pathlib import Path

import cv2
import numpy as np
from PIL import Image
from pxr import Gf,Sdf,Usd,UsdGeom,UsdShade,Vt

from prepare_desk_assets import material


def heldout_widths(assets, scenes, profile):
    """Measure the source mesh at each placed yaw for independent size scoring."""
    by_asset = {}
    for asset in assets:
        if asset['split'] != 'test':
            continue
        stage = Usd.Stage.Open(asset['usd'])
        points = np.asarray(UsdGeom.Mesh(stage.GetDefaultPrim()).GetPointsAttr().Get(), dtype=float)
        middle = np.abs(points[:, 2]) < asset['oriented_size_m'][2] * .10
        by_asset[asset['id']] = points[middle, :2]
    mount = np.array(profile['arm_mount']['xyz_m'][:2])
    installation = profile['fixed_gripper_installation']['yaw_rad']
    rows = []
    for scene in scenes:
        if scene['kind'] != 'single':
            continue
        obj = scene['instances'][0]
        x, y = np.array(obj['xy']) - mount
        relative = math.atan2(y, x) + installation - math.radians(obj['yaw_deg'])
        across = np.array([-math.sin(relative), math.cos(relative)])
        width = float(np.ptp(by_asset[obj['id']] @ across))
        if (width + .016 <= .110) != (scene['role'] == 'within_width'):
            raise ValueError('placed mesh width conflicts with the frozen size label in ' + scene['id'])
        rows.append(dict(scene=scene['id'], asset=obj['id'], role=scene['role'], middle_width_m=width))
    return dict(approach_limit_m=.110, side_margin_m=.008, vertical_band_fraction=.20, scenes=rows)


def convert(row):
    src=Path(row['mesh'])
    verts,uv,faces=[],[],[]
    for line in src.read_text().splitlines():
        parts=line.split()
        if not parts:continue
        if parts[0]=='v':verts.append(list(map(float,parts[1:4])))
        elif parts[0]=='vt':uv.append(list(map(float,parts[1:3])))
        elif parts[0]=='f':faces.append([[int(x)-1 for x in c.split('/')[:2]] for c in parts[1:]])
    v=np.asarray(verts,dtype=float)
    v-=(v.max(0)+v.min(0))/2
    if row['category']=='carton':
        # Stand the retail carton on a broad stable edge with its narrow side across the pads.
        rect=cv2.minAreaRect(v[:,:2].astype('float32'))
        corners=cv2.boxPoints(rect)
        edges=np.roll(corners,-1,axis=0)-corners
        long=edges[np.argmax(np.linalg.norm(edges,axis=1))]
        long=long/np.linalg.norm(long)
        v[:,:2]=v[:,:2]@np.array([[long[0],-long[1]],[long[1],long[0]]])
        if np.ptp(v[:,2])<np.ptp(v[:,1]):
            v=v[:,[0,2,1]]*np.array([1,-1,1])
    v-=(v.max(0)+v.min(0))/2
    path=src.parent/'scan.usdc'
    stage=Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageMetersPerUnit(stage,1.)
    UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
    mesh=UsdGeom.Mesh.Define(stage,"/Scan")
    stage.SetDefaultPrim(mesh.GetPrim())
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(v.astype('float32')))
    mesh.CreateFaceVertexCountsAttr([len(f) for f in faces])
    flattened=np.asarray([corner for f in faces for corner in f])
    mesh.CreateFaceVertexIndicesAttr(flattened[:,0].tolist())
    mesh.CreateSubdivisionSchemeAttr('none')
    texcoords=UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st',Sdf.ValueTypeNames.TexCoord2fArray,'faceVarying')
    texcoords.Set(Vt.Vec2fArray.FromNumpy(np.asarray(uv,dtype=np.float32)))
    texcoords.SetIndices(flattened[:,1].tolist())
    thumb=src.parent/'diffuse.jpg'
    im=Image.open(row['texture']).convert('RGB')
    im.thumbnail((1024,1024))
    im.save(thumb,quality=93)
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material(stage,'/Scan/Finish',texture='./diffuse.jpg'))
    stage.GetRootLayer().Save()
    dim=np.ptp(v,axis=0)
    band=v[np.abs(v[:,2])<dim[2]*.10]
    pad_width=np.ptp(band,axis=0)[1]
    return dict(**row,usd=str(path),usd_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                diffuse_sha256=hashlib.sha256(thumb.read_bytes()).hexdigest(),oriented_size_m=dim.tolist(),
                mid_body_width_m=float(pad_width))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('manifest',type=Path)
    args=p.parse_args()
    rows=[convert(r) for r in json.loads(args.manifest.read_text())]
    (args.manifest.parent/'metric-assets.json').write_text(json.dumps(rows,indent=2))


if __name__=='__main__':
    main()
