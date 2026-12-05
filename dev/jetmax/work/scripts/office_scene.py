"""Metric office fixtures. Ground truth in this module is available only to the renderer."""
import math
from pathlib import Path

import numpy as np

from desk_scene import program
from office_mug_blind_test import fixtures as historical_fixtures


def tray_fixture(support):
    # The front ends of the parked wheels reach x=0.15125 m. The tray and
    # both wheel colliders remain solid throughout the trial.
    near, far = .160, .317
    return dict(id='table', shape='box', position=[(near+far)/2, -.028, (support-.005)/2],
                dimensions=[far-near, .25, support+.005])


def fixtures(support):
    return [tray_fixture(support) if b['id']=='table' else b for b in historical_fixtures()]


def office_spec(case):
    data=case['office_scan']
    support=data['support_base_m']
    tray=tray_fixture(support)
    top=support+.005
    height=case['dimensions_m'][2]
    desk=program()
    desk.update(scan_fixture=data,desk_condition=data['condition'],light_scale=data['light_scale'],
                support_z=top,rim=[*case['world_xy_m'],top+height],
                tray=dict(position=(np.array(tray['position'])+[0,0,.005]).tolist(),dimensions=tray['dimensions']))
    return desk


def place_scan(stage,spec,physical,*,capture_index=None):
    from pxr import Gf,PhysxSchema,UsdGeom,UsdPhysics
    support=spec['support_base_m']+.005
    target=None
    for index,instance in enumerate(spec['instances']):
        name='/World/Task/Object' if index==0 else '/World/Task/Second'
        if capture_index is not None:
            name += f'/Capture_{capture_index}'
        prim=stage.DefinePrim(name,'Mesh')
        prim.GetReferences().SetReferences([])
        prim.GetReferences().AddReference(str(instance['usd']))
        mesh=UsdGeom.Mesh(prim)
        if instance.get('offstage'):
            # Keep the distant bookkeeping body for the physics sampler. An empty
            # workspace exposure must contain no pixels of the requested fixture.
            UsdGeom.Imageable(prim).MakeInvisible()
        xf=UsdGeom.Xformable(prim)
        xf.ClearXformOpOrder()
        xyz=[*instance['xy'],support+instance['size_m'][2]/2+.0001]
        xf.AddTranslateOp().Set(Gf.Vec3d(*xyz))
        xf.AddRotateZOp().Set(float(instance['yaw_deg']))
        if physical:
            UsdPhysics.CollisionAPI.Apply(prim)
            UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr('convexHull')
            PhysxSchema.PhysxCollisionAPI.Apply(prim).CreateContactOffsetAttr(.001)
            PhysxSchema.PhysxCollisionAPI(prim).CreateRestOffsetAttr(0.)
            UsdPhysics.RigidBodyAPI.Apply(prim)
            UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(instance['mass_kg'])
        if index==0:target=mesh
    return target

