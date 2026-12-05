"""Author contact parameters for one frozen fixed-wrist simulation run."""
import math
from pathlib import Path


def validate_physics(config):
    limits = {'mu': (0.01, 1.5), 'mass_kg': (.005, .25),
              'pad_stiffness_n_m': (500., 1e6), 'pad_damping_ns_m': (.01, 200.),
              'jaw_kp': (1., 80.), 'jaw_kd': (.05, 4.)}
    for name, (low, high) in limits.items():
        value = config[name]
        if not math.isfinite(value) or not low <= value <= high:
            raise ValueError('Invalid simulation parameter ' + name)
    if config['step_hz'] not in (120, 240) or config['solver'] != 'TGS':
        raise ValueError('Strategy requires TGS at 120 or 240 Hz in Isaac')
    com=config.get('com_offset_m',[0.,0.,0.])
    if len(com)!=3 or not all(math.isfinite(v) and abs(v)<=.01 for v in com):
        raise ValueError('Invalid simulated mass offset')


def encoder_velocity(previous, stamp, positions, native_velocities, step_s):
    """Use successive encoder measurements with physical-step timing and no clipping."""
    if previous is None:
        return dict(native_velocities)
    last_stamp, last_positions = previous
    elapsed = stamp - last_stamp
    if not 0 < elapsed <= 1.5 * step_s or positions.keys() != last_positions.keys():
        raise ValueError('Nonconsecutive simulated encoder readings')
    return {name: (position - last_positions[name]) / elapsed for name, position in positions.items()}


def bind_isaac_contact(stage, robot_path, obj, params):
    from pxr import UsdGeom, UsdPhysics, PhysxSchema, UsdShade, Gf
    validate_physics(params)
    pad = UsdShade.Material.Define(stage, '/World/PhysicsMaterials/JawPad')
    surface = UsdShade.Material.Define(stage, '/World/PhysicsMaterials/ObjectSurface')
    for mat in (pad,surface):
        api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        api.CreateStaticFrictionAttr(params['mu'])
        api.CreateDynamicFrictionAttr(params['mu'])
        api.CreateRestitutionAttr(0.)
        PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim()).CreateFrictionCombineModeAttr('average')
    compliant = PhysxSchema.PhysxMaterialAPI(pad.GetPrim())
    compliant.CreateCompliantContactStiffnessAttr(params['pad_stiffness_n_m'])
    compliant.CreateCompliantContactDampingAttr(params['pad_damping_ns_m'])
    bound = {}
    def assign(prim, mat):
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            raise ValueError('Expected physics collider at ' + str(prim.GetPath()))
        binding = UsdShade.MaterialBindingAPI.Apply(prim)
        binding.Bind(mat, materialPurpose='physics')
        resolved, _ = binding.ComputeBoundMaterial('physics')
        if resolved.GetPath() != mat.GetPath():
            raise ValueError('Material readback differs for ' + str(prim.GetPath()))
        bound[str(prim.GetPath())] = str(resolved.GetPath())
    for side, sign in (('left',-1),('right',1)):
        finger = stage.GetPrimAtPath(robot_path+'/gripper_'+side+'_finger')
        PhysxSchema.PhysxRigidBodyAPI.Apply(finger).CreateEnableCCDAttr(True)
        collisions = finger.GetChild('collisions')
        collisions.SetInstanceable(False)
        pads=[]
        for link in collisions.GetChildren():
            origin=link.GetAttribute('xformOp:translate').Get()
            if origin is not None and (Gf.Vec3d(*origin)-Gf.Vec3d(0.,sign*.015,.066)).GetLength()<1e-6:
                pads.extend(p for p in link.GetChildren() if p.IsA(UsdGeom.Cube))
        if len(pads)!=1:
            raise ValueError('Expected one URDF contact pad on ' + side)
        assign(pads[0],pad)
    body=stage.GetPrimAtPath(obj)
    PhysxSchema.PhysxRigidBodyAPI.Apply(body).CreateEnableCCDAttr(True)
    assign(body,surface)
    masses=UsdPhysics.MassAPI.Apply(body)
    masses.CreateMassAttr(params['mass_kg'])
    masses.CreateCenterOfMassAttr(Gf.Vec3f(*params.get('com_offset_m',[0.,0.,0.])))
    return dict(bindings=bound,mu=UsdPhysics.MaterialAPI(pad.GetPrim()).GetStaticFrictionAttr().Get(),
        object_mass_kg=masses.GetMassAttr().Get(),com_m=list(masses.GetCenterOfMassAttr().Get()),
        pad_stiffness_n_m=compliant.GetCompliantContactStiffnessAttr().Get(),
        pad_damping_ns_m=compliant.GetCompliantContactDampingAttr().Get(),
        ccd_body_paths=[robot_path+'/gripper_'+s+'_finger' for s in ('left','right')]+[obj])


class GraspFixture:
    """Engine-side, single-use negative fixture hook. Controller only observes completion."""
    def __init__(self, run, injection):
        self.run=Path(run)
        self.injection=injection
        self.done=False

    def tick(self, sim_time, remove):
        if self.done or not (self.run/'arrived-at-grasp.json').is_file():
            return
        from static_cameras import atomic_json
        if self.injection=='remove_before_close':
            remove()
        # Keep the fault private from the controller; include it only in scorer evidence.
        atomic_json(self.run/'fixture-event.json',dict(injection=self.injection,sim_time=sim_time))
        atomic_json(self.run/'grasp-injection-ack.json',dict(ready=True,sim_time=sim_time))
        self.done=True
