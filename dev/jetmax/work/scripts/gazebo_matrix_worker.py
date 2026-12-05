"""Run the fixed-wrist matrix against a native Gazebo Harmonic process."""
import argparse
from contextlib import closing
import json
import math
import os
from pathlib import Path
import signal
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from matrix_worker_io import ensure_domain, run_matrix_backend, sha


class MatrixGazebo:
    def __init__(self, backend, substeps=1):
        self.backend = backend
        self.substeps = substeps
        before = backend.state()
        self.sample = backend.step({}, steps=1)
        self.root_velocity(before)
        # Record the actual mapped library versions used by this native server.
        library_names = ('libgz-sim', 'libgz-physics', 'libdart', 'libBullet', 'libgz-rendering', 'libgz-sensors')
        mapped = sorted({Path(fields[-1]).name for line in Path('/proc/self/maps').read_text().splitlines()
                         if (fields := line.split()) and fields[-1].startswith('/') and
                         Path(fields[-1]).name.startswith(library_names)})
        self.readback = dict(
            loaded_libraries=mapped, initial_effort_limits_nm=self.sample.get('effort_limits_nm', {}),            physics_plugins=[name for name in mapped if name.startswith('libgz-physics') and 'plugin.so' in name],
            source='Gazebo Harmonic', state_source='native Gazebo physics',
            fixed_chassis=True, contacts_source='native object collision sensor',
            observed_step_hz=1 / (self.sample['sim_time'] - before['sim_time']),
            control_step_hz=1 / ((self.sample['sim_time'] - before['sim_time']) * substeps),
            native_steps_per_control_tick=substeps,
            engine_metadata=getattr(backend, 'readback', {}))

    def root_velocity(self, before):
        dt = float(self.sample['sim_time'] - before['sim_time'])
        if dt <= 0:
            raise RuntimeError('Native Gazebo clock did not advance')
        first = np.array(before['poses']['base_link'], dtype=float)
        second = np.array(self.sample['poses']['base_link'], dtype=float)
        self.root_linear = ((second[:3] - first[:3]) / dt).tolist()
        turn = Rotation.from_quat(second[3:]) * Rotation.from_quat(first[3:]).inv()
        self.root_angular = (turn.as_rotvec() / dt).tolist()

    def state(self):
        sample = self.sample
        poses = sample['poses']
        x, y, z, qx, qy, qz, qw = poses['base_link']
        yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        obj = poses['red_cube']
        from static_cameras import measured_pad_spacing
        contacts = []
        for native in sample['contacts']:
            if isinstance(native, dict):
                contacts.append(native)
            else:
                # These are the colliders reported by the native object contact sensor.
                contacts.append({'body0': 'red_cube', 'body1': str(native)})
        return dict(sim_time=float(sample['sim_time']),
            positions={name: float(v) for name, v in sample['positions'].items()},
            velocities={name: float(v) for name, v in sample['velocities'].items()},
            root_pose=[float(x), float(y), yaw], root_z=float(z),
            root_linear=self.root_linear, root_angular=self.root_angular,
            object=dict(id='red_cube', position=list(map(float, obj[:3])), quaternion=list(map(float, obj[3:])),
                        linear=list(map(float, sample['object_linear_velocity'])),
                        angular=list(map(float, sample['object_angular_velocity']))),
            tcp_pose=list(map(float, poses['tool_tcp'])), pad_spacing_m=measured_pad_spacing(poses),
            contacts=contacts, pd_demand_nm=dict(sample['pd_demand_nm']),
            drive_targets_rad=dict(sample['drive_targets_rad']),
            effort_limits_nm=dict(sample['effort_limits_nm']))

    def step(self, targets, effort_limits):
        before = self.sample
        self.sample = self.backend.step(targets, steps=self.substeps, effort_limits=effort_limits)
        self.root_velocity(before)

    def remove_empty_fixture(self):
        # Negative removal uses the genuine Gazebo world set-pose service.
        from gz.transport13 import Node
        from gz.msgs10.pose_pb2 import Pose
        from gz.msgs10.boolean_pb2 import Boolean
        pose=Pose(name='red_cube')
        pose.position.x,pose.position.y,pose.position.z=-.7,.6,.07
        pose.orientation.w=1.
        ok,response=Node().request('/world/jetmax/set_pose',pose,Pose,Boolean,1000)
        if not ok or not response.data:
            raise RuntimeError('Gazebo did not acknowledge empty fixture removal')

    def capture(self, camera):
        return self.backend.capture(camera)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--work', type=Path, required=True)
    parser.add_argument('--assets', type=Path)
    parser.add_argument('--gui', action='store_true')
    args = parser.parse_args()
    ensure_domain('gazebo')
    from gazebo_fixed_backend import GazeboBackend
    from gazebo_fixed_scene import build_world
    import gazebo_fixed_backend
    import _gazebo_native
    import gazebo_fixed_scene
    from matrix_worker_io import __file__ as io_source
    run, work = args.run.resolve(), args.work.resolve()
    scene = json.loads((run / 'scene.json').read_text())
    hz = scene['physics']['step_hz']
    # Location relative to the existing development checkout. Explicit paths support relocation.
    assets = args.assets or os.environ.get('JETMAX_MODEL_ASSETS')
    if assets is None:
        assets = work.parents[4] / 'Mujoco_Isaacsim_simtosim_policy/src/jetmax_mujoco/model_assets'
    assets = Path(assets).resolve(strict=True)
    world = run / 'fixed_wrist.sdf'
    dynamics = scene['physics'].get('gazebo_dynamics', 'stock')
    solver_hz = scene['physics'].get('gazebo_solver_hz', hz)
    if type(solver_hz) is not int or solver_hz < hz or solver_hz % hz:
        raise ValueError('Gazebo solver rate must be a positive multiple of the control rate')
    source_model = {}
    extra_sources = {}
    prefix = None
    pad_rows = None
    if dynamics in ('source_mjcf', 'source_mjcf_pads'):
        # Load the hash-checked private solver before Gazebo opens a physics world.
        sys.path.insert(0, str(work))
        from edge_sim import gazebo_passive
        if dynamics == 'source_mjcf_pads':
            prefix = work / 'generated/grasp_bullet'
        source_model = gazebo_passive.configure(assets, prefix)
        build_world = gazebo_passive.build_world
        extra_sources = dict(passive_solver_setup=gazebo_passive.__file__,
                             passive_solver_patch=work/'edge_sim/jetmax-bullet-3.24.patch')
    elif dynamics != 'stock':
        raise ValueError(f'Unknown fixed-wrist Gazebo dynamics: {dynamics}')
    if dynamics == 'stock':
        build_world(work, assets, scene, solver_hz, world, fixed_wrist=True)
    else:
        build_world(work, assets, scene, solver_hz, world, fixed_wrist=True, solver_prefix=prefix)
    if prefix is not None:
        import gazebo_pad_material
        source_model['pad_material'], pad_rows = gazebo_pad_material.bind(world, prefix, scene['physics'], sha)
        extra_sources.update(pad_setup=gazebo_pad_material.__file__, pad_patch=work/'scripts/gazebo-pad-contact.patch',
                             solver_build=work/'edge_sim/build_passive_bullet.py', solver_library=prefix/'libBulletDynamics.so.3.24')

    stopped = False
    def stop(signum, frame):
        nonlocal stopped
        stopped = True
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    with closing(GazeboBackend(world, solver_hz, scene['physics'])) as native:
        engine = MatrixGazebo(native, solver_hz // hz)
        engine.readback['contact_model']={'sdf_sha256':sha(world),'physics':scene['physics'],
            'gripper_kp':native.gains['gripper_drive'],'gripper_kd':native.damping['gripper_drive'],
            'friction_scope':'Gazebo Bullet compound link friction, pad and object each sqrt(mu)',
            'gazebo_dynamics':dynamics, 'source_model':source_model}
        engine.readback['mesh_sha256'] = {p.name: sha(p) for p in sorted((assets / 'meshes').iterdir()) if p.is_file()}
        model_paths = dict(fixed_urdf=run.parent / 'fixed_wrist/robot_absolute.urdf',
            gazebo_sdf=world, source_mjcf=assets / 'jetmax.xml', model_builder=gazebo_fixed_scene.__file__,
            native_backend=gazebo_fixed_backend.__file__, native_module=_gazebo_native.__file__,
            native_source=Path(gazebo_fixed_backend.__file__).with_name('gazebo_native.cpp'),
            worker=__file__, worker_io=io_source, **extra_sources)
        try:
            run_matrix_backend(run, work, 'gazebo', engine, model_paths, gui=args.gui, shutdown=lambda: stopped)
        finally:
            if pad_rows is not None:
                from static_cameras import atomic_json
                atomic_json(run/'native-pad-material.json', dict(normal_solver_rows=int(pad_rows()),
                            **source_model['pad_material']))


if __name__ == '__main__':
    main()
