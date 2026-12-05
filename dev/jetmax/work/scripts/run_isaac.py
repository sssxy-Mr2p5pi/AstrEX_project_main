#!/usr/bin/env python3
"""Separate JetMax scene. Inspection mode never starts robot motion."""
import argparse
import datetime
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import sys
import time

WORK = Path(__file__).resolve().parents[1]
CHECKOUT = WORK.parents[2]
EXPECTED = Path('/home/sssxy/Projects/AstrEX_worktrees/jetmax-ros2-isaac')


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False) + '\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', type=Path, default=WORK/'config/robot_profile.json')
    parser.add_argument('--urdf', type=Path, default=WORK/'models/jetmax_composite/robot_absolute.urdf')
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--max-wall-seconds', type=float, default=0.)
    parser.add_argument('--mode', choices=['inspect', 'control'], default='inspect')
    parser.add_argument('--approval-file', type=Path)
    parser.add_argument('--static-vision', choices=['position_a', 'position_b', 'no_depth', 'stale', 'wrist_occluded'])
    parser.add_argument('--visual-grasp-spec', type=Path)
    parser.add_argument('--rgbd-mount', choices=('rotor', 'chassis'), default='rotor')
    parser.add_argument('--record-views', action='store_true')
    args = parser.parse_args()
    if CHECKOUT != EXPECTED:
        raise RuntimeError('Unexpected checkout')
    output = args.output_dir.resolve()
    vision = bool(args.static_vision or args.visual_grasp_spec)
    if args.visual_grasp_spec:
        if args.static_vision or args.visual_grasp_spec.resolve() != output/'scene.json':
            raise ValueError('Expected a dedicated visual-grasp scene')
        if not output.is_relative_to(WORK/'artifacts/sim'):
            raise ValueError('Visual grasp run must be in work/artifacts/sim')
        frozen = json.loads((output/'freeze.json').read_text())
        if hashlib.sha256(args.visual_grasp_spec.read_bytes()).hexdigest() != frozen['scene_sha256']:
            raise ValueError('Visual grasp scene changed after freeze')
        spec = json.loads(args.visual_grasp_spec.read_text())
    elif args.static_vision:
        from static_session import ARTIFACTS, scene_identity, validate_approval
        if not output.is_relative_to(ARTIFACTS) or not (output/'freeze.json').is_file():
            raise ValueError('Use the static vision entry point to create a frozen run')
        frozen = json.loads((output/'freeze.json').read_text())
        if (frozen['scene_sha256'] != scene_identity(args.rgbd_mount) or frozen['case'] != args.static_vision
                or args.rgbd_mount != frozen.get('rgbd_mount')):
            raise ValueError('Static scene freeze mismatch')
        if args.mode == 'control':
            validate_approval(args.approval_file, frozen['scene_sha256'])
    elif not output.is_relative_to(WORK.parent/'evidence'):
        raise ValueError('Evidence must remain in the independent worktree')
    output.mkdir(parents=True, exist_ok=True)
    lock = open(WORK/'isaac.lock', 'a+')
    fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    lock.seek(0); lock.truncate(); lock.write(str(os.getpid())); lock.flush()
    if os.environ.get('ROS_DOMAIN_ID') != '71':
        raise RuntimeError('ROS domain mismatch')
    source_model = WORK/'models/jetmax_composite/robot_absolute.urdf'
    source_profile = WORK/'config/robot_profile.json'
    if args.visual_grasp_spec:
        from fixed_wrist_model import model_files, verify, run_strategy
        folder = output.parent/'fixed_wrist'
        verify(folder, model_files(WORK, run_strategy(output.parent)))
        args.urdf, args.profile = folder/'robot_absolute.urdf', folder/'robot_profile.json'
    elif args.urdf.resolve() != source_model.resolve():
        raise ValueError('Only the frozen composite URDF is supported')
    profile = json.loads(args.profile.read_text())
    model_hash = hashlib.sha256(args.urdf.read_bytes()).hexdigest()
    profile_hash = hashlib.sha256(args.profile.read_bytes()).hexdigest()
    if args.mode == 'control' and not args.static_vision:
        if not args.approval_file:
            raise RuntimeError('User model acceptance is required before control')
        approval = json.loads(args.approval_file.read_text())
        if not (approval.get('accepted') is True and approval.get('source') == 'user'
                and approval.get('model_sha256') == (hashlib.sha256(source_model.read_bytes()).hexdigest() if args.visual_grasp_spec else model_hash)
                and approval.get('profile_sha256') == (hashlib.sha256(source_profile.read_bytes()).hexdigest() if args.visual_grasp_spec else profile_hash)):
            raise RuntimeError('Missing or stale user model acceptance')
    state = {'pid':os.getpid(), 'scene':'jetmax_mecanum_lab', 'mode':args.mode,
             'worktree':str(CHECKOUT), 'model_sha256':model_hash,
             'profile_sha256':profile_hash, 'ros_domain_id':71,
             'ros_namespace':'/jetmax_sim', 'base_model':'ideal_holonomic',
             'headless':args.headless, 'status':'STARTING',
             'started_at':datetime.datetime.now(datetime.timezone.utc).isoformat(),
             'script_sha256':{name:hashlib.sha256((WORK/'scripts'/name).read_bytes()).hexdigest()
                              for name in ('run_isaac.py','simulation.py','model_preview.py','scene_safety.py')}}
    if args.static_vision:
        state.update(scene='jetmax_static_vision', case=args.static_vision, scene_sha256=frozen['scene_sha256'],
                     gripper_actuation=False, chassis_actuation=False, rgbd_mount=args.rgbd_mount)
    if args.visual_grasp_spec:
        state.update(scene='jetmax_visual_grasp',case=spec['id'],mount='rigid_source_zero',source_model_sha256=approval['model_sha256'] if args.mode=='control' else None,gripper_actuation=True,chassis_actuation=False)
    write_json(output/'run.json', state)
    stopped = False
    def request_stop(signum, frame):
        nonlocal stopped
        stopped = True
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    from isaacsim import SimulationApp
    experience = str(Path(os.environ['ASTREX_ISAAC_LAB_ROOT'])/'apps/isaaclab.python.kit')
    # PhysX editor joint icons also enter sensor RGB render products. Disable the
    # debug draw for this process, leaving the user's Kit preferences on disk alone.
    optics_args = ['--/app/settings/persistent=0', '--/persistent/physics/visualizationDisplayJoints=0',
                   '--/app/viewport/createCameraModelRep=0'] if vision else []
    app = SimulationApp({'headless':args.headless, 'extra_args': optics_args, 'width':1100, 'height':760,
                         'renderer':'RayTracedLighting', 'anti_aliasing':1,
                         'sync_loads':True}, experience=experience)
    # Kit may install handlers during initialization; keep our owned-process
    # signal path so cleanup and lifecycle evidence complete normally.
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    contact_settings = None
    fixture_hook = None
    recorder = None
    control = None
    sensor_rig = None
    try:
        from isaacsim.core.utils.extensions import enable_extension
        enable_extension('isaacsim.asset.importer.urdf')
        if vision:
            enable_extension('isaacsim.sensors.camera')
        if args.mode == 'control':
            enable_extension('isaacsim.ros2.bridge')
            app.update()
        import omni.kit.commands
        import omni.timeline
        import omni.usd
        import carb.settings
        from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics, PhysxSchema
        from isaacsim.core.api import World
        from isaacsim.core.api.objects import FixedCuboid, DynamicCuboid
        from isaacsim.core.utils.stage import add_reference_to_stage
        from isaacsim.core.utils.viewports import set_camera_view
        import numpy as np
        if vision:
            carb.settings.get_settings().set_int('/persistent/physics/visualizationDisplayJoints', 0)
        for key in ('/rtx/reflections/enabled','/rtx/indirectDiffuse/enabled',
                    '/rtx/ambientOcclusion/enabled','/rtx/translucency/enabled'):
            carb.settings.get_settings().set(key, False)
        generated = WORK/'generated'; generated.mkdir(exist_ok=True)
        import_hash = hashlib.sha256((model_hash + profile_hash + 'mimic_true_self_collision_true_v1').encode()).hexdigest()
        asset_dir = generated/import_hash[:16]; asset_dir.mkdir(exist_ok=True)
        asset_path = asset_dir/'jetmax_robot.usd'
        # Conversion starts from a fresh stage, and writes only this worktree.
        omni.usd.get_context().new_stage()
        ok, config = omni.kit.commands.execute('URDFCreateImportConfig')
        if not ok:
            raise RuntimeError('URDF import configuration failed')
        config.set_distance_scale(1.0)
        config.set_make_default_prim(True)
        config.set_create_physics_scene(False)
        config.set_merge_fixed_joints(False)
        config.set_fix_base(True)
        config.set_self_collision(True)
        config.set_density(0.0)
        config.set_convex_decomp(False)
        config.set_collision_from_visuals(False)
        # Verified against Isaac 5.1 importer test_urdf_parse_mimic.
        config.set_parse_mimic(True)
        if not asset_path.exists():
            ok, imported = omni.kit.commands.execute('URDFParseAndImportFile',
                urdf_path=str(args.urdf), import_config=config, dest_path=str(asset_path))
            if not ok or not asset_path.exists():
                raise RuntimeError('URDF import failed')
        asset = Usd.Stage.Open(str(asset_path))
        root_name = asset.GetDefaultPrim().GetName()
        omni.usd.get_context().new_stage()
        step_hz = spec['physics']['step_hz'] if args.visual_grasp_spec else 120
        world = World(stage_units_in_meters=1.0, physics_dt=1./step_hz, rendering_dt=1./30.)
        stage = world.stage
        robot_path = '/World/JetMax'
        add_reference_to_stage(str(asset_path), robot_path)
        root_prim = stage.GetPrimAtPath(robot_path)
        xform = UsdGeom.Xformable(root_prim)
        xform.ClearXformOpOrder()
        xform.AddTranslateOp().Set(Gf.Vec3d(0.,0.,.005))
        if args.mode == 'inspect':
            from model_preview import apply_preview_pose
            preview=apply_preview_pose(stage,robot_path,args.urdf,profile)
            write_json(output/'preview_pose.json',preview)
        world.scene.add_default_ground_plane()
        light = UsdLux.DomeLight.Define(stage, '/World/Lighting')
        light.CreateIntensityAttr(1200.)
        office = bool(args.visual_grasp_spec and (spec.get('office_mug') or 'office_scan' in spec))
        if not office:
            world.scene.add(FixedCuboid(prim_path='/World/Task/Table', name='table',
                position=np.array([.33,0.,.075]), scale=np.array([.25,.46,.15]),
                color=np.array([.30,.34,.39])))
        object_center = [.255,-.045,.165]
        sensor_rig = None
        if args.static_vision:
            from static_cameras import StaticVisionRig, apply_static_jaw_lock
            scene_config = json.loads((WORK/'config/ros_static_vision.json').read_text())
            fixture = 'position_b' if args.static_vision == 'position_b' else 'position_a'
            object_center = scene_config['fixtures_world_m'][fixture]
            jaw_lock = apply_static_jaw_lock(stage, robot_path, profile)
            write_json(output/'jaw_lock.json', jaw_lock)
            sensor_rig = StaticVisionRig(stage, robot_path, output, profile, args.rgbd_mount)
        if args.visual_grasp_spec:
            import math
            from static_cameras import StaticVisionRig
            sensor_rig = StaticVisionRig(stage, robot_path, output, profile, 'rotor',office_optics='office_scan' in spec)
            length,width,height = spec['dimensions_m']
            angle = math.radians(spec['yaw_deg'])
            kwargs = dict(prim_path='/World/Task/Object',name='object',
                position=np.array([*spec['world_xy_m'],.150+height/2]),
                orientation=np.array([math.cos(angle/2),0.,0.,math.sin(angle/2)]),
                color=np.array([.85,.06,.05]),mass=spec['physics'].get('mass_kg', .025))
            if office:
                if 'office_scan' in spec:
                    from office_scene import office_spec
                else:
                    from office_mug_blind_test import office_spec
                from desk_scene import compose
                from isaacsim.core.prims import SingleRigidPrim
                desk = office_spec(spec)
                compose(stage,output,desk,visual=True,combined=True)
                world.scene.add(SingleRigidPrim('/World/Task/Object',name='object'))
            elif spec['shape']=='cylinder':
                from isaacsim.core.api.objects import DynamicCylinder
                world.scene.add(DynamicCylinder(radius=width/2,height=height,**kwargs))
            else:
                world.scene.add(DynamicCuboid(scale=np.array([length,width,height]),**kwargs))
        else:
            world.scene.add(DynamicCuboid(prim_path='/World/Task/Object', name='object',
                position=np.array(object_center), scale=np.array([.03,.03,.03]),
                mass=.025, color=np.array([.85,.06,.05])))
            world.scene.add(FixedCuboid(prim_path='/World/Task/PlaceRegion', name='place_region',
                position=np.array([.265,.075,.151]), scale=np.array([.065,.065,.002]),
                color=np.array([.08,.50,.22])))
        if not args.visual_grasp_spec or spec['neighbor']:
            world.scene.add(FixedCuboid(prim_path='/World/Task/Obstacle', name='test_obstacle',
                position=np.array([.24,.015,.175]), scale=np.array([.03,.025,.05]),
                color=np.array([.75,.55,.12])))
        if args.visual_grasp_spec and 'pad_stiffness_n_m' in spec['physics']:
            from grasp_strategy_physics import GraspFixture, bind_isaac_contact
            contact_settings = bind_isaac_contact(stage,robot_path,'/World/Task/Object',spec['physics'])
            fixture_hook = GraspFixture(output, spec.get('injection'))
            write_json(output/'material-readback.json', contact_settings)
        # Reference axes are visual-only and cannot affect contact evaluation.
        for axis, color in zip(((.07,0,0),(0,.07,0),(0,0,.07)),((1,0,0),(0,1,0),(0,0,1))):
            label = 'XYZ'[list(((.07,0,0),(0,.07,0),(0,0,.07))).index(axis)]
            line = UsdGeom.BasisCurves.Define(stage, '/World/Inspection/'+label)
            line.CreateTypeAttr('linear'); line.CreateCurveVertexCountsAttr([2])
            line.CreatePointsAttr([Gf.Vec3f(0,0,.19),Gf.Vec3f(axis[0],axis[1],axis[2]+.19)])
            line.CreateWidthsAttr([.002]);line.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        for prim in stage.Traverse():
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0)
        set_camera_view(eye=np.array([.85,.85,.65]), target=np.array([.13,0.,.20]))
        # Bound this viewport's GPU work even when the desktop window is 5K.
        # State freshness and watchdog limits remain unchanged.
        from omni.kit.viewport.utility import get_active_viewport
        viewport = get_active_viewport()
        viewport.fill_frame = False
        viewport.set_texture_resolution((1280, 720))
        timeline = omni.timeline.get_timeline_interface()
        timeline.pause()
        usd_path = output/'jetmax_mecanum_lab.usda'
        stage.GetRootLayer().Export(str(usd_path))
        joints=[];mimics=[]
        for prim in stage.Traverse():
            if prim.IsA(UsdPhysics.Joint):
                joints.append({'path':str(prim.GetPath()),'type':prim.GetTypeName(),
                               'schemas':list(prim.GetAppliedSchemas())})
            if any('Mimic' in x for x in prim.GetAppliedSchemas()):mimics.append(str(prim.GetPath()))
        import xml.etree.ElementTree as ET
        expected_mimics = sum(j.find('mimic') is not None for j in ET.parse(args.urdf).getroot().findall('joint'))
        if len(mimics) != expected_mimics:
            raise RuntimeError(f'Mimic import mismatch: {len(mimics)} != {expected_mimics}')
        write_json(output/'import.json', {'expected_mimic_count':expected_mimics, 'urdf':str(args.urdf),'asset':str(asset_path),
            'asset_default_prim':root_name,'robot_prim':robot_path,'joint_count':len(joints),
            'joints':joints,'mimic_prims':mimics,'model_sha256':model_hash,
            'motion_enabled':False,'physics_started':False})
        if args.mode == 'control':
            from simulation import JetMaxSimulation
            control=JetMaxSimulation(world, profile, robot_path, output, args.profile, arm_only=bool(args.static_vision),visual_solver=spec['physics'] if args.visual_grasp_spec else None)
            if office:
                # The original office fixture rests on the desktop. Exclude only
                # the ideal wheels from their coincident second support surface.
                for name in control.wheels:
                    wheel=stage.GetPrimAtPath(robot_path+'/'+name+'_link')
                    UsdPhysics.FilteredPairsAPI.Apply(wheel).CreateFilteredPairsRel().AddTarget('/World/Task/DeskTop')
            control.fixed_base = bool(args.visual_grasp_spec)
            control.start()
        if sensor_rig:
            sensor_rig.initialize()
            if args.record_views and control is not None:
                from static_recording import SynchronizedRecorder
                recorder = SynchronizedRecorder(output/'recording')
        start=time.monotonic();frames=0;screenshot_requested=False
        while app.is_running() and not stopped:
            wall_start = time.monotonic()
            sim_start = None
            if args.visual_grasp_spec and (output/'stop-requested').exists():
                break
            if args.max_wall_seconds and time.monotonic()-start>=args.max_wall_seconds:break
            if fixture_hook is not None:
                fixture_hook.tick(float(world.current_time), control.remove_empty_fixture)
            if sensor_rig:
                sensor_rig.poll_requests(float(world.current_time) if control else 0.)
            if control is None:
                if timeline.is_playing():timeline.pause()
                app.update()
                time.sleep(.01)
            else:
                # Frozen headless sweeps render the actual cameras on demand. Pace
                # physics against wall time even with no RTX render during motion.
                demand_render = (control.strategy_run and args.headless and sensor_rig is not None
                                 and screenshot_requested and len(sensor_rig.preview_done)==len(sensor_rig.cameras))
                if demand_render:
                    sim_start=float(world.current_time)
                    control.step(render=bool(sensor_rig.pending))
                else:
                    control.step()
            if sensor_rig:
                sensor_rig.after_render(float(world.current_time) if control else 0.)
            if recorder is not None:
                recorder.capture(sensor_rig)
            if sim_start is not None:
                # Include capture, ROS and recording time in the current physics tick.
                delay = float(world.current_time) - sim_start - (time.monotonic() - wall_start)
                if delay > 0:
                    time.sleep(delay)
            frames+=1
            if sensor_rig and frames % 120 == 0 and len(sensor_rig.preview_done) < len(sensor_rig.cameras):
                write_json(output/'camera-startup.json', {
                    'frame': frames, 'camera_sequences': {k: v.capture_sequence for k, v in sensor_rig.cameras.items()},
                    'last_error': sensor_rig.last_error, 'completed': sorted(sensor_rig.preview_done)})
            if frames>=60 and not screenshot_requested:
                # Keep the robot visible for the user gate; this only changes
                # this process's floating panel visibility, not physics settings.
                import omni.ui as ui
                panel = ui.Workspace.get_window('Simulation Settings')
                if panel is not None:
                    panel.visible = False
                from omni.kit.viewport.utility import get_active_viewport, capture_viewport_to_file
                capture_viewport_to_file(get_active_viewport(),str(output/'viewport.png'))
                screenshot_requested=True
                state.update(status='GUI_READY' if not args.headless else 'HEADLESS_READY',
                             frames=frames,scene_usd=str(usd_path),
                             viewport_resolution=list(viewport.get_texture_resolution()),
                             viewport_fill_frame=viewport.fill_frame,
                             user_model_acceptance='PENDING' if control is None else ('ACCEPTED_SOURCE_FIXED_MOUNT_DERIVATIVE' if args.visual_grasp_spec else 'ACCEPTED'))
                write_json(output/'run.json',state)
                print('JETMAX_SCENE_READY '+str(output),flush=True)
        state.update(status='STOPPED',frames=frames)
    except BaseException as exc:
        state.update(status='FAILED',error=repr(exc));write_json(output/'run.json',state)
        raise
    finally:
        if recorder is not None:
            recorder.close()
        if sensor_rig is not None and sensor_rig.initialized:
            try:
                if args.visual_grasp_spec:
                    for camera in sensor_rig.cameras.values():
                        camera.pause()
                sensor_rig.close()
            except Exception as exc:
                state['camera_shutdown_error'] = repr(exc)
        if control is not None:control.close()
        write_json(output/'run.json',state)
        app.close()
        lock.close()

if __name__=='__main__':
    main()


