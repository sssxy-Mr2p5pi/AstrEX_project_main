"""Render paired office training/validation images and a disjoint frozen replay set in Isaac."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np

NAMES=['sim_block','sim_cylinder','office_cup','office_bottle','small_carton']
LABELS={'cup':2,'bottle':3,'carton':4}


def training_scenes(assets):
    from office_scenes import instance,CONDITIONS
    for i,asset in enumerate(assets):
        split=asset['split']
        if split=='test':continue
        count=22 if split=='train' else 10
        pool=[other for other in assets if other['split']==split and other['id']!=asset['id']]
        for j in range(count):
            seed=202612030+i*100+j
            rng=np.random.default_rng(seed)
            x,y=rng.uniform(.185,.223),rng.uniform(-.055,-.005)
            # Keep each native scan in its own partition at every pose and texture.
            h=asset['oriented_size_m'][2]
            support=float(np.clip(.195-h,.035,.125))
            primary=instance(asset,x,y,rng.uniform(-35,35))
            objects=[primary]
            if j%10==0:
                objects=[dict(primary,xy=[2.4,2.4],offstage=True)]
            elif j%5==2:
                peer=pool[(i+j)%len(pool)]
                if j%2:
                    peer=next(item for item in pool if item['category']==asset['category'])
                objects.append(instance(peer,x+.014,y+.11,rng.uniform(-25,25)))
            yield dict(id=f'T{i:02d}-{j:02d}',split=split,seed=seed,instances=objects,
                       requested_class=asset['category'],support_base_m=support,
                       condition=list(CONDITIONS)[j%2],light_scale=rng.uniform(.62,1.2),
                       occlusion=('coarse','hover','offset','near','partial')[j%5])


def encode_labels(labels,objects):
    import cv2
    rows=[]
    for i,obj in enumerate(objects,1):
        mask=(labels==i).astype('uint8')
        contours,_=cv2.findContours(mask,cv2.RETR_TREE,cv2.CHAIN_APPROX_SIMPLE)
        outlines = [c.reshape(-1, 2) for c in contours if len(c) >= 3 and cv2.contourArea(c) > 0]
        if not outlines or max(map(cv2.contourArea, outlines)) < 8:
            continue
        # YOLO stores one closed polygon per instance. Trace holes and occluded
        # islands in that same path and retrace each bridge on the return trip.
        outline = outlines[0]
        for ring in outlines[1:]:
            distances = np.sum((outline[:, None, :] - ring[None, :, :]) ** 2, axis=2)
            outer, inner = np.unravel_index(distances.argmin(), distances.shape)
            ring = np.roll(ring, -inner, axis=0)
            outline = np.concatenate((outline[:outer+1], ring, ring[:1], outline[outer:]))
        polygon=outline/[mask.shape[1],mask.shape[0]]
        rows.append(str(LABELS[obj['category']])+' '+' '.join(f'{x:.7f}' for x in polygon.flat))
    return '\n'.join(rows)+('\n' if rows else '')


def verify_annotators(raw, index, labels, scene, k, pose, depth=None):
    """Check fixture identities and optical depth before publishing training labels."""
    import cv2
    ids = np.asarray(raw['data']).squeeze()
    visible_ids = set(np.unique(ids))
    paths = []
    for key, name in raw['info']['idToLabels'].items():
        path = str(name)
        if int(key) not in visible_ids or not path.startswith(('/World/Task/Object/', '/World/Task/Second/')):
            continue
        if path.split('/')[4] != f'Capture_{index}':
            raise ValueError(f'stale rendered fixture {path} in {scene["id"]}')
        paths.append(path)
    if not paths and np.any(labels):
        raise ValueError(f'missing per-render fixture identity in {scene["id"]}')
    support = scene['support_base_m']
    fractions = []
    for i, obj in enumerate(scene['instances'], 1):
        mask = (labels == i).astype(np.uint8)
        if obj.get('offstage') and np.any(mask):
            raise ValueError(f'offstage fixture visible in {scene["id"]}')
        if depth is None:
            continue
        v, u = np.where(cv2.erode(mask, np.ones((3, 3), np.uint8)))
        if len(v) < 12:
            fractions.append(None)
            continue
        z = depth[v, u]
        xyz = np.column_stack(((u - k[0, 2]) * z / k[0, 0],
                               (v - k[1, 2]) * z / k[1, 1], z))
        center = np.r_[obj['xy'], support + obj['size_m'][2] / 2 + .0001]
        offsets = xyz @ pose[:3, :3].T + pose[:3, 3] - center
        yaw = np.deg2rad(obj['yaw_deg'])
        co, si = np.cos(yaw), np.sin(yaw)
        offsets[:, :2] = offsets[:, :2] @ np.array([[co, -si], [si, co]])
        inside = np.all(np.abs(offsets) <= np.asarray(obj['size_m']) / 2 + .003, axis=1)
        fraction = float(np.mean(inside))
        if fraction < .95:
            raise ValueError(f'depth/mask registration {fraction:.3f} in {scene["id"]} instance {i}')
        fractions.append(fraction)
    return dict(visible_fixture_paths=sorted(paths), depth_inside_fixture_fraction=fractions)


def generate(root,app,out):
    import cv2
    import yaml
    import carb.settings
    import omni.replicator.core as rep
    import omni.syntheticdata._syntheticdata as syntheticdata
    import omni.timeline
    import omni.usd
    from pxr import Gf,Sdf,UsdGeom,UsdLux,UsdShade
    from static_session import WORK
    from static_cameras import StaticVisionRig,_cube,calibration_from_render
    from model_preview import apply_preview_pose,urdf_pose
    from office_camera import instance_labels,optics,sensor_image,sensor_packet
    from office_scene import office_spec,place_scan,tray_fixture
    from desk_scene import compose
    from jetmax_core import geometry_from_spec
    from jetmax_core.kinematics import ArmGeometry,ArmLimits,JetMaxKinematics

    # Use the same RGB render settings as the closed-loop office controller.
    for setting in ('/rtx/reflections/enabled', '/rtx/indirectDiffuse/enabled',
                    '/rtx/ambientOcclusion/enabled', '/rtx/translucency/enabled'):
        carb.settings.get_settings().set(setting, False)
    assets=json.loads((root/'office-assets/metric-assets.json').read_text())
    eval_scenes=json.loads((root/'office-scenes.json').read_text())
    from office_scenes import study_scenes, training_reference
    if eval_scenes != study_scenes(root,assets):
        raise ValueError('frozen office placements or source asset identities changed')
    training = training_scenes(assets)
    first = next(training)
    reference = training_reference(root)
    test = [dict(sc, split='test', occlusion='hover') for sc in eval_scenes]
    cases = [first, *training, *test] if reference == root else test
    if out.exists():raise FileExistsError(out)
    for split in (('train','val','test') if reference == root else ('test',)):
        for sub in ('images','labels','scorer'):
            (out/sub/split).mkdir(parents=True)
    (out/'sensor/test').mkdir(parents=True)
    paths=sorted((root/'historical').glob('attempts/*/*/*/import.json'))
    asset=Path(json.loads(paths[0].read_text())['asset'])
    fixed=paths[0].parent.parent/'fixed_wrist'
    profile=json.loads((fixed/'robot_profile.json').read_text())
    urdf=fixed/'robot_absolute.urdf'
    if profile['arm_joint_names']!=['arm_base','arm_shoulder','arm_elbow']:
        raise ValueError('expected fixed wrist')
    from office_metric_mesh import heldout_widths
    from run_fixed_wrist_campaign import atomic_json
    atomic_json(out/'heldout-widths.json', heldout_widths(assets, eval_scenes, profile))
    geo=geometry_from_spec(profile['gripper_geometry'])
    limits=profile['joint_limits']
    arm=JetMaxKinematics(ArmGeometry(**profile['arm_geometry']),ArmLimits(*(
        tuple(limits[name][key] for name in profile['arm_joint_names']) for key in ('lower','upper'))))
    ctx=omni.usd.get_context()
    ctx.new_stage()
    stage=ctx.get_stage()
    UsdGeom.SetStageMetersPerUnit(stage,1.)
    UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
    UsdLux.DomeLight.Define(stage,'/World/Lighting').CreateIntensityAttr(1200.)
    robot=UsdGeom.Xform.Define(stage,'/World/JetMax')
    robot.GetPrim().GetReferences().AddReference(str(asset))
    robot.ClearXformOpOrder()
    robot.AddTranslateOp().Set(Gf.Vec3d(0,0,.005))
    desk=office_spec(dict(office_scan=first,world_xy_m=first['instances'][0]['xy'],dimensions_m=first['instances'][0]['size_m']))
    compose(stage,out,desk,visual=True,combined=True)
    rig=StaticVisionRig(stage,'/World/JetMax',out,profile,office_optics=True)
    products={}
    for cam in ('base','wrist'):
        product=rep.create.render_product(rig.cameras[cam].prim_path,rig.specs[cam]['resolution'])
        anns={}
        for name in ('rgb','CameraParams','instance_id_segmentation')+(('distance_to_image_plane',) if cam=='base' else ()):
            anns[name]=rep.AnnotatorRegistry.get_annotator(name)
            anns[name].attach(product)
        products[cam]=(product,anns)
    # A paused Kit scene still posts NEW_FRAME for each active render product.
    # Count completed renders directly. No Replicator writer schedules captures here.
    counts = {str(product.path): 0 for product, _ in products.values()}
    interface = syntheticdata.acquire_syntheticdata_interface()
    def rendered(event):
        path, *_ = interface.parse_rendered_simulation_event(
            event.payload['product_path_handle'], event.payload['results'])
        key = str(path)
        if key in counts:
            counts[key] += 1
    subscription = ctx.get_rendering_event_stream().create_subscription_to_pop_by_type(
        int(omni.usd.StageRenderingEventType.NEW_FRAME), rendered,
        name='jetmax.office.dataset.new_frame', order=1000)
    timeline=omni.timeline.get_timeline_interface()
    timeline.stop()
    base_from_world=np.eye(4);base_from_world[2,3]=-.005
    rows=[]
    # Gauge frames use the same mounted wrist camera and pad surfaces as the office frames.
    # The gauge width is never part of a controller or training image.
    from office_pad_gauges import gauge_scenes, save_gauge, finish_gauges
    gauges = gauge_scenes(first)
    (out/'gauges').mkdir()
    for idx,sc in enumerate([*gauges, *cases]):
        top=sc['instances'][0]
        rng=np.random.default_rng(sc['seed'])
        # Holdout lookdown is the same nominal workspace pose for the two heads.
        xy=np.array([.205,-.035]) if sc['split']=='test' else np.array(top['xy'])
        if top.get('offstage'):xy=np.array([.205,-.035])
        z=sc['support_base_m']+min(top['size_m'][2],.13)
        phase=sc['occlusion']
        if phase=='offset':xy+=rng.uniform(-.012,.012,2)
        if phase=='partial':xy+=rng.uniform(-.008,.008,2)
        z+=dict(hover=.035,offset=.037,near=.004,partial=-.010,coarse=.050)[phase]
        if sc['split']=='test':z=.215
        q=profile['initial_joint_positions'].copy()
        # Consistent mimic poses are recomputed by the URDF mechanism.
        for name in profile['mimic_joints']:q.pop(name,None)
        if phase!='coarse':
            solutions=arm.inverse_all(np.r_[xy,z]-profile['arm_mount']['xyz_m'])
            if solutions:
                angles=min(solutions,key=lambda v:np.linalg.norm(np.array(v)-[q[k] for k in profile['arm_joint_names']]))
                q.update(zip(profile['arm_joint_names'],angles))
        gap=sc.get('gauge_m',.075 if phase in ('hover','offset','coarse') else .042)
        q['gripper_drive']=geo.width_to_joint(gap)
        apply_preview_pose(stage,'/World/JetMax',urdf,dict(profile,initial_joint_positions=q))
        for objname in ('Object','Second'):stage.RemovePrim('/World/Task/'+objname)
        place_scan(stage,sc,False,capture_index=idx)
        tray=UsdGeom.Xformable(stage.GetPrimAtPath('/World/Task/Tray'))
        footprint=tray_fixture(sc['support_base_m'])
        tray.GetPrim().GetAttribute('xformOp:translate').Set(Gf.Vec3d(*(np.array(footprint['position'])+[0,0,.005])))
        tray.GetPrim().GetAttribute('xformOp:scale').Set(Gf.Vec3f(*footprint['dimensions']))
        mat=UsdShade.Material.Get(stage,'/World/DeskMaterials/'+('Oak' if sc['condition']=='day_wood' else 'GreyLaminate'))
        for path in ('/World/Task/Tray','/World/DeskFinish'):
            UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(path)).Bind(mat)
        for light,power in [('Window',4500),('Bounce',2000)]:
            UsdLux.RectLight(stage.GetPrimAtPath('/World/'+light)).GetIntensityAttr().Set(power*sc['light_scale'])
        timeline.set_current_time((idx+1)/30.)
        start_counts = counts.copy()
        poses,_=urdf_pose(urdf,q)
        diagnostics = {}
        for attempt in range(40):
            # Allow buffered results from before this scene edit to clear even
            # when two placements or unloaded apertures use the same camera pose.
            for _ in range(8):
                app.update()
            if timeline.is_playing():raise RuntimeError('unexpected motion during dataset render')
            ready=True
            for cam,(product,anns) in products.items():
                spec=rig.specs[cam]
                advances = counts[str(product.path)] - start_counts[str(product.path)]
                try:
                    k,pose=calibration_from_render(anns['CameraParams'].get_data(),base_from_world,spec['resolution'])
                    rgb=anns['rgb'].get_data()
                    delta = float(np.max(np.abs(pose-poses[spec['parent']]@spec['parent_from_optical'])))
                    diagnostics[cam] = dict(new_render_events=advances, pose_max_abs_error=delta,
                                            rgb_shape=list(rgb.shape))
                    ready &= advances >= 12 and rgb.shape[:2] == spec['resolution'][::-1] and delta < 8e-5
                except (RuntimeError,ValueError,KeyError,TypeError,AttributeError) as exc:
                    ready = False
                    diagnostics[cam] = dict(new_render_events=advances, error=repr(exc))
            if ready:break
        else:
            raise RuntimeError(f"paired camera render did not settle for {sc['id']}: {diagnostics}")
        if 'gauge_m' in sc:
            anns=products['wrist'][1]
            k,pose=calibration_from_render(anns['CameraParams'].get_data(),base_from_world,rig.specs['wrist']['resolution'])
            rgb=np.ascontiguousarray(np.asarray(anns['rgb'].get_data())[:,:,:3])
            save_gauge(out/'gauges',gap,rgb,k,pose,idx)
            if idx==len(gauges)-1:
                finish_gauges(out/'gauges',WORK/'config')
            continue
        views={}
        for cam,(product,anns) in products.items():
            size=rig.specs[cam]['resolution']
            k,pose=calibration_from_render(anns['CameraParams'].get_data(),base_from_world,size)
            rgb=np.ascontiguousarray(np.asarray(anns['rgb'].get_data())[:,:,:3])
            raw_ids=anns['instance_id_segmentation'].get_data()
            labels=instance_labels(raw_ids)
            packet=dict(rgb=rgb,K=k,base_from_optical=pose,camera=cam,frame_id=idx+1,sim_time=(idx+1)/30.)
            if cam=='base':
                packet['depth']=np.asarray(anns['distance_to_image_plane'].get_data()).reshape(size[::-1])
            diagnostics[cam].update(verify_annotators(raw_ids, idx, labels, sc, k, pose, packet.get('depth')))
            if cam=='base':
                lens=rig.office_lens
                labels=sensor_image(labels,k,lens,categorical=True)
                sensor_packet(packet,lens)
            stem=sc['id']+'-'+cam
            spl=sc['split']
            path=out/'images'/spl/(stem+'.png')
            if not cv2.imwrite(str(path),packet['rgb'][:,:,::-1]):raise OSError(path)
            label_file = out/'labels'/spl/(stem+'.txt')
            scorer_file = out/'scorer'/spl/(stem+'.npz')
            label_file.write_text(encode_labels(labels,sc['instances']))
            np.savez_compressed(scorer_file,instances=labels)
            views[cam] = dict(file=str(path.relative_to(out)), sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                render_sequence=counts[str(product.path)], **diagnostics[cam],
                label_sha256=hashlib.sha256(label_file.read_bytes()).hexdigest(),
                scorer_sha256=hashlib.sha256(scorer_file.read_bytes()).hexdigest(),
                pixels=[int(np.sum(labels==i)) for i in range(1,len(sc['instances'])+1)])
            if spl=='test':
                sensor_file = out/'sensor/test'/(stem+'.npz')
                np.savez_compressed(sensor_file,**packet)
                views[cam]['sensor_sha256'] = hashlib.sha256(sensor_file.read_bytes()).hexdigest()
        rows.append(dict(**sc,views=views))
        if idx%20==0: print('rendered',len(rows),'/',len(cases),sc['id'],views['base']['pixels'],flush=True)
    if reference != root:
        atomic_json(out/'manifest.json', dict(scenes=rows, optics=optics(), fixed_wrist=True,
                    training_manifest_sha256=hashlib.sha256((reference/'office-data/manifest.json').read_bytes()).hexdigest()))
        return
    # The old primitive fixtures train only the two simulation labels.
    old=Path(json.loads((root/'selection-review.json').read_text())['source'])/'dataset'
    primitives = []
    for path in sorted((old/'images/train').glob('*.png')):
        dest=out/'images/train'/('primitive-'+path.name)
        shutil.copyfile(path,dest)
        lines=[]
        for line in (old/'labels/train'/(path.stem+'.txt')).read_text().splitlines():
            idx,coords=line.split(' ',1)
            lines.append(str({80:0,81:1}[int(idx)])+' '+coords)
        label = out/'labels/train'/('primitive-'+path.stem+'.txt')
        label.write_text('\n'.join(lines))
        primitives.append(dict(image=str(dest.relative_to(out)), image_sha256=hashlib.sha256(dest.read_bytes()).hexdigest(),
                               label=str(label.relative_to(out)), label_sha256=hashlib.sha256(label.read_bytes()).hexdigest()))
    if not primitives:
        raise ValueError('no archived training images for the two primitive classes')
    (out/'dataset.yaml').write_text(yaml.safe_dump(dict(path=str(out),train='images/train',val='images/val',
                                   names=dict(enumerate(NAMES)))))
    atomic_json(out/'manifest.json', dict(scenes=rows, primitive_train=primitives, optics=optics(), fixed_wrist=True))
    # SimulationApp closes the dedicated stage and its shared render graph.
    # Detaching individual annotators here can release a node used by the other camera.
    subscription = None


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('root',type=Path)
    cli.add_argument('--kit-worker', action='store_true', help=argparse.SUPPRESS)
    args=cli.parse_args()
    out = args.root.resolve()/'office-data'
    if not args.kit_worker:
        if out.exists():
            cli.exit(1, f'capture directory already exists: {out}\n')
        completed = subprocess.run([sys.executable, '-B', __file__, str(args.root.resolve()), '--kit-worker'])
        if completed.returncode or (out/'render-failure.json').exists() or not (out/'manifest.json').is_file():
            cli.exit(1, f'capture did not complete; see {out}/render-failure.json and the render log\n')
        cli.exit()
    from isaacsim import SimulationApp
    app=SimulationApp({'headless':True,'renderer':'RayTracedLighting','anti_aliasing':1,'sync_loads':True,
                       'extra_args':['--/app/settings/persistent=0','--/persistent/physics/visualizationDisplayJoints=0',
                                     '--/app/viewport/createCameraModelRep=0','--/app/hydraEngine/waitIdle=true']},
                      experience=str(Path(os.environ['ASTREX_ISAAC_LAB_ROOT'])/'apps/isaaclab.python.kit'))
    try:
        from isaacsim.core.utils.extensions import enable_extension
        enable_extension('isaacsim.sensors.camera')
        app.update()
        generate(args.root.resolve(),app,out)
    except BaseException:
        # SimulationApp.close can terminate Python before its outer exception hook.
        import traceback
        traceback.print_exc()
        if out.is_dir():
            (out/'render-failure.json').write_text(json.dumps({'traceback': traceback.format_exc()}, indent=2))
        raise
    finally:
        app.close()

