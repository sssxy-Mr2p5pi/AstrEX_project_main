"""Reconstruct measured link poses and render synchronized RGB, depth and prim IDs."""
import json
from pathlib import Path
import numpy as np
from static_cameras import OPTICAL_TO_USD, calibration_from_render
from static_session import save, sha


def frame_grid(run, trace):
    t,root = trace["t"],trace["root"]
    if np.max(abs(np.diff(t)-1/120)) > 1e-5:
        raise ValueError("Incomplete physical trajectory")
    dx = np.linalg.norm(np.diff(root[:,:2],axis=0),axis=1)
    turn = abs(np.diff(root[:,2]))
    forward = np.where(dx>.0001)[0]+1
    rotate = np.where(turn>.0004)[0]+1
    tcp = trace["links"][:,list(trace["names"]).index("tool_tcp"),:3]
    stop = rotate[-1]+1
    arm = np.flatnonzero((np.arange(len(t))>stop) & (np.linalg.norm(tcp-tcp[stop],axis=1)>.0006))[0]
    completed = json.loads((run/"completed.json").read_text())
    hover_start = np.searchsorted(t,completed["arm"]["pregrasp"]["window"][1])
    descend = np.flatnonzero((np.arange(len(t))>hover_start)&(tcp[:,2]<tcp[hover_start,2]-.0006))[0]
    # Final second is a measured stationary hold, sampled on the same 15 Hz grid.
    final = np.searchsorted(t,completed["arm"]["hover"]["window"][0])
    start = forward[0]-12*8
    end = final+120
    if start<0 or end>=len(t):
        raise ValueError("Missing opening or stationary tail")
    steps = [(start,"opening"),(forward[0],"forward"),(rotate[0],"turn"),(stop,"park"),
             (arm,"reach"),(descend,"descend"),(final,"hold")]
    rows = [dict(frame=i,tick=int(k),stamp=float(t[k]),phase=next(s for j,s in reversed(steps) if k>=j))
            for i,k in enumerate(range(start,end+8,8))]
    return rows


def render(app, stage, run, mode, preview):
    import omni.replicator.core as rep
    from pxr import Gf, Usd, UsdGeom, Sdf
    from PIL import Image
    from omni.timeline import get_timeline_interface
    timeline = get_timeline_interface()
    timeline.stop()
    trace_path = run/"trajectory.npz"
    out = run/mode
    out.mkdir(exist_ok=True)
    with np.load(trace_path,allow_pickle=False) as z:
        trace = dict(z)
    grid = frame_grid(run, trace)
    manifest_path = run/"desk-cameras.json" if mode=="desk-rotor" else preview/"vision/camera_manifest.json"
    manifest=json.loads(manifest_path.read_text())
    def prim(path):
        obj=stage.GetPrimAtPath(path)
        if not obj: raise ValueError("Replay prim missing: "+path)
        return obj
    # A reset stack makes the measured world pose independent of the USD root offset.
    def world_op(obj):
        xf=UsdGeom.Xformable(obj)
        attr=obj.GetAttribute("xformOp:transform:traceWorld")
        op=UsdGeom.XformOp(attr) if attr else xf.AddTransformOp(opSuffix="traceWorld")
        xf.SetXformOpOrder([op],resetXformStack=True)
        return op
    ops=[world_op(prim("/World/JetMax/"+n)) for n in trace["names"]]
    object_prim=prim("/World/Task/Object")
    scale_attr=object_prim.GetAttribute("xformOp:scale")
    cube_scale=scale_attr.Get() if scale_attr else (1.,1.,1.)
    object_poses=trace["object_pose"] if "object_pose" in trace else trace["cube"]
    cube_op=world_op(object_prim)
    size=Gf.Matrix4d().SetScale(Gf.Vec3d(*cube_scale))
    def pose(a):
        x,y,z,qx,qy,qz,qw = map(float,a)
        mat=Gf.Matrix4d().SetRotate(Gf.Quatd(qw,Gf.Vec3d(qx,qy,qz)).GetNormalized())
        mat.SetTranslateOnly(Gf.Vec3d(x,y,z))
        return mat
    if mode=="rotor":
        # PhysX settles slightly away from the nominal URDF zero. Match the
        # parked optics using the measured initial parent poses, then keep
        # this one local transform rigidly attached for the entire replay.
        from static_cameras import camera_specs
        from scene_safety import rotation_xyzw
        def parent_world(name):
            v=trace["links"][grid[0]["tick"],list(trace["names"]).index(name)]
            mat=np.eye(4)
            mat[:3,:3]=rotation_xyzw(v[3:])
            mat[:3,3]=v[:3]
            return mat
        spec=manifest["cameras"]["base"]
        nominal=np.asarray(spec["parent_from_optical"])
        chassis=camera_specs("chassis")["base"]["parent_from_optical"]
        calibrated=np.linalg.solve(parent_world("arm_rotor"),parent_world("arm_mount")@chassis)
        # Re-orthonormalize the measured single-precision unit quaternions.
        u,_,vh=np.linalg.svd(calibrated[:3,:3])
        calibrated[:3,:3]=u@vh
        if np.max(abs(calibrated-nominal))>.0002:
            raise ValueError("Parked pose correction exceeds calibration allowance")
        xf=UsdGeom.Xformable(prim(spec["prim_path"]))
        correction=xf.AddTransformOp(opSuffix="matchedPark")
        xf.SetXformOpOrder([correction])
        correction.Set(Gf.Matrix4d((calibrated@OPTICAL_TO_USD).T.tolist()))
        spec.update(parent_from_optical=calibrated.tolist(),nominal_parent_from_optical=nominal.tolist())
        save(out/"mount-alignment.json",dict(initial_tick=grid[0]["tick"],
             calibration_parent="arm_rotor",translation_change_m=float(np.linalg.norm(calibrated[:3,3]-nominal[:3,3])),
             max_absolute_matrix_change=float(np.max(abs(calibrated-nominal)))))
    products={}
    ann={}
    for name,s in manifest["cameras"].items():
        products[name]=rep.create.render_product(s["prim_path"],tuple(s["resolution_wh"]),name="Trace_"+name)
        for kind in (("rgb","CameraParams","distance_to_image_plane","instance_id_segmentation")
                     if name=="base" else ("rgb","CameraParams")):
            a=rep.AnnotatorRegistry.get_annotator(kind)
            a.attach(products[name])
            ann[name,kind]=a
    mappings={}
    def step():
        for _ in range(4):
            app.update()
        if timeline.is_playing():
            raise RuntimeError("Unexpected physics during pose replay")
    try:
        for row in grid:
            i,k=row["frame"],row["tick"]
            with Sdf.ChangeBlock():
                for o,v in zip(ops,trace["links"][k]): o.Set(pose(v))
                cube_op.Set(size*pose(object_poses[k]))
            if not i:
                for _ in range(5): step()
            step()
            cache=UsdGeom.XformCache(Usd.TimeCode.Default())
            expected={name:np.array(cache.GetLocalToWorldTransform(prim(s["prim_path"]))).T @ OPTICAL_TO_USD
                      for name,s in manifest["cameras"].items()}
            for attempt in range(30):
                current={name:calibration_from_render(ann[name,"CameraParams"].get_data(),np.eye(4),
                                                       tuple(s["resolution_wh"]))[1]
                         for name,s in manifest["cameras"].items()}
                if all(np.max(np.abs(current[name]-pose))<2e-5 for name,pose in expected.items()):
                    break
                step()
            packet={}
            for name,s in manifest["cameras"].items():
                width,height=s["resolution_wh"]
                rgb=np.asarray(ann[name,"rgb"].get_data())
                if rgb.shape!=(height,width,4) or np.std(rgb[:,:,:3])<1:
                    raise ValueError("Bad RGB "+name)
                packet[name]=rgb[:,:,:3]
                params=ann[name,"CameraParams"].get_data()
                K,world=calibration_from_render(params,np.eye(4),(width,height))
                usd=np.array(cache.GetLocalToWorldTransform(prim(s["prim_path"]))).T @ OPTICAL_TO_USD
                if np.max(abs(usd-world))>2e-5:
                    raise ValueError(f"Stale rendered transform {name} at {i}: {np.max(abs(usd-world))}")
                packet[name+"_pose"]=world
                packet[name+"_K"]=K
            raw=ann["base","instance_id_segmentation"].get_data()
            ids=np.asarray(raw["data"]).reshape(tuple(reversed(manifest["cameras"]["base"]["resolution_wh"])))
            labels={str(k):v for k,v in raw["info"]["idToLabels"].items()}
            mapped={(int(k),str(v)) for k,v in labels.items()}
            if not any("/World/JetMax/" in v for _,v in mapped):
                raise RuntimeError("Missing robot identities: "+str(labels)[:1000])
            # ID tables may differ across frames. Keep the actual table with each frame.
            key=json.dumps(labels,sort_keys=True)
            if key not in mappings:
                mappings[key]=len(mappings)
                save(out/("ids-%03d.json"%mappings[key]),labels)
            depth=np.asarray(ann["base","distance_to_image_plane"].get_data()).reshape(tuple(reversed(manifest["cameras"]["base"]["resolution_wh"])))
            if not np.any(np.isfinite(depth)&(depth>0)&(depth<3)):
                raise RuntimeError("Missing depth")
            packet.update(depth=depth.astype("f4"),ids=ids.astype("u4"),id_table=mappings[key])
            np.savez_compressed(out/("%04d.npz"%i),**packet)
            if not i:
                for name in manifest["cameras"]:
                    Image.fromarray(packet[name]).save(out/("opening-"+name+".png"))
            if i%60==0: print(mode,i,"/",len(grid),flush=True)
        save(out/"frames.json",dict(trajectory_sha256=sha(trace_path),frames=grid,cameras=manifest["cameras"]))
    finally:
        for (name,_),a in ann.items(): a.detach(products[name])
        for rp in products.values(): rp.destroy()

