"""Open the actual desktop scene in Isaac's Stage editor, on the stationary start frame."""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import tempfile
import time

import numpy as np
from desk_scene import compose, place_mug, program, validate_model
from static_session import CHECKOUT,WORK


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--preview-dir",type=Path)
    cli.add_argument("--from-scene",type=Path,help="Copy a saved office preview, preserving the editor view and other objects")
    cli.add_argument("--headless",action="store_true")
    args=cli.parse_args()
    if Path.cwd()!=CHECKOUT: raise ValueError("Open the simulation checkout first.")
    validate_model()
    preview=(args.preview_dir or Path(tempfile.mkdtemp(prefix="jetmax-desk-preview-"))).resolve()
    preview.mkdir(parents=True,exist_ok=True)
    with (WORK/"isaac.lock").open("a+") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        from isaacsim import SimulationApp
        app=SimulationApp(dict(headless=args.headless,renderer="RayTracedLighting",anti_aliasing=1,
            width=1280,height=800,sync_loads=True,extra_args=[
                "--/app/settings/persistent=0","--/persistent/physics/visualizationDisplayJoints=0",
                "--/app/viewport/createCameraModelRep=0"]),
            experience=str(Path(os.environ["ASTREX_ISAAC_LAB_ROOT"])/"apps/isaaclab.python.kit"))
        try:
            show(app,preview,args.headless,args.from_scene)
        finally:
            app.close()


def show(app,preview,headless,source):
    import omni.usd
    import omni.timeline
    import omni.ui as ui
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.viewports import set_camera_view
    from omni.kit.viewport.utility import get_active_viewport
    from pxr import Gf,UsdGeom
    from model_preview import apply_preview_pose
    from static_cameras import apply_static_jaw_lock,OPTICAL_TO_USD,optical_pose
    enable_extension("isaacsim.sensors.camera")
    import omni.replicator.core as rep
    from PIL import Image
    timeline=omni.timeline.get_timeline_interface()
    timeline.stop()
    ctx=omni.usd.get_context()
    output=WORK/"generated/desk-office-rotor/JetMax-office-small-cup.usda"
    output.parent.mkdir(parents=True,exist_ok=True)
    if output.exists():
        # A previous preview may contain hand edits.
        from datetime import datetime
        output=output.with_stem(output.stem+"-"+datetime.now().strftime("%Y%m%d-%H%M%S-%f"))
    if source:
        source=source.resolve(strict=True)
        if source.parent!=output.parent or not ctx.open_stage(str(source)):
            raise ValueError("Select a saved office scene from the same directory")
        original=ctx.get_stage()
        if not original.GetPrimAtPath("/World/Task/Object/YCB025/Scan"):
            raise ValueError("The source scene does not contain the scanned mug")
        # Edit a separate named stage so saved viewport and room edits survive the revision.
        if not original.GetRootLayer().Export(str(output)):
            raise RuntimeError("Could not copy the saved desk")
        if not ctx.open_stage(str(output)):
            raise RuntimeError("Could not open the copied desk")
        stage=ctx.get_stage()
        place_mug(stage,program())
        layer=stage.GetRootLayer()
        data=dict(layer.customLayerData)
        if "omni_layer" in data:
            data["omni_layer"]={**data["omni_layer"],"authoring_layer":"./"+output.name}
        layer.customLayerData=data
        view=data.get("cameraSettings",{}).get("Perspective",{})
        eyes=view.get("position",[.78,.82,.48])
        target=view.get("target",[.035,-.035,.14])
    else:
        ctx.new_stage()
        stage=ctx.get_stage()
        UsdGeom.SetStageMetersPerUnit(stage,1.)
        UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
        spec=program()
        compose(stage,preview,spec,visual=True)
        profile=json.loads((WORK/"config/robot_profile.json").read_text())
        root="/World/JetMax"
        apply_preview_pose(stage,root,WORK/"models/jetmax_composite/robot_absolute.urdf",profile)
        apply_static_jaw_lock(stage,root,profile)
        x,y,yaw=spec["spawn"]
        mat=Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0,0,1),math.degrees(yaw)))
        mat.SetTranslateOnly(Gf.Vec3d(x,y,.005))
        UsdGeom.Xformable(stage.GetPrimAtPath(root)).MakeMatrixXform().Set(mat)
        eyes=[.78,.82,.48]
        target=[.035,-.035,.14]
        # A separate camera shows the scale of the desk in the room.
        wide=UsdGeom.Camera.Define(stage,"/World/RoomOverview")
        room_eye=np.array([1.47,1.38,.86])
        room_target=np.array([-.12,-.14,.05])
        wide.CreateHorizontalApertureAttr(16.);wide.CreateVerticalApertureAttr(12.)
        wide.CreateFocalLengthAttr(15.);wide.CreateClippingRangeAttr((.008,28.))
        wide.AddTransformOp().Set(Gf.Matrix4d((optical_pose(room_eye,room_target-room_eye,[0,0,1])@OPTICAL_TO_USD).T.tolist()))
        stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))
        # Persist the editor's starting perspective as well as all mounted optics.
        layer=stage.GetRootLayer()
        data=dict(layer.customLayerData)
        data["cameraSettings"]={"Perspective":{"position":Gf.Vec3d(*eyes),"target":Gf.Vec3d(*target)},"boundCamera":"/OmniverseKit_Persp"}
        layer.customLayerData=data
    if not layer.Export(str(output)): raise RuntimeError("Scene export failed")
    if not ctx.open_stage(str(output)): raise RuntimeError("Isaac could not open the exported USD")
    stage=ctx.get_stage()
    if not stage.GetPrimAtPath("/World/Task/Object/YCB025/Scan") or not stage.GetPrimAtPath("/World/Office"):
        raise RuntimeError("Desk or scanned mug missing after reopening the scene")
    set_camera_view(eye=np.array(eyes),target=np.array(target))
    vp=get_active_viewport()
    if vp:
        vp.fill_frame=False
        vp.set_texture_resolution((1200,800))
    for title in ("Simulation Settings","Replicator"):
        panel=ui.Workspace.get_window(title)
        if panel is not None: panel.visible=False
    from static_cameras import camera_specs
    root_path="/World/JetMax"
    manifest={}
    for name,calibration in camera_specs("rotor").items():
        parent=calibration["parent"]
        parent=parent if parent.startswith("/") else root_path+"/"+parent
        manifest[name]={"prim_path":parent+"/DeskCamera_"+name,
                        "resolution_wh":(800,600) if name=="third" else (480,360)}
    manifest["overview"]={"prim_path":"/World/RoomOverview","resolution_wh":[800,600]}
    products={}
    sensors={}
    try:
        for name,item in manifest.items():
            products[name]=rep.create.render_product(item["prim_path"],tuple(item["resolution_wh"]),name="Inspect_"+name)
            rgb=rep.AnnotatorRegistry.get_annotator("rgb")
            rgb.attach(products[name])
            sensors[name]=rgb
        for _ in range(65): app.update()
        if timeline.is_playing(): raise RuntimeError("The inspection scene must stay paused")
        for name,rgb in sensors.items():
            frame=np.asarray(rgb.get_data())
            if frame.shape[:2]!=tuple(reversed(manifest[name]["resolution_wh"])) or frame[:,:,:3].std()<2:
                raise RuntimeError("Missing inspection render for "+name)
            Image.fromarray(frame[:,:,:3]).save(preview/(name+".png"))
    finally:
        for name,rgb in sensors.items(): rgb.detach(products[name])
        for product in products.values(): product.destroy()
    (preview/"ready").write_text(str(output)+"\n")
    print("JETMAX_DESK_PREVIEW_READY",output,preview,flush=True)
    if not headless:
        while app.is_running() and not (preview/"close").exists():
            app.update()
            time.sleep(.025)

if __name__=="__main__":
    main()

