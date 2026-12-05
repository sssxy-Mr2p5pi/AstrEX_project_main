"""One metric desktop frame shared by Isaac, MoveIt and the fixed-camera replay."""
import hashlib
import itertools
import json
import math
from pathlib import Path
from static_session import WORK

MODELS=WORK/"models/desk_office"
MUG_XY=(.224,.040)
MUG_SCALE=(.40,.40,.7933303)
DESK_SIZE=(1.6,.8,.032)
SUPPORT="/World/Task/DeskTop"
PROPS=(
    # prop, translation, rotation about Z, conservative world extents
    ("SM_MonitorPC_ON_1",(-.665,-.035,0.),0.,(-.77,-.305,0.),(-.56,.235,.54)),
    ("SM_KeyboardPC",(-.467,-.015,0.),0.,(-.547,-.195,0.),(-.387,.165,.017)),
)


def program():
    mug=json.loads((MODELS/"sources.json").read_text())["mug"]
    height=mug["height"]*MUG_SCALE[2]
    corners=[[value*scale for value,scale in zip(corner,MUG_SCALE)]
             for corner in itertools.product(*zip(mug["lo"],mug["hi"]))]
    turn = math.radians(15)
    dock = [0., .085, math.radians(4)]
    heading = dock[2] + turn
    # Start to the side so the rotor view shows the transition into alignment.
    spawn = [dock[0]-.15*math.cos(heading), dock[1]-.15*math.sin(heading), heading]
    return dict(scene="office_desk_mug", spawn=spawn, dock=dock,
        third_view=dict(eye=[.592,.707,.594], target=[-.018,.009,.144]),
        segments=[dict(vx=.05,vy=0.,wz=0.,duration=2.96),dict(vx=0.,vy=0.,wz=-turn/1.5,duration=1.5)],
        cup_scale=list(MUG_SCALE),cup_asset="cup-banded.usdc",
        rim=[*MUG_XY,height],fixture=dict(object_id="mug",object_rest_z=height/2,
            object_corners=corners,
            desktop_xy=[-.8,-.4,.8,.4],support_path=SUPPORT,
            wheel_links=["wheel_"+x+"_link" for x in ("fl","fr","rl","rr")],
            desk_obstacles=[dict(id=n,lo=lo,hi=hi) for n,_,_,lo,hi in PROPS]))


def place_mug(stage,spec,*,body_collider=False):
    """Set the pose, finish and dimensions on new or previously edited desktop stages."""
    from pxr import Gf,Sdf,UsdGeom
    if body_collider:
        root=UsdGeom.Cylinder.Define(stage,"/World/Task/Object")
        root.CreateRadiusAttr(cup_collision(spec)[0])
        root.CreateHeightAttr(spec['rim'][2]-spec['support_z'])
        from pxr import UsdShade
        from prepare_desk_assets import material
        proxy=material(stage,'/World/DeskMaterials/CupCollider')
        shader=UsdShade.Shader(stage.GetPrimAtPath('/World/DeskMaterials/CupCollider/Surface'))
        shader.CreateInput('opacity',Sdf.ValueTypeNames.Float).Set(0.)
        UsdShade.MaterialBindingAPI.Apply(root.GetPrim()).Bind(proxy)
    else:
        root=UsdGeom.Xform.Define(stage,"/World/Task/Object")
    x,y,h=spec["rim"]
    attr=root.GetPrim().GetAttribute("xformOp:translate")
    translation=UsdGeom.XformOp(attr) if attr else root.AddTranslateOp()
    support=spec.get('support_z',0.)
    translation.Set(Gf.Vec3d(x,y,(h+support)/2))
    root.SetXformOpOrder([translation])
    if spec.get('mug_yaw_deg'):
        root.AddRotateZOp(opSuffix='placement').Set(float(spec['mug_yaw_deg']))
    model=UsdGeom.Xform.Define(stage,"/World/Task/Object/YCB025")
    model.GetPrim().GetReferences().SetReferences([Sdf.Reference(str(MODELS/spec.get("cup_asset","cup.usdc")))])
    scale=spec.get("cup_scale",(1.,1.,1.))
    model.MakeMatrixXform().Set(Gf.Matrix4d().SetScale(Gf.Vec3d(*scale)))
    return root


def cup_collision(spec):
    """PhysX and MoveIt use the same metric body and handle envelopes."""
    sx,sy,sz=spec.get("cup_scale",(1.,1.,1.))
    if sx!=sy:
        raise ValueError("The cup body collider needs equal horizontal scales")
    if "cup_scale" in spec:
        # Contains all scan vertices outside the 46.8 mm radius body.
        offset=(.037*sx,-.03725*sy,.00075*sz)
        size=(.040*sx,.0305*sy,.0555*sz)
    else:
        offset=(.037,-.035,.002)
        size=(.040,.026,.052)
    return .0468*sx,offset,size,.118*sx*sy*sz


def compose(stage, run, spec, *, visual, combined=False):
    from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade, PhysxSchema
    import numpy as np
    from prepare_desk_assets import material
    from static_cameras import camera_specs, OPTICAL_TO_USD, optical_pose

    def ref(path,asset):
        xf=UsdGeom.Xform.Define(stage,path)
        xf.GetPrim().GetReferences().AddReference(str(asset))
        return xf
    def box(path,position,dimensions):
        cube=UsdGeom.Cube.Define(stage,path)
        cube.CreateSizeAttr(1.)
        cube.AddTranslateOp().Set(Gf.Vec3d(*position))
        cube.AddScaleOp().Set(Gf.Vec3f(*dimensions))
        return cube
    def collider(geom):
        UsdPhysics.CollisionAPI.Apply(geom.GetPrim())
        api=PhysxSchema.PhysxCollisionAPI.Apply(geom.GetPrim())
        api.CreateContactOffsetAttr(.001)
        api.CreateRestOffsetAttr(0.)
    def hide(geom):
        UsdGeom.Imageable(geom.GetPrim()).MakeInvisible()
    def bind(geom,mat):
        UsdShade.MaterialBindingAPI.Apply(geom.GetPrim()).Bind(mat)

    model=WORK/"models/jetmax_composite/robot_absolute.urdf"
    identity=[hashlib.sha256(p.read_bytes()).hexdigest() for p in (model,WORK/"config/robot_profile.json")]
    digest=hashlib.sha256(("".join(identity)+"mimic_true_self_collision_true_v1").encode()).hexdigest()[:16]
    asset=WORK/"generated"/digest/"jetmax_robot.usd"
    if not combined:
        if not asset.is_file(): raise RuntimeError("Prepare the accepted JetMax URDF import first")
        ref("/World/JetMax",asset)
    if 'scan_fixture' in spec:
        from office_scene import place_scan
        mug=place_scan(stage,spec['scan_fixture'],combined)
    else:
        mug=place_mug(stage,spec,body_collider=combined)
    half_z=(spec["rim"][2]-spec.get("support_z",0.))/2
    tabletop=box(SUPPORT,(0,0,-DESK_SIZE[2]/2),DESK_SIZE)
    tray=None
    if spec.get('tray'):
        tray=box('/World/Task/Tray',spec['tray']['position'],spec['tray']['dimensions'])
    if not visual or combined:
        if tray: collider(tray)
        if 'scan_fixture' not in spec:
            radius,handle_offset,handle_size,mass=cup_collision(spec)
        collider(tabletop)
        if 'scan_fixture' not in spec:
            UsdPhysics.RigidBodyAPI.Apply(mug.GetPrim())
            UsdPhysics.MassAPI.Apply(mug.GetPrim()).CreateMassAttr(mass)
            # Convex body and handle envelopes; these goals stay above the rim.
            if combined:
                collider(mug)
            else:
                cyl=UsdGeom.Cylinder.Define(stage,"/World/Task/Object/BodyCollider")
                cyl.CreateRadiusAttr(radius);cyl.CreateHeightAttr(2*half_z)
                collider(cyl);hide(cyl)
            handle=box("/World/Task/Object/HandleCollider",handle_offset,handle_size)
            collider(handle);hide(handle)
        for name,_,_,lo,hi in PROPS:
            geom=box("/World/Task/"+name,(np.array(lo)+hi)/2,np.array(hi)-lo)
            collider(geom);hide(geom)
        for prim in stage.Traverse():
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.)
        if not combined: return

    # Use the original arrangement of nearby desks, windows, floor and furnishings.
    room=ref("/World/Office",MODELS/"office-bay.usdc")
    anchor=json.loads((MODELS/"sources.json").read_text())["office"]["anchor"]
    room.AddTranslateOp(opSuffix="desk").Set(Gf.Vec3d(-anchor[0],-anchor[1],-anchor[2]))
    # Furnish the workstation aisle with native Office assets, below desk level.
    for label, asset_name, where, heading in (
        ("TaskChair","SM_ChairOffice",(-.18,-.81,-.75),-72.),
        ("Storage","SM_BookcaseA",(-2.4,-2.9,-.75),90.)):
        instance=ref("/World/OfficeFurniture/"+label,MODELS/"Props"/(asset_name+".usd"))
        instance.AddTranslateOp(opSuffix="placement").Set(Gf.Vec3d(*where))
        instance.AddRotateZOp(opSuffix="placement").Set(heading)
    metal=material(stage,"/World/DeskMaterials/Steel",color=(.085,.11,.115),rough=.48)
    wood=material(stage,"/World/DeskMaterials/Oak",texture=str(MODELS/"wood.jpg"),rough=.48)
    # UV coordinates on an explicit top face retain the grain of the wood scan.
    top=UsdGeom.Mesh.Define(stage,"/World/DeskFinish")
    top.CreatePointsAttr([(-.8,-.4,.00008),(.8,-.4,.00008),(.8,.4,.00008),(-.8,.4,.00008)])
    top.CreateFaceVertexCountsAttr([4]);top.CreateFaceVertexIndicesAttr([0,1,2,3])
    top.CreateSubdivisionSchemeAttr("none")
    st=UsdGeom.PrimvarsAPI(top).CreatePrimvar("st",Sdf.ValueTypeNames.TexCoord2fArray,"vertex")
    st.Set([(.005,.10),(.995,.10),(.995,.595),(.005,.595)])
    bind(top,wood)
    edge=material(stage,"/World/DeskMaterials/Edge",color=(.29,.18,.095),rough=.48)
    bind(tabletop,edge)
    if spec.get('desk_condition'):
        grey = material(stage,'/World/DeskMaterials/GreyLaminate',color=(.26,.29,.32),rough=.72)
        finish = wood if spec['desk_condition']=='day_wood' else grey
        bind(top,finish)
        if tray:
            bind(tray,finish)
    elif tray:
        bind(tray,edge)
    for i,(x,y) in enumerate(itertools.product((-.735,.735),(-.34,.34))):
        bind(box("/World/DeskLeg"+str(i),(x,y,-.388),(.047,.047,.718)),metal)
    for name,pos,degrees,_,_ in PROPS:
        xf=ref("/World/DeskProps/"+name,MODELS/"Props"/(name+".usd"))
        xf.AddTranslateOp(opSuffix="placement").Set(Gf.Vec3d(*pos))
        xf.AddRotateZOp(opSuffix="placement").Set(degrees)
    dome=UsdLux.DomeLight.Define(stage,"/World/Daylight")
    dome.CreateIntensityAttr(400.)
    dome.CreateColorAttr((.87,.91,1.))
    for key,position,target,size,power,color in (
        ("Window",(-.6,-1.3,1.9),(.1,0.,0.),(1.6,1.25),4500.,(1.,.92,.82)),
        ("Bounce",(1.2,.85,1.4),(0,0,.1),(1.5,1.2),2000.,(.87,.94,1.))):
        lamp=UsdLux.RectLight.Define(stage,"/World/"+key)
        lamp.CreateWidthAttr(size[0]);lamp.CreateHeightAttr(size[1])
        lamp.CreateIntensityAttr(power*spec.get("light_scale",1.));lamp.CreateColorAttr(color)
        forward=np.asarray(target)-position
        pose=optical_pose(position,forward,[0,0,1])@OPTICAL_TO_USD
        lamp.AddTransformOp().Set(Gf.Matrix4d(pose.T.tolist()))

    if combined: return
    manifest={"cameras":{}}
    housing=material(stage,"/World/DeskMaterials/CameraBody",color=(.055,.062,.064),rough=.5)
    for name,s in camera_specs("rotor").items():
        parent=s["parent"] if s["parent"].startswith("/") else "/World/JetMax/"+s["parent"]
        path=parent+"/DeskCamera_"+name
        pose=s["parent_from_optical"]
        if name=="third":
            view=spec.get("third_view", {"eye":[.78,.82,.48], "target":[.035,-.035,.14]})
            eye=np.array(view["eye"])
            pose=optical_pose(eye,np.array(view["target"])-eye,[0,0,1])
        cam=UsdGeom.Camera.Define(stage,path)
        width=10*s["aperture"]
        cam.CreateHorizontalApertureAttr(width);cam.CreateVerticalApertureAttr(.75*width)
        cam.CreateFocalLengthAttr(width/(2*math.tan(math.radians(s["hfov_deg"])/2)))
        cam.CreateClippingRangeAttr((.005,25.))
        cam.AddTransformOp().Set(Gf.Matrix4d((pose@OPTICAL_TO_USD).T.tolist()))
        if name!="third":bind(box(path+"/Housing",(0,0,.009),(.022,.016,.014)),housing)
        manifest["cameras"][name]={"prim_path":path,"resolution_wh":[800,600] if name=="third" else [480,360],
                                    "parent_from_optical":pose.tolist(),"horizontal_fov_deg":s["hfov_deg"]}
    (run/"desk-cameras.json").write_text(json.dumps(manifest))



def validate_model():
    import sys
    from static_session import CHECKOUT
    sys.path[:0]=[str(WORK/"ros2_ws/src/jetmax_sim_bridge"),str(WORK/"python")]
    from jetmax_sim_bridge.configuration import validate_generated_config,validate_gui_acceptance
    validate_generated_config(CHECKOUT)
    return validate_gui_acceptance(CHECKOUT)


def planning_scene(spec,to_base,yaw):
    import numpy as np
    orientation=[0.,0.,math.sin(-yaw/2),math.cos(-yaw/2)]
    def shape(name,kind,dims,pos):
        return dict(id=name,shape=kind,dimensions=list(dims),position=to_base(pos),orientation=orientation)
    h=spec["rim"][2]
    x,y=spec["rim"][:2]
    radius,handle_offset,handle_size,_=cup_collision(spec)
    handle_center=np.array((x,y,h/2))+handle_offset
    objects=[shape("desktop","box",DESK_SIZE,(0,0,-DESK_SIZE[2]/2)),
             shape("mug_body","cylinder",(h,radius),(x,y,h/2)),
             shape("mug_handle","box",handle_size,handle_center)]
    for o in spec["fixture"]["desk_obstacles"]:
        lo,hi=np.array(o["lo"]),np.array(o["hi"])
        objects.append(shape(o["id"],"box",hi-lo,(hi+lo)/2))
    return dict(objects=objects)


