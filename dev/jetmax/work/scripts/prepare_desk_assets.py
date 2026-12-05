"""Prepare an offline subset of the Isaac 5.1 Office and a metric YCB 025_mug with its original UVs."""
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from pathlib import Path
import argparse
import io
import json
import math
import tarfile
import time
import urllib.request

import numpy as np
from PIL import Image
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt

OFFICE = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1/Isaac/Environments/Office/"
YCB = "https://ycb-benchmarks.s3.amazonaws.com/data/google/025_mug_google_16k.tgz"
WOOD = "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/wood_table_001/wood_table_001_diff_1k.jpg"
ANCHOR = (-20.34, 45.0, .75)


def fetch(url, path):
    if path.is_file():
        return path
    for attempt in range(3):
        try:
            with urllib.request.urlopen(url,timeout=45) as r:
                data = r.read()
            path.parent.mkdir(parents=True,exist_ok=True)
            path.write_bytes(data)
            return path
        except OSError:
            if attempt == 2: raise
            time.sleep(1)


def material(stage,path,color=(.45,.45,.45),texture=None,rough=.55):
    mat=UsdShade.Material.Define(stage,path)
    shader=UsdShade.Shader.Define(stage,path+"/Surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("roughness",Sdf.ValueTypeNames.Float).Set(rough)
    diff=shader.CreateInput("diffuseColor",Sdf.ValueTypeNames.Color3f)
    if texture:
        uv=UsdShade.Shader.Define(stage,path+"/UV")
        uv.CreateIdAttr("UsdPrimvarReader_float2")
        uv.CreateInput("varname",Sdf.ValueTypeNames.Token).Set("st")
        uv.CreateOutput("result",Sdf.ValueTypeNames.Float2)
        tex=UsdShade.Shader.Define(stage,path+"/Texture")
        tex.CreateIdAttr("UsdUVTexture")
        tex.CreateInput("file",Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(texture))
        for axis in ("S","T"):
            tex.CreateInput("wrap"+axis,Sdf.ValueTypeNames.Token).Set("repeat")
        tex.CreateInput("sourceColorSpace",Sdf.ValueTypeNames.Token).Set("sRGB")
        tex.CreateInput("st",Sdf.ValueTypeNames.Float2).ConnectToSource(uv.ConnectableAPI(),"result")
        tex.CreateOutput("rgb",Sdf.ValueTypeNames.Float3)
        diff.ConnectToSource(tex.ConnectableAPI(),"rgb")
    else:
        diff.Set(Gf.Vec3f(*color))
    shader.CreateOutput("surface",Sdf.ValueTypeNames.Token)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),"surface")
    return mat


def cup(raw,out):
    with tarfile.open(fetch(YCB,raw/"mug.tgz")) as archive:
        prefix="025_mug/google_16k/"
        lines=archive.extractfile(prefix+"textured.obj").read().decode().splitlines()
        texture=archive.extractfile(prefix+"texture_map.png").read()
    (out/"cup-albedo.png").write_bytes(texture)
    def vectors(tag,n):
        return np.asarray([[float(x) for x in line.split()[1:n+1]] for line in lines if line.startswith(tag+" ")])
    v,uv,n=vectors("v",3),vectors("vt",2),vectors("vn",3)
    faces=[[[int(x)-1 for x in corner.split("/")] for corner in line.split()[1:]] for line in lines if line.startswith("f ")]
    idx=np.array([corner for face in faces for corner in face])
    ring=v[v[:,2]>v[:,2].max()-.001]
    x,y=ring[:,:2].T
    cx,cy,_=np.linalg.lstsq(np.c_[2*x,2*y,np.ones(len(x))],x*x+y*y,rcond=None)[0]
    height=float(np.ptp(v[:,2]))
    v=v-[cx,cy,v[:,2].min()+height/2]
    # Point the handle sideways in the third view, retaining the metric size.
    direction=v[np.argmax(np.linalg.norm(v[:,:2],axis=1)),:2]
    yaw=math.radians(-42)-math.atan2(direction[1],direction[0])
    rot=np.array([[math.cos(yaw),math.sin(yaw)],[-math.sin(yaw),math.cos(yaw)]])
    v[:,:2]=v[:,:2]@rot
    n[:,:2]=n[:,:2]@rot
    stage=Usd.Stage.CreateNew(str(out/"cup.usdc"))
    root=UsdGeom.Xform.Define(stage,"/Cup")
    stage.SetDefaultPrim(root.GetPrim())
    UsdGeom.SetStageMetersPerUnit(stage,1)
    UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
    mesh=UsdGeom.Mesh.Define(stage,"/Cup/Scan")
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(v.astype("f")))
    mesh.CreateFaceVertexCountsAttr([len(f) for f in faces])
    mesh.CreateFaceVertexIndicesAttr(idx[:,0].tolist())
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(n[idx[:,2]].astype("f")))
    mesh.SetNormalsInterpolation("faceVarying")
    st=UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st",Sdf.ValueTypeNames.TexCoord2fArray,"faceVarying")
    st.Set(Vt.Vec2fArray.FromNumpy(uv.astype("f")))
    st.SetIndices(idx[:,1].tolist())
    mat=material(stage,"/Cup/Ceramic",texture="./cup-albedo.png",rough=.32)
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
    stage.GetRootLayer().Save()
    return dict(height=height,lo=v.min(0).tolist(),hi=v.max(0).tolist(),rim_xy_original=[cx,cy],
                yaw_rad=yaw,source=YCB,source_sha256=sha256((raw/"mug.tgz").read_bytes()).hexdigest())


def banded_cup(out):
    """Keep the metric scan and apply a height-mapped two-tone ceramic glaze."""
    stage=Usd.Stage.CreateNew(str(out/"cup-banded.usdc"))
    cup_root=UsdGeom.Xform.Define(stage,"/Cup")
    cup_root.GetPrim().GetReferences().AddReference("./cup.usdc")
    stage.SetDefaultPrim(cup_root.GetPrim())
    UsdGeom.SetStageMetersPerUnit(stage,1.)
    UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
    mesh=UsdGeom.Mesh(stage.GetPrimAtPath("/Cup/Scan"))
    z=np.asarray(mesh.GetPointsAttr().Get())[:,2]
    v=(z-z.min())/np.ptp(z)
    uv=np.column_stack((np.full_like(v,.5),v)).astype("f")
    coords=UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("glaze",Sdf.ValueTypeNames.TexCoord2fArray,"vertex")
    coords.Set(Vt.Vec2fArray.FromNumpy(uv))
    # Height coordinates keep both bands continuous across scan UV seams and the handle.
    count=256
    t=(np.arange(count)[::-1]+.5)/count
    cobalt=((t>.22)&(t<.53))|((t>.82)&(t<.89))
    colors=np.where(cobalt[:,None],[23,61,135],[247,236,208]).astype("uint8")
    Image.fromarray(np.repeat(colors[:,None,:],4,axis=1)).save(out/"cup-glaze.png")
    shader=UsdShade.Shader(stage.GetPrimAtPath("/Cup/Ceramic/Texture"))
    shader.GetInput("file").Set(Sdf.AssetPath("./cup-glaze.png"))
    shader.GetInput("wrapT").Set("clamp")
    reader=UsdShade.Shader(stage.GetPrimAtPath("/Cup/Ceramic/UV"))
    reader.GetInput("varname").Set("glaze")
    stage.GetRootLayer().Save()


def office(raw,out):
    root_layer=Sdf.Layer.FindOrOpen(str(fetch(OFFICE+"office.usd",raw/"office.usd")))
    room=Usd.Stage.CreateNew(str(out/"office-bay.usdc"))
    group=UsdGeom.Xform.Define(room,"/Office")
    room.SetDefaultPrim(group.GetPrim())
    UsdGeom.SetStageMetersPerUnit(room,1.)
    UsdGeom.SetStageUpAxis(room,UsdGeom.Tokens.z)
    shell=("SM_Wall","SM_Floor","SM_Window","SM_Blinds","SM_Plinth","SM_ColumnA","SM_Ceiling_6m")
    furniture=("SM_TableWork","SM_Chair","SM_StandTableWork","SM_PC","SM_Monitor","SM_Keyboard","SM_MousePad",
               "SM_Frame0","SM_TrashCan","SM_Bookcase","SM_BooksSet","SM_Plant","SM_SistemUnit")
    chosen={}
    for obj in root_layer.rootPrims[0].nameChildren:
        pos=obj.attributes.get("xformOp:translate")
        refs=obj.referenceList.prependedItems
        if not pos or len(refs)!=1 or not refs[0].assetPath.startswith("./Props/"): continue
        x,y,z=pos.default
        dx,dy=x-ANCHOR[0],y-ANCHOR[1]
        if not -.02<=z<=3.5:continue
        if obj.name.startswith(shell):
            if abs(dx)>7 or abs(dy)>7:continue
        elif obj.name.startswith(furniture):
            if max(abs(dx),abs(dy))>3.4 or (abs(dx)<.95 and abs(dy)<.68):continue
        else:continue
        dest=Sdf.Path("/Office/"+obj.name)
        Sdf.CopySpec(root_layer,obj.path,room.GetRootLayer(),dest)
        chosen[Path(refs[0].assetPath).name]=True
    for prop in ("SM_MonitorPC_ON_1.usd","SM_KeyboardPC.usd","SM_ChairOffice.usd","SM_BookcaseA.usd"):
        chosen[prop]=True
    props=out/"Props"; props.mkdir(exist_ok=True)
    textures=out/"Textures"; textures.mkdir(exist_ok=True)
    with ThreadPoolExecutor(8) as pool:
        list(pool.map(lambda name:fetch(OFFICE+"Props/"+name,raw/"Props"/name),chosen))
    specs={}
    for name in chosen:
        s=Usd.Stage.Open(str(raw/"Props"/name))
        mats=[]
        for prim in s.Traverse():
            if not prim.IsA(UsdShade.Material): continue
            child=next((p for p in prim.GetChildren() if p.IsA(UsdShade.Shader)),None)
            img=None
            if child:
                for tag in ("BaseColor","Base_Color","Albedo","Diffuse","Emission"):
                    a=child.GetAttribute("inputs:"+tag)
                    if a and isinstance(a.Get(),Sdf.AssetPath):
                        img=Path(a.Get().path).name; break
            mats.append((str(prim.GetPath()),img))
        specs[name]=mats
    images={img for mats in specs.values() for _,img in mats if img}
    def get_texture(img):
        src=fetch(OFFICE+"Materials/Textures/"+img,raw/"Textures"/img)
        with Image.open(src) as im:
            im.thumbnail((1024,1024),Image.Resampling.LANCZOS)
            im.convert("RGB").save(textures/(Path(img).stem+".jpg"),quality=91)
    with ThreadPoolExecutor(6) as pool: list(pool.map(get_texture,images))
    for name,mats in specs.items():
        layer=Sdf.Layer.FindOrOpen(str(raw/"Props"/name))
        layer.Export(str(props/name))
        stage=Usd.Stage.Open(str(props/name))
        for path,img in mats:
            stage.RemovePrim(path)
            color=(.50,.50,.47)
            if "Glass" in path: color=(.47,.61,.67)
            material(stage,path,color=color,texture=("../Textures/"+Path(img).stem+".jpg") if img else None)
        stage.GetRootLayer().Save()
    room.GetRootLayer().Save()
    print("Office",len(chosen),"props,",len(images),"texture maps",flush=True)
    return dict(source=OFFICE+"office.usd",anchor=ANCHOR,props=sorted(chosen),
                original_sha256=sha256((raw/"office.usd").read_bytes()).hexdigest())


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("cache",type=Path)
    parser.add_argument("output",type=Path)
    args=parser.parse_args()
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
    mug=cup(args.cache,out)
    banded_cup(out)
    wood=fetch(WOOD,args.cache/"wood.jpg")
    (out/"wood.jpg").write_bytes(wood.read_bytes())
    values=dict(mug=mug,desk_texture=WOOD,office=office(args.cache,out))
    (out/"sources.json").write_text(json.dumps(values,indent=2)+"\n")

if __name__=="__main__":
    main()

