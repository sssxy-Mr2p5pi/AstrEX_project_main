"""Prepare O1/O2 fixtures. Only static desk collision boxes and the requested class enter control."""
import argparse
import json
import math
from pathlib import Path
import sys
import numpy as np

from desk_scene import DESK_SIZE, PROPS, cup_collision, program
from static_session import WORK
sys.path.insert(0,str(WORK/"python"))
from jetmax_core import geometry_from_spec
from jetmax_core.kinematics import ArmGeometry, ArmLimits, JetMaxKinematics, UnreachableError
from jetmax_core.visual_grasp_perception import vertical_geometry,sweep_clearance
from scene_safety import collision_corners


def fixtures():
    def box(name, center, dims):
        return dict(id=name,shape="box",dimensions=list(dims),
                    position=(np.array(center)-[0,0,.005]).tolist())
    boxes=[box("desktop",[0,0,-DESK_SIZE[2]/2],DESK_SIZE),box("table",[.224,-.04,.0775],[.120,.17,.155])]
    boxes.extend(box(name,(np.array(lo)+hi)/2,np.array(hi)-lo) for name,_,_,lo,hi in PROPS)
    return boxes


def office_spec(case):
    spec=program()
    cup_height=spec["rim"][2]
    xy=case["world_xy_m"]
    tray=fixtures()[1]
    spec.update(cup_asset="cup.usdc",tray=dict(position=(np.array(tray["position"])+[0,0,.005]).tolist(),
              dimensions=tray["dimensions"]),support_z=.155,rim=[*xy,.155+cup_height],mug_yaw_deg=case["yaw_deg"])
    spec["fixture"]["object_rest_z"]=.155+cup_height/2
    return spec


def ik_audit(xy,support,height,width):
    profile=json.loads((WORK/"config/robot_profile.json").read_text())
    geom=geometry_from_spec(profile["gripper_geometry"])
    limits=profile["joint_limits"]
    arm=JetMaxKinematics(ArmGeometry(**profile["arm_geometry"]),ArmLimits(*(
        tuple(limits[name][k] for name in profile["arm_joint_names"]) for k in ("lower","upper"))))
    opened=width+.024
    meta=profile["gripper_geometry_metadata"]
    v=vertical_geometry(dict(table_m=support,top_m=support+height),width,opened,geom,meta)
    positions=dict(hover=support+height+.035,grasp=v["grasp_z_m"],lift=v["grasp_z_m"]+.055)
    margins={}
    for name,z in positions.items():
        try:
            branches=arm.inverse_all(np.r_[xy,z]-profile["arm_mount"]["xyz_m"])
            margins[name]=max(min(min(q-lower,upper-q) for q,lower,upper in zip(branch,arm.limits.lower,arm.limits.upper))
                              for branch in branches)
        except UnreachableError:
            margins[name]=None
    corners=collision_corners(WORK/"models/jetmax_composite/robot_absolute.urdf")
    gap=sweep_clearance(np.r_[xy,positions["hover"]],math.atan2(xy[1],xy[0]),opened,positions["grasp"],
                        geom,corners,fixtures()) if support>0 else None
    return dict(support_base_m=support,positions=positions,margin_rad=margins,sweep_clearance_m=gap,
                pad_center_to_rim_m=v["overlap_m"],pad_physical_height_m=meta["pad_size_m"][2])


def prepare(out):
    out.mkdir(parents=True,exist_ok=False)
    base=json.loads((WORK/"config/visual_grasp_matrix.json").read_text())
    config=json.loads((WORK/"config/fixed_wrist_strategy.json").read_text())
    parent=next(v for v in base["cases"] if v["id"]=="M09")
    tests=[("O1",(.195,-.040),0.),("O2-plus",(.203,-.032),20.),("O2-minus",(.187,-.048),-20.)]
    base["cases"]=[]; audit={}
    for name,xy,angle in tests:
        case={**parent,"id":name,"world_xy_m":xy,"yaw_deg":angle+45.,"fault":None,"neighbor":False,
              "expected":"GRASP_PASS","office_mug":True}
        spec=office_spec(case)
        radius,_,_,mass=cup_collision(spec)
        width,height=2*radius,spec["rim"][2]-spec["support_z"]
        case.update(dimensions_m=[width,width,height],physics={"mass_kg":mass})
        audit[name]=[ik_audit(xy,s,height,width) for s in (-.005,.150)]
        proof=audit[name][1]
        if min(proof["margin_rad"].values())<.02 or proof["sweep_clearance_m"]<.004: raise ValueError(proof)
        base["cases"].append(case)
    (out/"office-base.json").write_text(json.dumps(base,indent=2))
    config.update(base_matrix="office-base.json",cases=[],end_face_profile=str(WORK/"config/fixed_wrist_end_faces.json"))
    # The matrix loader also verifies the wrist mount and marker hashes relative to the calibration.
    for name in ("ros_static_vision.json","visual_grasp_markers.json"):
        (out/name).write_bytes((WORK/"config"/name).read_bytes())
    config["strategy"].update(target_class="cup",allow_red_fallback=False)
    (out/"office.json").write_text(json.dumps(config,indent=2))
    (out/"ik.json").write_text(json.dumps(audit,indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("output",type=Path)
    prepare(p.parse_args().output)

