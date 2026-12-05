"""Render paired RGB and independent visible-instance labels in a fixed-wrist MuJoCo fixture."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys

os.environ.setdefault("MUJOCO_GL", "egl")
sys.path.insert(0, "/usr/lib/python3/dist-packages")
import cv2
import mujoco
import numpy as np
import yaml

WORK = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(WORK / "python"))
from jetmax_core.gripper import GearedJawGeometry
from jetmax_core.kinematics import ArmGeometry, ArmLimits, JetMaxKinematics


def task_pose(model, data, q, aperture):
    for name, val in zip(("arm_base", "arm_shoulder", "arm_elbow", "gripper_drive"), (*q, aperture)):
        data.joint(name).qpos[0] = val
    for constraint in range(model.neq):
        if model.eq_type[constraint] == mujoco.mjtEq.mjEQ_JOINT:
            follower, source = model.eq_obj1id[constraint], model.eq_obj2id[constraint]
            v = data.qpos[model.jnt_qposadr[source]]
            data.qpos[model.jnt_qposadr[follower]] = np.polynomial.polynomial.polyval(v, model.eq_data[constraint, :5])


def save_view(renderer, model, data, camera, label, folder, split, stem):
    renderer.update_scene(data, camera=camera)
    rgb = renderer.render().copy()
    renderer.enable_segmentation_rendering()
    try:
        seg = renderer.render()
        mask = ((seg[:, :, 0] == model.geom("red_cube").id) &
                (seg[:, :, 1] == mujoco.mjtObj.mjOBJ_GEOM)).astype("uint8")
    finally:
        renderer.disable_segmentation_rendering()
    h, w = mask.shape
    parts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    # Ultralytics accepts one polygon per instance. Retain the principal visible island;
    # keep the complete binary raster independently for evaluation (including other islands).
    polygon = max(parts, key=cv2.contourArea) if parts else None
    text = ""
    if label is not None:
        if polygon is None or cv2.contourArea(polygon) < 6:
            raise ValueError("target outside camera")
        coords = polygon.reshape(-1, 2) / [w, h]
        text = str(label) + " " + " ".join(f"{x:.7f}" for x in coords.flat) + "\n"
    elif mask.any():
        raise ValueError("empty fixture contains target")
    for sub, pixels in (("images", rgb[:, :, ::-1]), ("masks", mask*255)):
        if not cv2.imwrite(str(folder/sub/split/(stem+".png")), pixels):
            raise OSError("could not save frame")
    (folder/"labels"/split/(stem+".txt")).write_text(text)
    return dict(image=f"images/{split}/{stem}.png", pixels=int(mask.sum()),
                sha256=hashlib.sha256(rgb.tobytes()).hexdigest())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("xml", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--coco-names", required=True, type=Path)
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    for split in ("train", "val"):
        for sub in ("images", "labels", "masks"):
            (out/sub/split).mkdir(parents=True)
    profile = json.loads((WORK/"config/robot_profile.json").read_text())
    limits = profile["joint_limits"]
    arm = JetMaxKinematics(ArmGeometry(**profile["arm_geometry"]), ArmLimits(*(
        tuple(limits[name][key] for name in profile["arm_joint_names"]) for key in ("lower", "upper"))))
    jaw = GearedJawGeometry(**{k:v for k,v in profile["gripper_geometry"].items() if k != "type"})
    model = mujoco.MjModel.from_xml_path(str(args.xml.resolve()))
    if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "tool_yaw") != -1:
        raise ValueError("fixture has a free wrist")
    data = mujoco.MjData(model)
    obj = model.geom("red_cube").id
    mat = model.geom_rgba[obj].copy()
    rows = []
    with mujoco.Renderer(model, height=240, width=320) as renderer:
        for stage, count in (("angled",40), ("aligned",25), ("hover",20), ("cylinder",10), ("empty",5)):
            for i in range(count):
                group = len(rows)
                split = "val" if i % 5 == 4 else "train"
                rng = np.random.default_rng(20261203 + group)
                xy = np.array([rng.uniform(.215,.248), rng.uniform(-.04,.04)])
                rect = stage == "angled" or (stage in ("aligned","hover") and i%2==1)
                cylinder = stage == "cylinder"
                dim = np.array([.054,.054,.085] if cylinder else ([.062,.032,.045] if rect else [.03]*3))
                heading = math.atan2(xy[1], xy[0])
                relative = math.radians(rng.uniform(15,45) * (-1 if i%2 else 1)) if stage=="angled" else 0.
                yaw = heading + relative
                projected = dim[0]*abs(math.sin(relative))+dim[1]*abs(math.cos(relative))
                lifted = .015 if stage=="aligned" and i%2==0 else 0.
                xyz = np.r_[xy, .150 + dim[2]/2 + lifted]
                hover = stage=="hover" or (stage=="angled" and i%3==0)
                tcp = xyz + np.r_[rng.uniform(-.003,.003,2), (dim[2]/2+.035 if hover else .003)]
                q = arm.inverse_all(tcp - np.asarray(profile["arm_mount"]["xyz_m"]) - data.mocap_pos[0])[0]
                gap = projected + (rng.uniform(.020,.045) if hover else rng.uniform(-.001,.005))
                if stage=="empty":
                    gap = .0 if i%2 else .060
                task_pose(model, data, q, jaw.width_to_joint(gap))
                model.geom_type[obj] = mujoco.mjtGeom.mjGEOM_CYLINDER if cylinder else mujoco.mjtGeom.mjGEOM_BOX
                model.geom_size[obj] = [dim[0]/2,dim[2]/2,0.] if cylinder else dim/2
                model.geom_rgba[obj] = mat if not cylinder or i%2 else [.62,.61,.60,1.]
                model.light_diffuse[0,:] = rng.uniform(.36,.62)
                pose = data.qpos[model.jnt_qposadr[model.body("red_cube").jntadr[0]]:][:7]
                pose[:3] = xyz if stage!="empty" else [-.8,.7,.06]
                pose[3:] = [math.cos(yaw/2),0.,0.,math.sin(yaw/2)]
                mujoco.mj_forward(model, data)
                views = {}
                for camera in ("base","wrist"):
                    views[camera] = save_view(renderer,model,data,camera,None if stage=="empty" else
                        (81 if cylinder else 80),out,split,f"{group:03d}-{camera}")
                rows.append(dict(group=group,split=split,stage=stage,hover=hover,yaw_deg=math.degrees(relative),
                                 lifted_m=lifted,views=views))
    names = yaml.safe_load(args.coco_names.read_text())["names"]
    names = dict(enumerate(names)) if isinstance(names,list) else dict(names)
    if len(names)!=80 or names[41]!="cup":
        raise ValueError("original COCO names required")
    names.update({80:"sim_block",81:"sim_cylinder"})
    (out/"dataset.yaml").write_text(yaml.safe_dump(dict(path=str(out),train="images/train",val="images/val",names=names)))
    (out/"manifest.json").write_text(json.dumps(dict(source=str(args.xml.resolve()),seed=20261203,scenes=rows),indent=2))
    print("Rendered",len(rows),"paired scenes",flush=True)


if __name__ == "__main__":
    main()

