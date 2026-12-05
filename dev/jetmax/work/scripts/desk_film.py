"""Compose the rotor desk recording from matched MoveIt replies, PhysX states and Isaac renders."""
import argparse
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import tempfile

import numpy as np
from numba import njit
from PIL import Image, ImageDraw
from pxr import Usd, UsdGeom

from compare_mount_demo import font
from desk_scene import MODELS
from model_preview import urdf_pose
from scene_safety import rotation_xyzw
from static_session import CHECKOUT, WORK, sha


def read(path):
    return json.loads(path.read_text())


def signature(value):
    return sha256(json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()


def camera_points(points, pose):
    return (points - pose[:3, 3]) @ pose[:3, :3]


def project(points, intrinsics):
    if np.min(points[:, 2]) <= .005:
        raise ValueError("Geometry intersects the near plane")
    uvw = points @ intrinsics.T
    return uvw[:, :2] / uvw[:, 2:]


def collect_plans(run, trajectory, completed):
    events = [json.loads(line) for line in (run/"gateway/gateway.jsonl").read_text().splitlines()]
    replies = [e for e in events if e["event"] == "moveit_response"]
    if len(replies) != 2 or sum(e["event"] == "action_accepted" for e in events) != 2:
        raise ValueError("Expected two planner responses and two accepted arm actions")
    names = list(trajectory["names"])
    plans = []
    urdf = WORK/"models/jetmax_composite/robot_absolute.urdf"
    for phase in ("pregrasp", "hover"):
        result = read(run/(phase+".json"))["outcome"]["result"]
        command = result["command_id"]
        records = [e for e in events if e.get("command_id") == command]
        def one(event):
            record, = [r for r in records if r["event"] == event]
            return record
        raw, valid = one("moveit_response"), one("plan_validated")
        original, dispatched = raw["trajectory"], valid["trajectory"]
        uuid = one("action_accepted")["ros_goal_uuid"]
        if (raw["service"] != "/jetmax_sim/plan_kinematic_path" or result["status"] != "succeeded"
                or result["ros_goal_uuid"] != uuid or [uuid] != completed["arm"][phase]["goal"]
                or raw["execution_session"] != result["execution_session"]
                or signature(original) != valid["timing"]["input_trajectory_hash"]
                or signature(dispatched) != valid["trajectory_hash"] or valid["trajectory_hash"] != result["trajectory_hash"]
                or original["joint_names"] != dispatched["joint_names"]
                or [p["positions"] for p in original["points"]] != [p["positions"] for p in dispatched["points"]]):
            raise ValueError("Planner reply did not match the executed goal: "+phase)
        tick = np.searchsorted(trajectory["t"], raw["received_sim_stamp"])
        base = trajectory["links"][tick, names.index("base_link")]
        world_rot = rotation_xyzw(base[3:])
        xyz = []
        for point in original["points"]:
            joints = dict(zip(original["joint_names"], point["positions"]))
            poses, _ = urdf_pose(urdf, joints)
            xyz.append((world_rot @ poses["tool_tcp"][:3, 3] + base[:3]).tolist())
        plans.append(dict(phase=phase, service=raw["service"], command=command, goal=uuid,
                          received_sim_stamp=raw["received_sim_stamp"], original=original,
                          timing=valid["timing"], submitted_sha256=valid["trajectory_hash"],
                          base_link_xyzw=base.tolist(), tcp_world_m=xyz))
    return plans


@njit
def raster_depth(uv, z, triangles, origin, width, height):
    # Pinhole rays through pixel centres; perspective-correct depth at the nearest scan triangle.
    out = np.full((height, width), np.inf)
    for face in triangles:
        a, b, c = face
        x0, y0 = uv[a] - origin
        x1, y1 = uv[b] - origin
        x2, y2 = uv[c] - origin
        det = (y1-y2)*(x0-x2) + (x2-x1)*(y0-y2)
        if abs(det) < 1e-10:
            continue
        for iy in range(max(0, int(np.ceil(min(y0,y1,y2)-.5))), min(height, int(np.floor(max(y0,y1,y2)-.5))+1)):
            for ix in range(max(0, int(np.ceil(min(x0,x1,x2)-.5))), min(width, int(np.floor(max(x0,x1,x2)-.5))+1)):
                ux, uy = ix+.5-x2, iy+.5-y2
                w0 = ((y1-y2)*ux + (x2-x1)*uy) / det
                w1 = ((y2-y0)*ux + (x0-x2)*uy) / det
                w2 = 1-w0-w1
                if min(w0,w1,w2) >= -1e-8:
                    depth = 1/(w0/z[a]+w1/z[b]+w2/z[c])
                    out[iy,ix] = min(out[iy,ix], depth)
    return out


def cup_pixels(packet, points, faces, object_pose, labels):
    world = points @ rotation_xyzw(object_pose[3:]).T + object_pose[:3]
    coords = camera_points(world, packet["base_pose"])
    uv = project(coords, packet["base_K"])
    lo = np.floor(uv.min(axis=0)).astype(int)
    w,h = np.ceil(uv.max(axis=0)).astype(int)-lo+1
    depth = raster_depth(uv, coords[:,2], faces, lo, w, h)
    yy,xx = np.nonzero(np.isfinite(depth))
    ideal = depth[yy,xx]
    xx,yy = xx+lo[0], yy+lo[1]
    height,width = packet["ids"].shape
    inside = (xx>=0)&(xx<width)&(yy>=0)&(yy<height)
    ids = packet["ids"][yy[inside],xx[inside]]
    observed = packet["depth"][yy[inside],xx[inside]]
    target = np.isin(ids,[int(k) for k,v in labels.items() if v.startswith("/World/Task/Object/")])
    robot = np.isin(ids,[int(k) for k,v in labels.items() if v.startswith("/World/JetMax/")])
    finite = np.isfinite(observed)&(observed>0)
    visible = target&finite
    blocked = robot&finite&(observed < ideal[inside])
    return dict(total=len(xx), visible=int(visible.sum()), robot=int(blocked.sum()), outside=int((~inside).sum()),
                unresolved=int(inside.sum()-visible.sum()-blocked.sum()))


PHASES = dict(opening="出发前", forward="直行", turn="顺时针转向", park="停车",
              reach="转臂接近杯口", descend="下降对位", hold="定点悬停")
CYAN, GOLD = "#4be6fb", "#ffaf47"


def layout(packet, row, plans, trace, angles, coverage, start):
    idx, tick = row["frame"], row["tick"]
    frame = Image.new("RGB", (1280,720), "#111c24")
    draw = ImageDraw.Draw(frame)
    draw.text((18,4),"JetMax    /    书桌杯子",font=font(28),fill="#ffffff")
    draw.text((435,9),PHASES[row["phase"]],font=font(23),fill="#e6f3f5")
    draw.text((1120,9),f"{idx/15:05.2f} s",font=font(22),fill="#acc6cb")
    third = Image.fromarray(packet["third"])
    pen = ImageDraw.Draw(third)
    def pixels(world):
        uv=project(camera_points(np.asarray(world),packet["third_pose"]),packet["third_K"])
        return [tuple(x) for x in np.rint(uv).astype(int)]
    for plan in plans:
        if row["stamp"] >= plan["received_sim_stamp"]:
            path = pixels(plan["tcp_world_m"])
            pen.line(path, fill="#153843",width=7)
            pen.line(path, fill=CYAN,width=5)
    if tick >= start:
        points=pixels(trace[start:tick+1:2])
        if len(points)>1:
            pen.line(points,fill=GOLD,width=2)
        x,y=pixels(trace[tick:tick+1])[0]
        pen.ellipse((x-4,y-4,x+4,y+4),fill=GOLD,outline="#3b2911")
    frame.paste(third,(18,63))
    frame.paste(Image.fromarray(packet["base"]).resize((384,288),Image.Resampling.LANCZOS),(858,63))
    frame.paste(Image.fromarray(packet["wrist"]).resize((384,288),Image.Resampling.LANCZOS),(858,375))
    def tag(x,y,label):
        box=draw.textbbox((x+7,y+1),label,font=font(17))
        draw.rectangle((x,y,box[2]+8,y+28),fill="#172935")
        draw.text((x+7,y+1),label,font=font(17),fill="white")
    tag(18,63,"第三视角")
    tag(858,63,"转盘 RGB-D")
    tag(858,375,"腕部 80°")
    draw.rectangle((0,677,1280,720),fill="#1e303b")
    draw.line((21,699,49,699),fill=CYAN,width=5)
    draw.text((58,682),"MoveIt 规划",font=font(20),fill="white")
    draw.line((216,699,244,699),fill=GOLD,width=3)
    draw.text((254,682),"PhysX 末端回读",font=font(20),fill="white")
    draw.text((514,682),f"转盘 {angles[0]:+.1f}°    大臂 {angles[1]:+.1f}°",font=font(20),fill="#e5eff1")
    draw.text((865,682),f"杯子可见 {coverage['visible']/coverage['total']:.0%}   ·   固定夹指",font=font(19),fill="#e5eff1")
    return frame


def main(run, ffmpeg):
    run=run.resolve(strict=True)
    if Path.cwd()!=CHECKOUT or run.parent!=WORK.parent/"evidence/static-vision":
        raise ValueError("Use the Isaac worktree and its desk recording")
    directory=run/"desk-rotor"
    manifest=read(directory/"frames.json")
    program, completed=read(run/"program.json"),read(run/"completed.json")
    if manifest["trajectory_sha256"]!=sha(run/"trajectory.npz"):
        raise ValueError("Replay and motion traces differ")
    with np.load(run/"trajectory.npz") as data:
        trace=dict(data)
    plans=collect_plans(run,trace,completed)
    rows=manifest["frames"]
    names=list(trace["names"])
    measured=trace["links"][:,names.index("tool_tcp"),:3]
    start=int(np.searchsorted(trace["t"],plans[0]["received_sim_stamp"]))
    physical=[json.loads(line) for line in (run/"physical_samples.jsonl").read_text().splitlines()]
    if any(p["isaac_session"]!=completed["session"] for p in physical):
        raise ValueError("Mixed physical sessions")
    stamps=np.array([p["source_stamp"] for p in physical])
    angles=np.rad2deg([[p["joint_positions"][n] for n in ("arm_base","arm_shoulder")] for p in physical])
    model=Usd.Stage.Open(str(MODELS/program["cup_asset"]))
    mesh=UsdGeom.Mesh(model.GetPrimAtPath("/Cup/Scan"))
    if set(mesh.GetFaceVertexCountsAttr().Get())!={3}:
        raise ValueError("Expected triangulated YCB scan")
    vertices=np.asarray(mesh.GetPointsAttr().Get())*program["cup_scale"]
    faces=np.array(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1,3)
    tables={}
    sums={phase:Counter() for phase in PHASES}
    records=[]
    dest=run/"JetMax-转盘固定-书桌杯子.mp4"
    if dest.exists():
        raise FileExistsError(dest)
    with tempfile.TemporaryDirectory(dir=run) as td:
        tmp=Path(td)
        cmd=[str(ffmpeg),"-v","error","-f","rawvideo","-pix_fmt","rgb24","-s","1280x720","-r","15","-i","-",
             "-an","-c:v","libx264","-preset","fast","-crf","17","-pix_fmt","yuv420p","-threads","4",str(tmp/"video.mp4")]
        with subprocess.Popen(cmd,stdin=subprocess.PIPE) as enc:
            try:
                for row in rows:
                    idx,tick=row["frame"],row["tick"]
                    with np.load(directory/("%04d.npz"%idx)) as data:
                        packet=dict(data)
                    table=int(packet["id_table"])
                    if table not in tables:
                        tables[table]=read(directory/("ids-%03d.json"%table))
                    cover=cup_pixels(packet,vertices,faces,trace["object_pose"][tick],tables[table])
                    if cover["total"]<=0: raise ValueError("Empty projected cup scan")
                    sums[row["phase"]].update(cover)
                    j=int(np.argmin(abs(stamps-row["stamp"])))
                    if abs(stamps[j]-row["stamp"])>.05: raise ValueError("Joint readback missing")
                    frame=layout(packet,row,plans,measured,angles[j],cover,start)
                    enc.stdin.write(frame.tobytes())
                    records.append(dict(**row,angles_deg=angles[j].tolist(),tcp_world_m=measured[tick].tolist(),cup_pixels=cover))
            finally:
                enc.stdin.close()
            if enc.wait(): raise RuntimeError("Movie encoder failed")
        metadata=dict(schema="jetmax.desk.moveit.v1",fps=15,program=program,goals=plans,
                      description="Planning service trajectories, world TCP via URDF FK, and synchronized PhysX link readback. Fixed fingers.",
                      completed=completed,cameras=manifest["cameras"],source_trace_sha256=manifest["trajectory_sha256"],
                      frames=records,cup_pixels_by_phase=sums)
        comment=json.dumps(metadata,ensure_ascii=True,separators=(",",":"),allow_nan=False)
        escaped="".join(("\\"+c if c in "\\=;#" else c) for c in comment)
        (tmp/"meta").write_text(";FFMETADATA1\ncomment="+escaped+"\n")
        output=tmp/"delivery.mp4"
        subprocess.run([str(ffmpeg),"-v","error","-i",str(tmp/"video.mp4"),"-f","ffmetadata","-i",str(tmp/"meta"),
                        "-map","0:v","-map_metadata","1","-c","copy","-movflags","+faststart",str(output)],check=True)
        decoded=subprocess.check_output([str(ffmpeg),"-v","error","-xerror","-i",str(output),"-map","0:v",
                       "-f","framehash","-hash","sha256","-"],text=True)
        if (sum(not l.startswith("#") for l in decoded.splitlines())!=len(rows)
                or "#dimensions 0: 1280x720" not in decoded or "#tb 0: 1/15" not in decoded):
            raise ValueError("Decoded stream disagrees with frame index")
        tags=subprocess.check_output([str(ffmpeg),"-v","error","-i",str(output),"-f","ffmetadata","-"],text=True)
        if "comment="+escaped+"\n" not in tags:
            raise ValueError("Embedded planner and readback metadata did not round-trip")
        output.rename(dest)
    print(dest,flush=True)
    for phase,counts in sums.items():
        print(phase,{k:round(v/counts["total"],4) for k,v in counts.items() if k!="total"})

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    parser.add_argument("--ffmpeg",type=Path,required=True)
    args=parser.parse_args()
    main(args.run,args.ffmpeg)
