"""Encode matched standalone videos and classify occlusion from retained RGB-D render products."""
import argparse
from collections import Counter
from functools import lru_cache
from hashlib import sha256
import itertools
import json
from pathlib import Path
import subprocess
import numpy as np
from PIL import Image, ImageDraw
from compare_mount_demo import font, MODE
from scene_safety import rotation_xyzw
from static_session import save, sha

FPS=15
PHASE={"opening":"起步准备","forward":"直行","turn":"顺时针转向","park":"停车",
       "reach":"伸臂对位","descend":"下降","hold":"悬停"}
GROUP={"opening":"opening","forward":"forward","turn":"turn","park":"park",
       "reach":"approach","descend":"approach","hold":"hold"}
COLORS=dict(visible=(65,203,134),robot=(241,157,63),unknown=(135,145,155),other=(91,149,237))


def read(p):
    return json.loads(p.read_text())


def silhouette(K, world, cube):
    """Pixel-centre pinhole rays intersect the actual oriented 30 mm cube, including outside the sensor."""
    R=rotation_xyzw(cube[3:])
    corners=np.array(list(itertools.product([-.015,.015],repeat=3)))@R.T+cube[:3]
    cam=(corners-world[:3,3])@world[:3,:3]
    if cam[:,2].min()<=.005:
        raise ValueError("Cube crosses near plane")
    uv=cam@K.T
    uv=uv[:,:2]/uv[:,2:3]
    lo=np.floor(uv.min(axis=0)).astype(int)
    hi=np.ceil(uv.max(axis=0)).astype(int)
    y,x=np.mgrid[lo[1]:hi[1]+1,lo[0]:hi[0]+1]
    rays=np.stack(((x+.5-K[0,2])/K[0,0],(y+.5-K[1,2])/K[1,1],np.ones_like(x)),axis=-1)
    rays=rays@world[:3,:3].T@R
    origin=(world[:3,3]-cube[:3])@R
    with np.errstate(divide="ignore"):
        a=(-.015-origin)/rays
        b=(.015-origin)/rays
    near=np.min(np.stack([a,b]),axis=0).max(axis=2)
    far=np.max(np.stack([a,b]),axis=0).min(axis=2)
    valid=(near<=far)&(far>0)
    return x[valid],y[valid],near[valid]


@lru_cache(None)
def id_map(directory,table):
    return {int(k):v for k,v in read(directory/("ids-%03d.json"%table)).items()}


def classify(directory,z,cube):
    x,y,near=silhouette(z["base_K"],z["base_pose"],cube)
    height,width=z["depth"].shape
    inside=(x>=0)&(x<width)&(y>=0)&(y<height)
    total=len(x)
    x,y,near=x[inside],y[inside],near[inside]
    ids=z["ids"][y,x]
    depths=z["depth"][y,x]
    names=id_map(directory,int(z["id_table"]))
    robot_ids=[k for k,v in names.items() if str(v).startswith("/World/JetMax/")]
    robot=np.isin(ids,robot_ids)
    full_robot=np.isin(z["ids"],robot_ids)&np.isfinite(z["depth"])&(z["depth"]>0)
    target=np.isin(ids,[k for k,v in names.items() if v=="/World/Task/Object"])
    valid=np.isfinite(depths)&(depths>0)
    # Depth is the renderer's optical Z in metres. Edge mismatches stay unresolved.
    seen=target&valid&(abs(depths-near)<=.003)
    front=valid&(depths<near)
    blocked=robot&front
    other=(~robot)&(~target)&front
    unknown=~(seen|blocked|other)
    counts=dict(visible=int(seen.sum()),robot=int(blocked.sum()),other=int(other.sum()),
                offscreen=int(total-len(x)),unknown=int(unknown.sum()))
    if not total or sum(counts.values())!=total:
        raise ValueError("Incomplete silhouette accounting")
    wx,wy,_=silhouette(z["wrist_K"],z["wrist_pose"],cube)
    wrist_in=float(np.mean((wx>=0)&(wx<320)&(wy>=0)&(wy<240)))
    owners=Counter()
    for rid,n in zip(*np.unique(ids[blocked],return_counts=True)):
        owners[names[int(rid)]]+=int(n)
    metrics=dict(pixels=total,counts=counts,fractions={k:v/total for k,v in counts.items()},
                 robot_body_paths=dict(owners),wrist_in_frame_fraction=wrist_in,
                 robot_image_fraction=float(full_robot.mean()),
                 cube_center_px=[float(x.mean()),float(y.mean())] if len(x) else None)
    mark=np.asarray(z["base"]).copy()
    for name,subset in (("visible",seen),("robot",blocked),("other",other),("unknown",unknown)):
        mark[y[subset],x[subset]]=COLORS[name]
    return metrics,mark


def layout(z, mode, row, detail):
    im=Image.new("RGB",(1280,720),"#14202a")
    d=ImageDraw.Draw(im)
    title=MODE[mode] if row["phase"]!="opening" else "同一起点"
    d.text((18,6),"JetMax  /  "+title,fill="white",font=font(27))
    d.text((820,10),PHASE[row["phase"]],fill="#e3af68",font=font(23))
    d.text((1112,12),f'{row["frame"]/15:05.2f} s',fill="white",font=font(21))
    for name,label,box in (("third","第三视角",(16,57,790,590)),("base","低位 RGB-D  /  86°",(820,49,440,268)),
                           ("wrist","腕部  /  80°",(820,365,440,268))):
        x,y,w,h=box
        d.text((x,y),label,fill="#b5dde4",font=font(18))
        src=Image.fromarray(z[name])
        scale=min(w/src.width,h/src.height)
        resized=src.resize((round(src.width*scale),round(src.height*scale)),Image.Resampling.BILINEAR)
        im.paste(resized,(x+(w-resized.width)//2,y+27))
    d.rectangle((0,683,1280,720),fill="#233542")
    d.text((17,686),detail,fill="white",font=font(18))
    return im


def aggregate(all_rows):
    summary={}
    for phase in dict.fromkeys(GROUP.values()):
        rows=[r for r in all_rows if GROUP[r["phase"]]==phase]
        n=sum(r["pixels"] for r in rows)
        avg={k:sum(r["counts"][k] for r in rows)/n for k in rows[0]["counts"]}
        worst=max(rows,key=lambda r:(r["fractions"]["robot"],-r["fractions"]["visible"],r["robot_image_fraction"]))
        summary[phase]=dict(frames=len(rows),pixel_weighted=avg,
                            mean_robot_image_fraction=float(np.mean([r["robot_image_fraction"] for r in rows])),
                            max_robot_image_fraction=max(r["robot_image_fraction"] for r in rows),worst_robot_frame=worst["frame"],
                            worst_robot_fraction=worst["fractions"]["robot"],
                            least_visible_frame=min(rows,key=lambda r:r["fractions"]["visible"])["frame"])
    return summary


def motion_checks(run,rows):
    with np.load(run/"trajectory.npz") as f:
        t,root,cube,links,names=(f[k] for k in ("t","root","cube","links","names"))
    results=read(run/"completed.json")
    xyz=links[:,list(names).index("tool_tcp"),:3]-cube[:,:3]
    stable=(t>=results["dock_window"][0])&(t<=results["arm"]["hover"]["window"][-1])
    dock_delta=np.ptp(root[stable],axis=0)
    duration=np.diff(results["dock_window"]).item()
    if np.max(dock_delta)>1e-5 or duration<.5:
        raise ValueError("Chassis did not remain at rest")
    holds={}
    for name,goal in (("pregrasp",.060),("hover",.035)):
        window=results["arm"][name]["window"]
        sample=xyz[(t>=window[0])&(t<=window[1])]
        err=np.linalg.norm(sample-[0,0,goal],axis=1)
        if not len(err) or np.max(err)>.012 or (name=="hover" and window[1]-window[0]<1):
            raise ValueError("Hover verification failed")
        holds[name]=dict(duration_s=window[1]-window[0],mean_height_mm=float(sample[:,2].mean()*1000),
                         maximum_target_error_mm=float(err.max()*1000))
    arm_start=next(r["frame"] for r in rows if r["phase"]=="reach")
    motion={}
    for mode in MODE:
        frames=(run/mode)
        with np.load(frames/("%04d.npz"%arm_start)) as f: before=f["base_pose"]
        with np.load(frames/("%04d.npz"%(len(rows)-1))) as f: after=f["base_pose"]
        R=before[:3,:3].T@after[:3,:3]
        motion[mode]=dict(displacement_mm=float(np.linalg.norm(before[:3,3]-after[:3,3])*1000),
                          angle_deg=float(np.degrees(np.arccos(np.clip((np.trace(R)-1)/2,-1,1)))))
    samples=[json.loads(line) for line in (run/"physical_samples.jsonl").read_text().splitlines()]
    jaws=[r["joint_positions"]["gripper_drive"] for r in samples if r["source_stamp"]>=rows[0]["stamp"]]
    if np.ptp(jaws)>.002:
        raise ValueError("Jaw moved during fixed-jaw demo")
    return dict(travel_mm=float(np.linalg.norm(root[-1,:2]-root[0,:2])*1000),
                heading_change_deg=float(np.rad2deg(root[-1,2]-root[0,2])),docking_error_mm=float(np.linalg.norm(root[-1,:2])*1000),
                parked_confirmation_s=duration,parked_pose_peak_to_peak=dock_delta.tolist(),holds=holds,
                jaw_range_rad=float(np.ptp(jaws)),camera_change_during_arm=motion,
                measured_poses=len(root),physical_session=results["session"])


def main(run,ffmpeg):
    modes=("chassis","rotor")
    metas={m:read(run/m/"frames.json") for m in modes}
    rows=metas["chassis"]["frames"]
    if rows!=metas["rotor"]["frames"] or not all(m["trajectory_sha256"]==sha(run/"trajectory.npz") for m in metas.values()):
        raise RuntimeError("Mismatched motion trace")
    with np.load(run/"trajectory.npz") as f:
        cubes=f["cube"]
    metrics={}
    first={}
    hashes={}
    for mode in modes:
        with np.load(run/mode/"0000.npz") as f:
            first[mode]={s:f[s] for s in ("base_K","base_pose","wrist_pose","third_pose")}
    if not all(np.allclose(first["chassis"][s],first["rotor"][s],rtol=0,atol=2e-5) for s in first["chassis"]):
        raise RuntimeError("Initial extrinsics or intrinsics disagree")
    for mode in modes:
        dest=run/("JetMax-"+MODE[mode]+".mp4")
        tmp=dest.with_suffix(".partial.mp4")
        cmd=[str(ffmpeg),"-loglevel","error","-y","-f","rawvideo","-pix_fmt","rgb24","-s","1280x720",
             "-framerate","15","-i","-","-an","-c:v","libx264","-preset","veryfast","-crf","18",
             "-tune","zerolatency","-threads","4","-pix_fmt","yuv420p","-movflags","+faststart",str(tmp)]
        entries=[]
        with subprocess.Popen(cmd,stdin=subprocess.PIPE) as enc:
            try:
                for row in rows:
                    idx=row["frame"]
                    file=("%04d.npz"%idx)
                    with np.load(run/mode/file) as f:
                        z=dict(f)
                    item,_=classify(run/mode,z,cubes[row["tick"]])
                    entries.append({**row,**item})
                    if row["phase"]=="opening":
                        # Same actually rendered stationary source and neutral title in both encodes.
                        if mode=="rotor":
                            with np.load(run/"chassis"/file) as ref:
                                for key in ("third","base","wrist"): z[key]=ref[key]
                        footer="固定夹指  /  同一条仿真轨迹"
                    else:
                        footer=f'红块投影面积    可见 {item["fractions"]["visible"]:.0%}     机器人遮挡 {item["fractions"]["robot"]:.0%}     画外 {item["fractions"]["offscreen"]:.0%}      |      机器人占 RGB-D 全画面 {item["robot_image_fraction"]:.0%}'
                    enc.stdin.write(layout(z,mode,row,footer).tobytes())
            finally:
                enc.stdin.close()
            if enc.wait(): raise RuntimeError("Encoding failed")
        # Decode every full frame, with SHA-256 in RGB24 after H.264/YUV conversion.
        check=subprocess.check_output([str(ffmpeg),"-loglevel","error","-xerror","-i",str(tmp),"-pix_fmt","rgb24",
                    "-f","framehash","-hash","sha256","-"],text=True)
        hashes[mode]=[line.rsplit(",",1)[1].strip() for line in check.splitlines() if not line.startswith("#")]
        if len(hashes[mode])!=len(rows) or "#dimensions 0: 1280x720" not in check or "#tb 0: 1/15" not in check:
            raise RuntimeError("Decoded frame dimensions, rate or count changed")
        (run/(mode+"-decoded.sha256")).write_text(check)
        tmp.replace(dest)
        metrics[mode]=aggregate(entries)
        with (run/(mode+"-occlusion.jsonl")).open("w") as stream:
            for item in entries: stream.write(json.dumps(item)+"\n")
    opening=sum(r["phase"]=="opening" for r in rows)
    if hashes["rotor"][:opening]!=hashes["chassis"][:opening]:
        raise RuntimeError("Decoded opening differs")
    boards={}
    for phase in ("forward","turn","approach","hold"):
        indices={metrics[m][phase]["worst_robot_frame"] for m in modes}
        for idx in sorted(indices):
            row=rows[idx]
            board=Image.new("RGB",(992,468),"#14202a")
            draw=ImageDraw.Draw(board)
            draw.text((15,8),f'{PHASE[row["phase"]]}   /   {idx/15:.2f} s   /   第 {idx} 帧（从 0 起）',
                      fill="white",font=font(22))
            for j,mode in enumerate(modes):
                with np.load(run/mode/("%04d.npz"%idx)) as f:
                    z=dict(f)
                item,mark=classify(run/mode,z,cubes[row["tick"]])
                x=18+j*492
                draw.text((x,50),MODE[mode]+f'   可见 {item["fractions"]["visible"]:.1%}  ·  遮挡 {item["fractions"]["robot"]:.1%}',fill="white",font=font(19))
                board.paste(Image.fromarray(z["base"]).resize((452,339)),(x,85))
                cropped=Image.fromarray(mark)
                # Inset presents the true depth/ID class map, without covering the primary RGB view.
                board.paste(cropped.resize((136,102)),(x+316,322))
            draw.text((16,434),"右下角为分类小图：绿为可见红块，橙为机器人遮挡，灰为边缘或缺失。",fill="#b5dde4",font=font(17))
            path=run/("%s-frame-%03d.png"%(phase,idx))
            board.save(path)
            boards.setdefault(phase,[]).append(path.name)
    starts={r["phase"]:r["frame"] for i,r in enumerate(rows) if i==0 or rows[i-1]["phase"]!=r["phase"]}
    save(run/"comparison.json",dict(trace_sha256=sha(run/"trajectory.npz"),frame_count=len(rows),
         fps=15,size=[1280,720],opening_frames=opening,first_frame_rgb_sha256=hashes["chassis"][0],phase_start_frames=starts,
         initial_max_matrix_diff={s:float(np.max(abs(first["chassis"][s]-first["rotor"][s]))) for s in first["chassis"]},
         metric="pixel-weighted projected cube silhouette; RTX instance ID plus optical-Z depth, 3 mm cube-depth agreement; unmatched samples reported as unknown",
         motion=motion_checks(run,rows),results=metrics,comparison_images=boards))
    print(run/"comparison.json")

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("run",type=Path)
    p.add_argument("--ffmpeg",required=True,type=Path)
    args=p.parse_args()
    main(args.run,args.ffmpeg)

