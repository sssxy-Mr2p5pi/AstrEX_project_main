"""Compose two synchronized Isaac recordings and score cube visibility offline."""
import argparse
from bisect import bisect_left
from collections import defaultdict
from functools import lru_cache
from itertools import product
import json
import math
from pathlib import Path
import shutil
import subprocess

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

FPS = 15
MODE = {"chassis": "车体固定", "rotor": "转盘固定"}
PHASE = {"locate": "定位与准备", "pregrasp": "接近预抓点", "confirm": "腕部确认",
         "hover": "下降至悬停点", "settle": "检查停稳"}
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"


def read(path):
    return json.loads(path.read_text())


def lines(path):
    with path.open() as stream:
        return [json.loads(line) for line in stream if line.strip()]


@lru_cache()
def font(size):
    return ImageFont.truetype(FONT, size)


def display(images, mount, label, when="", footer=""):
    canvas = Image.new("RGB", (1280, 720), "#15202b")
    draw = ImageDraw.Draw(canvas)
    draw.text((14, 7), "JetMax  /  " + MODE[mount] + "    " + label, font=font(27), fill="white")
    draw.text((1035, 14), when, font=font(18), fill="#abd9e3")
    for name, title, x, y, width, height in (
        ("third", "第三视角", 16, 68, 790, 590),
        ("base", "RGB-D  /  彩色", 820, 52, 444, 282),
        ("wrist", "腕部  /  80°", 820, 362, 444, 282),
    ):
        draw.text((x, y), title, font=font(18), fill="#abd9e3")
        if images:
            im = Image.fromarray(images[name])
            scale = min(width/im.width, height/im.height)
            im = im.resize((round(im.width*scale), round(im.height*scale)), Image.Resampling.BILINEAR)
            canvas.paste(im,(x+(width-im.width)//2, y+28+(height-im.height)//2))
    draw.rectangle((0, 686, 1280, 720), fill="#22313e")
    draw.text((14, 688), footer, font=font(18), fill="white")
    return canvas


def latest_truth(stamps, samples, t):
    i = bisect_left(stamps, t)
    options = range(max(0, i-1), min(len(samples), i+1))
    j = min(options, key=lambda j: abs(stamps[j]-t), default=None)
    return samples[j] if j is not None and abs(stamps[j]-t) <= 1/30 + 1e-6 else None


def red_pixels(rgb):
    r,g,b = np.moveaxis(rgb.astype(np.float32)/255., -1, 0)
    return (r>=.25) & (r>=1.5*np.maximum(g,b)) & (r-np.maximum(g,b)>=.12)


def visibility(frame, truth, config):
    # The cube pose is used only here, after the trial, for an independent silhouette.
    x,y,z,w = truth["object"]["quaternion"]
    norm = math.sqrt(x*x+y*y+z*z+w*w)
    axis = np.array([x,y,z])/norm
    w /= norm
    corners = np.array(list(product((-1,1), repeat=3))) * config["vision"]["cube_size_m"]/2
    xyz = corners + 2*np.cross(axis, np.cross(axis,corners) + w*corners) + truth["object"]["position"]
    bx,by,yaw = truth["base_pose"]
    cs,sn = math.cos(yaw),math.sin(yaw)
    delta = xyz - [bx,by,config["root_height_m"]]
    base = delta @ np.array([[cs,-sn,0],[sn,cs,0],[0,0,1]])
    pose = frame["base_base_from_optical"]
    optical = (base-pose[:3,3]) @ pose[:3,:3]
    if np.any(optical[:,2]<=0):
        return {"full":False, "coverage":0., "red_center_px":None, "valid_depth_fraction":None}
    points = optical @ frame["base_K"].T
    uv = points[:,:2] / points[:,2:3]
    red = red_pixels(frame["base"])
    h,w = red.shape
    inside = np.all((uv[:,0]>=1)&(uv[:,0]<w-1)&(uv[:,1]>=1)&(uv[:,1]<h-1))
    mask=np.zeros((h,w),np.uint8)
    cv2.fillConvexPoly(mask, cv2.convexHull(np.rint(uv).astype(np.int32)), 1)
    interior=cv2.erode(mask,np.ones((3,3),np.uint8)).astype(bool)
    observed = red & interior
    coverage = float(observed.sum()/interior.sum()) if np.any(interior) else 0.
    rr,cc = np.nonzero(observed)
    depth = frame["depth_m"][observed]
    vision=config["vision"]
    valid=np.isfinite(depth)&(depth>=vision["min_depth_m"])&(depth<=vision["max_depth_m"])
    return {"full":bool(inside and coverage>=.90),"coverage":coverage,
            "red_center_px":[float(cc.mean()),float(rr.mean())] if len(rr) else None,
            "valid_depth_fraction":float(valid.mean()) if len(valid) else None}


def timing(result):
    changes = []
    for event in result.get("events", []):
        if event.get("kind") != "command":
            continue
        phase = event["phase"]
        changes.append((event["dispatch_monotonic"],phase))
        if event.get("finished_monotonic") and event.get("verified_gateway_stop"):
            changes.append((event["finished_monotonic"],"confirm" if phase=="pregrasp" else "settle"))
    return sorted(changes)


def aggregate(rows):
    known = [r for r in rows if "full" in r]
    depths = [r["valid_depth_fraction"] for r in known if r["valid_depth_fraction"] is not None]
    centroids = [r["red_center_px"] for r in known if r["red_center_px"] is not None]
    return {"samples":len(rows), "matched_truth_frames":len(known),
            "fully_visible_frames":sum(r["full"] for r in known),
            "fully_visible_fraction":sum(r["full"] for r in known)/len(known) if known else None,
            "mean_valid_depth_fraction_in_red":float(np.mean(depths)) if depths else None,
            "red_center_first_last_px":[centroids[0],centroids[-1]] if centroids else None}


def encode_chapter(run, mode, review, out, pipe):
    record = read(run/"run.json")
    frozen = read(run/"freeze.json")
    if record["mode"]!="control" or record["case"]!="position_a" or record["rgbd_mount"]!=mode:
        raise ValueError("Unexpected case or camera mount: "+str(run))
    if record["scene_sha256"]!=review[mode]["scene_sha256"] or record["scene_sha256"]!=frozen["scene_sha256"]:
        raise ValueError("Recording differs from reviewed scene: "+str(run))
    result_files=list(run.glob("vision-trial-*/result.json"))
    result=read(result_files[0]) if len(result_files)==1 else {}
    status=read(run/"session-result.json")
    passed=status["status"]=="SIM_PASS" and result.get("status")=="PASS" and result.get("actual_ros_goal_count")==2
    reason=result.get("reason") or result.get("scoring_error") or "; ".join(result.get("independent_score",{}).get("errors",[])) or status.get("reason")
    for event in result.get("events", []):
        if event["kind"]=="command":
            outcome=event.get("outcome",{}).get("result") or {}
            if outcome.get("status")=="failed":
                reason=outcome.get("reason") or reason
    changes=timing(result)
    idx=lines(run/"recording/frames.jsonl")
    if not idx:
        raise ValueError("No synchronized frames in "+str(run))
    start_frames = [e["reference"] for e in result.get("events",[]) if e["kind"]=="sensor_frame"]
    if start_frames:
        idx = [item for item in idx if item["sim_time"]>=start_frames[0]["sim_time"]-.8]
    if result.get("finished_monotonic"):
        idx = [item for item in idx if item["capture_monotonic"]<=result["finished_monotonic"]]
    if not idx:
        raise ValueError("No synchronized frames during the task in "+str(run))
    truth=lines(run/"physical_samples.jsonl")
    stamps=[row["source_stamp"] for row in truth]
    config=result.get("config") or read(Path(__file__).resolve().parents[1]/"config/ros_static_vision.json")
    rows=[]; last_tick=None; last_images=None; missing=0
    first_pose=None
    for item in idx:
        if last_tick is not None and item["tick"]<=last_tick:
            raise ValueError("Nonincreasing recording ticks")
        if last_tick is not None and item["tick"]-last_tick>1:
            blank=display(None,mode,"采集缺帧",footer="这一段没有同步画面").tobytes()
            for _ in range(item["tick"]-last_tick-1):
                pipe.write(blank); missing+=1
        tick=item["tick"]; last_tick=tick
        phase=next((phase for when,phase in reversed(changes) if when<=item["capture_monotonic"]),"locate")
        row={"file":item["file"],"sim_time":item["sim_time"],"phase":phase}
        sample=latest_truth(stamps,truth,item["sim_time"])
        with np.load(run/"recording"/item["file"],allow_pickle=False) as frame:
            if sample is not None:
                row.update(visibility(frame,sample,config))
                row["arm_base_rad"]=sample["joint_positions"]["arm_base"]
            pose=frame["base_base_from_optical"]
            if first_pose is None:
                first_pose=pose.copy()
            rot=first_pose[:3,:3].T @ pose[:3,:3]
            row["camera_rotation_deg"]=float(np.degrees(np.arccos(np.clip((np.trace(rot)-1)/2,-1,1))))
            row["camera_displacement_mm"]=float(1000*np.linalg.norm(first_pose[:3,3]-pose[:3,3]))
            last_images={name:frame[name] for name in ("base","wrist","third")}
        picture=display(last_images,mode,PHASE[phase],f"仿真  {item['sim_time']:.2f} s",
                        "固定夹指  /  桌面红块抓取对位")
        pipe.write(picture.tobytes())
        rows.append(row)
    title="完成悬停" if passed else "本次试验中止"
    short_reason=str(reason or "验收未通过")
    if "multiple substantial cyan" in short_reason:
        short_reason="腕部识别到两个青色候选，末段下降未下发"
    elif "SIM_LONG_FRAME" in short_reason:
        short_reason="SIM_LONG_FRAME  /  仿真长帧，预抓动作中止"
    goals=result.get("actual_ros_goal_count")
    footer=f"ROS Goal  {goals if goals is not None else '未核实'}    |    "+("已核实到位、停稳" if passed else short_reason[:95])
    last=display(last_images,mode,title,footer=footer).tobytes()
    for _ in range(FPS*2): pipe.write(last)
    with (out/(mode+"-frame-metrics.jsonl")).open("w") as stream:
        for r in rows: stream.write(json.dumps(r,allow_nan=False)+"\n")
    by_phase=defaultdict(list)
    for row in rows: by_phase[row["phase"]].append(row)
    ref_result=result.get("independent_score",{})
    return {"run":str(run),"passed":passed,"reason":reason,"actual_ros_goal_count":goals,
            "actual_ros_goal_ids":result.get("actual_ros_goal_ids",[]),"synchronized_frames":len(idx),
            "missing_ticks":missing,"source_time_range":[idx[0]["sim_time"],idx[-1]["sim_time"]],
            "render_capture":read(run/"recording/capture.json"),"all":aggregate(rows),
            "by_phase":{phase:aggregate(v) for phase,v in by_phase.items()},
            "max_camera_rotation_deg":max(r["camera_rotation_deg"] for r in rows),
            "max_camera_displacement_mm":max(r["camera_displacement_mm"] for r in rows),
            "target_error_m":ref_result.get("target_errors_m"),"tcp_hover_error_m":ref_result.get("tcp_hover_error_m"),
            "wrist_confirmed":any(e["kind"]=="wrist_confirmation" for e in result.get("events",[])),
            "stop":ref_result.get("stop"),"result_file":str(result_files[0]) if len(result_files)==1 else None,
            "encoded_frames":len(idx)+missing+FPS*2}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--chassis",type=Path,required=True)
    parser.add_argument("--rotor",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--ffmpeg",default=shutil.which("ffmpeg"))
    args=parser.parse_args()
    if not args.ffmpeg: parser.error("Specify --ffmpeg")
    review=read(args.output/"preview-check.json")
    destination=args.output/"JetMax-dual-mount.mp4"
    temp=destination.with_suffix(".partial.mp4")
    cmd=[args.ffmpeg,"-v","error","-y","-f","rawvideo","-pix_fmt","rgb24","-s","1280x720","-r",str(FPS),
         "-i","pipe:0","-an","-c:v","libx264","-preset","veryfast","-crf","20","-pix_fmt","yuv420p",
         "-movflags","+faststart",str(temp)]
    stats={}
    with subprocess.Popen(cmd,stdin=subprocess.PIPE) as proc:
        try:
            for mode in MODE: stats[mode]=encode_chapter(getattr(args,mode),mode,review,args.output,proc.stdin)
        finally:
            proc.stdin.close()
        if proc.wait(): raise RuntimeError("Video encoder failed")
    subprocess.run([args.ffmpeg,"-v","error","-xerror","-i",str(temp),"-f","null","-"],check=True)
    metadata=args.output/"chapters.ffmetadata"
    start=0
    with metadata.open("w") as stream:
        stream.write(";FFMETADATA1\n")
        for mode,chapter in stats.items():
            end=start+chapter["encoded_frames"]
            stream.write(f"[CHAPTER]\nTIMEBASE=1/{FPS}\nSTART={start}\nEND={end}\ntitle={MODE[mode]}\n")
            start=end
    muxed=args.output/"JetMax-dual-mount.chapters.partial.mp4"
    subprocess.run([args.ffmpeg,"-v","error","-y","-i",str(temp),"-i",str(metadata),"-map","0:v",
                    "-c","copy","-map_metadata","1","-map_chapters","1","-movflags","+faststart",str(muxed)],check=True)
    subprocess.run([args.ffmpeg,"-v","error","-xerror","-i",str(muxed),"-map","0:v:0","-f","null","-"],check=True)
    muxed.replace(destination)
    temp.unlink()
    stats["full_visibility_definition"]="All 8 cube corners inside; red pixels cover >=90% of the projected silhouette eroded by one pixel. Nearest independent physics snapshot within 1/30 s."
    (args.output/"comparison.json").write_text(json.dumps(stats,indent=2,ensure_ascii=False,allow_nan=False)+"\n")
    print(destination)

if __name__=="__main__":
    main()
