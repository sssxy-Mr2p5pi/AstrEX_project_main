#!/usr/bin/env python3
"""Replay actual paired sensor NPZs, then independently score physical truth.

Input JSON: {samples:[{id, t0:{base:[paths],wrist:[paths]},
t1:{base:[paths],wrist:[paths]}, lift_m:.015, physical_samples:path,
config:{...}}]}. Each path is relative to the manifest or absolute. The scorer
file is read only after perception decisions are complete; never fed to models.
Use --scan RUN for extraction/YOLO coverage when archived runs lack true pairs.
"""
from __future__ import annotations
import argparse
import hashlib
import json
from pathlib import Path
import queue
import sys
import threading
import time

import cv2
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'python'))
from jetmax_core.prelift_vision import (GraspRejected, build_mosaic, compare_observations,
    evidence_summary, inject_noise, observe_base, observe_wrist, parse_qwen, summarize_frames,
    verify_prelift)
from jetmax_core.prelift_models import SiliconFlowQwen, YoloSegDetector


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def write(path,value):Path(path).write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')

def load_packet(path):
    path=Path(path).resolve(strict=True)
    with np.load(path,allow_pickle=False) as archive:
        packet={k:archive[k].item() if archive[k].shape==() else np.array(archive[k],copy=True) for k in archive.files}
    packet['reference']=dict(path=str(path),sha256=sha(path),**{k:packet[k] for k in ('camera','frame_id','sim_time','capture_monotonic')})
    return packet


def independent_truth(path, t0, t1, lift_m):
    """Evaluation only: physical samples cannot influence a controller decision."""
    values=[json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]
    def nearest(summary):
        when=float(np.median([v['sim_time'] for v in summary['frames']['base']]))
        sample=min(values,key=lambda s:abs(s['source_stamp']-when))
        if abs(sample['source_stamp']-when)>.06:
            raise ValueError('truth_not_time_aligned')
        return sample
    a,b=nearest(t0),nearest(t1)
    obj_lift=float(b['object']['position'][2]-a['object']['position'][2])
    tcp_lift=float(b['tcp_world'][2]-a['tcp_world'][2])
    q0,q1=np.asarray(a['object']['quaternion']),np.asarray(b['object']['quaternion'])
    angle=2*np.arccos(np.clip(abs(q0@q1)/(np.linalg.norm(q0)*np.linalg.norm(q1)),-1,1))
    if tcp_lift < lift_m*.6:
        status='invalid_probe'
    elif obj_lift <= lift_m*.25:
        status='slip_or_empty'
    elif obj_lift < lift_m*.8 or angle > np.deg2rad(15):
        status='partial_or_tilted'
    else:
        status='stable'
    return dict(status=status,object_lift_m=obj_lift,tcp_lift_m=tcp_lift,rotation_delta_rad=float(angle),
        source_path=str(Path(path).resolve()),source_sha256=sha(path),source='independent_physical_observer',
        sample_stamps=[a['source_stamp'],b['source_stamp']])


def scan(run,output,detector):
    results=[]
    for case in sorted(Path(run).glob('M*')):
        if not case.is_dir():continue
        seen=set()
        for path in sorted((case/'vision').glob('*.npz')):
            packet=load_packet(path)
            camera=packet['camera']
            key=camera,packet['frame_id']
            if camera not in ('base','wrist') or key in seen:continue
            seen.add(key)
            start=time.monotonic()
            cfg={'shape':'cylinder' if case.name.startswith('M09') else 'box'}
            try:
                result=observe_base(packet,cfg,detector) if camera=='base' else observe_wrist(packet,cfg)
                row=dict(ok=True,observation=evidence_summary(result))
            except (GraspRejected,ValueError) as exc:
                row=dict(ok=False,error=getattr(exc,'code',type(exc).__name__))
            results.append(dict(case=case.name,camera=camera,frame=packet['reference'],elapsed_s=time.monotonic()-start,
                model_diagnostic=detector.last if detector is not None and camera=='base' else None,**row))
    report=dict(schema='jetmax.prelift_extraction_audit.v1',mode='actual_archived_frames_not_paired_validation',
        run=str(Path(run).resolve()),observations=results,model_identity=detector.identity if detector else None,
        limitation='No T0/T1 labels or grasp accuracy inferred from unpaired frames.')
    write(output/'extraction.json',report)
    return report


def bounded_model(provider,mosaic,timeout=2.5):
    replies=queue.Queue(maxsize=1)
    start=time.monotonic()
    def call():
        try:replies.put((True,provider(mosaic,timeout)))
        except Exception as exc:replies.put((False,type(exc).__name__))
    threading.Thread(target=call,daemon=True).start()
    while time.monotonic()-start<timeout:
        try:ok,value=replies.get(timeout=min(.01,timeout))
        except queue.Empty:continue
        elapsed=time.monotonic()-start
        if not ok:return dict(accepted=False,error=value,elapsed_s=elapsed)
        try:reply=parse_qwen(value)
        except (ValueError,TypeError):return dict(accepted=False,error='invalid_json',elapsed_s=elapsed)
        accepted=elapsed<timeout and reply['status']=='LIFTED_STABLE' and reply['confidence']>=.8 and all(reply[k] for k in ('base_top_clearly_above_red_line','table_gap_visible_at_bottom','wrist_object_size_preserved'))
        return dict(accepted=accepted,reply=reply,elapsed_s=elapsed,provider=evidence_summary(provider.last))
    return dict(accepted=False,error='deadline',elapsed_s=time.monotonic()-start,provider=evidence_summary(provider.last))


def summarize_scores(rows):
    scores={}
    for strategy in ('depth_only','edges_wrist','fusion','qwen_raw','qwen_annotated'):
        scores[strategy]={}
        for noise in ('clean','nominal','stress'):
            group=[r for r in rows if r['noise']==noise and r.get('truth',{}).get('status') in ('stable','slip_or_empty','partial_or_tilted') and r.get('strategies',{}).get(strategy) is not None]
            positive=[r for r in group if r['truth']['status']=='stable']
            negative=[r for r in group if r['truth']['status']!='stable']
            slip_miss=sum(r['strategies'][strategy]['accepted'] for r in negative)
            stable_reject=sum(not r['strategies'][strategy]['accepted'] for r in positive)
            elapsed=[r['strategies'][strategy]['elapsed_s'] for r in group]
            p95=float(np.percentile(elapsed,95)) if elapsed else None
            scores[strategy][noise]=dict(n=len(group),stable_n=len(positive),slip_or_partial_n=len(negative),
                slip_false_negative_n=slip_miss,slip_false_negative_rate=slip_miss/len(negative) if negative else None,
                stable_false_positive_n=stable_reject,stable_false_positive_rate=stable_reject/len(positive) if positive else None,
                p95_ms=p95*1000 if p95 is not None else None,hold_budget_fraction_p95=p95/15 if p95 is not None else None)
    return scores


def evaluate(manifest,output,detector,provider,max_qwen,seeds):
    data=json.loads(manifest.read_text())
    if not isinstance(data.get('samples'),list) or not data['samples']:
        raise ValueError('nonempty_samples_required')
    rows=[];qwen_calls=0
    for sample in data['samples']:
        def resolve(path):return (manifest.parent/path).resolve()
        raw={phase:{camera:[load_packet(resolve(p)) for p in sample[phase][camera]] for camera in ('base','wrist')} for phase in ('t0','t1')}
        cfg=sample.get('config',{})
        lift=float(sample.get('lift_m',.015))
        for noise in ('clean','nominal','stress'):
            for seed in range(1 if noise=='clean' else seeds):
                row=dict(id=sample['id'],noise=noise,seed=seed,strategies={})
                started=time.monotonic()
                try:
                    batches={}
                    for pi,phase in enumerate(('t0','t1')):
                        degraded={camera:[inject_noise(p,noise,seed*1000+pi*100+ci*10+i) for i,p in enumerate(raw[phase][camera])] for ci,camera in enumerate(('base','wrist'))}
                        batches[phase]=summarize_frames(degraded['base'],degraded['wrist'],cfg,detector)
                    t0,t1=batches['t0'],batches['t1']
                    compared=compare_observations(t0,t1,lift,cfg)
                    measured=time.monotonic()-started
                    metrics=compared['metrics']
                    row.update(metrics=metrics,observations={k:evidence_summary(v) for k,v in batches.items()})
                    row['strategies']['depth_only']=dict(accepted=bool(metrics['depth_valid'] and .65<=metrics['R_z']<=1.3),elapsed_s=measured)
                    row['strategies']['edges_wrist']=dict(accepted=bool(metrics['R_v'] is not None and metrics['R_v']>=.7 and metrics['R_s'] is not None and .92<=metrics['R_s']<=1.08 and abs(metrics['delta_gap_px'])<=3 and metrics['between_pads']),elapsed_s=measured)
                    fusion=verify_prelift(t0,t1,lift,cfg)
                    fusion['elapsed_s']+=measured
                    row['strategies']['fusion']=fusion
                    # Actual calls are explicitly capped, and only a clean actual pair is sent.
                    if noise=='clean' and provider is not None:
                        for annotated in (False,True):
                            if qwen_calls>=max_qwen:break
                            qwen_calls+=1
                            measured_provider=SiliconFlowQwen(key_file=provider.key_file,model=provider.model,annotated=annotated)
                            mosaic=build_mosaic(t0,t1,metrics,annotated=annotated)
                            name=sample['id']+('-annotated' if annotated else '-raw')
                            cv2.imwrite(str(output/(name+'.jpg')),cv2.cvtColor(mosaic,cv2.COLOR_RGB2BGR))
                            answer=bounded_model(measured_provider,mosaic)
                            row['strategies']['qwen_annotated' if annotated else 'qwen_raw']=answer
                            write(output/(name+'-qwen.json'),answer)
                            if annotated and compared['tier']=='gray_zone':
                                row['strategies']['fusion']={**answer,'elapsed_s':answer['elapsed_s']+measured,'tier':'qwen','reason':answer.get('error','measured_qwen')}
                    # Only after all decisions does the scorer receive simulator truth.
                    if 'physical_samples' in sample:
                        row['truth']=independent_truth(resolve(sample['physical_samples']),t0,t1,lift)
                    elif 'truth' in sample and sample['truth'].get('source')=='independent_blind_annotation':
                        row['truth']=sample['truth']
                    else:
                        row['truth']={'status':'unscored','reason':'independent_truth_missing'}
                except (GraspRejected,ValueError,KeyError) as exc:
                    row.update(error=getattr(exc,'code',type(exc).__name__),elapsed_s=time.monotonic()-started)
                    for strategy in ('depth_only','edges_wrist','fusion'):
                        row['strategies'][strategy]=dict(accepted=False,error=row['error'],elapsed_s=row['elapsed_s'])
                    if 'physical_samples' in sample:
                        refs={phase:{'frames':{camera:[packet['reference'] for packet in raw[phase][camera]] for camera in ('base','wrist')}} for phase in ('t0','t1')}
                        try:row['truth']=independent_truth(resolve(sample['physical_samples']),refs['t0'],refs['t1'],lift)
                        except (ValueError,KeyError):row['truth']={'status':'unscored','reason':'independent_truth_alignment_failed'}
                rows.append(row)
                write(output/'results.partial.json',dict(rows=rows,qwen_calls=qwen_calls))
    report=dict(schema='jetmax.prelift_ablation.v1',manifest=str(manifest.resolve()),manifest_sha256=sha(manifest),
        variants_are_sensor_replay_not_physical_runs=True,qwen_calls=qwen_calls,qwen_call_limit=max_qwen,
        model_identity=detector.identity if detector else None,rows=rows,scores=summarize_scores(rows))
    write(output/'results.json',report)
    return report


def manifest_from_run(run, output):
    """Derive replay inputs from exact controller-captured references, never invent frames."""
    run=Path(run).resolve(strict=True)
    result=json.loads((run/'result.json').read_text())
    task=json.loads((run/'controller.json').read_text())
    observed=result.get('prelift',{})
    if not all(phase in observed for phase in ('t0','t1')):
        raise ValueError('run_has_no_complete_t0_t1_capture')
    sample=dict(id=run.name,config={**task.get('strategy',{}),'shape':task['shape']},
        lift_m=task.get('strategy',{}).get('pre_lift_m',.015),physical_samples=str(run/'physical_samples.jsonl'))
    for phase in ('t0','t1'):
        sample[phase]={camera:[frame['path'] for frame in observed[phase]['frames'][camera]] for camera in ('base','wrist')}
    manifest=output/'manifest.json'
    write(manifest,dict(schema='jetmax.prelift_replay_manifest.v1',source_result=str(run/'result.json'),
        source_result_sha256=sha(run/'result.json'),samples=[sample]))
    return manifest


def main():
    p=argparse.ArgumentParser(description=__doc__)
    mode=p.add_mutually_exclusive_group(required=True)
    mode.add_argument('--manifest',type=Path);mode.add_argument('--scan',type=Path);mode.add_argument('--run',type=Path)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--weights',type=Path);p.add_argument('--device',default='cpu')
    p.add_argument('--key-file',type=Path);p.add_argument('--qwen',action='store_true')
    p.add_argument('--max-qwen',type=int,default=2);p.add_argument('--noise-seeds',type=int,default=5)
    a=p.parse_args()
    if not 0<=a.max_qwen<=8 or not 1<=a.noise_seeds<=100: p.error('invalid bounded evaluation budget')
    a.output.mkdir(parents=True,exist_ok=False)
    detector=YoloSegDetector(a.weights,device=a.device) if a.weights else None
    provider=SiliconFlowQwen(key_file=a.key_file) if a.qwen else None
    manifest=manifest_from_run(a.run,a.output) if a.run else a.manifest
    report=scan(a.scan,a.output,detector) if a.scan else evaluate(manifest,a.output,detector,provider,a.max_qwen,a.noise_seeds)
    print(json.dumps(dict(output=str(a.output.resolve()),mode=report['schema'],observations=len(report.get('observations',report.get('rows',[]))),qwen_calls=report.get('qwen_calls',0))))


if __name__=='__main__':main()
