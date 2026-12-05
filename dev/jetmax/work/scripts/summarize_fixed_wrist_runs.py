"""Collect completed fixed-mount runs. Keep every physics-rate attempt."""
import argparse
from collections import Counter
from pathlib import Path
import hashlib
import json
import math
import os

def read(path):
    return json.loads(path.read_text())

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def mm(v):
    return '—' if v is None else f'{v*1000:.1f}'

def num(v):
    return '—' if v is None else f'{v:.2f}'

def gui_review(case,outdir):
    """Pick synchronized RGB triplets at three points in the recorded controller trial."""
    import cv2
    import numpy as np
    path=case/'recording'
    if not (path/'frames.jsonl').is_file():
        return None
    rows=[json.loads(l) for l in (path/'frames.jsonl').read_text().splitlines()]
    if not rows:
        return None
    session=read(case/'result.json')
    start=session['frames'][0]['sim_time'] if session['frames'] else rows[0]['sim_time']
    rows=[r for r in rows if r['sim_time']>=start] or rows[-1:]
    panels=[]
    picks=[rows[0],rows[len(rows)//2],rows[-1]]
    for row in picks:
        views=[]
        with np.load(path/row['file'],allow_pickle=False) as packet:
            for name in ('base','wrist','third'):
                rgb=cv2.resize(packet[name],(320,240),interpolation=cv2.INTER_AREA)
                bgr=cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)
                cv2.rectangle(bgr,(0,0),(320,19),(35,35,35),-1)
                label=f"{case.name}  {name}  t={row['sim_time']:.2f} s"
                cv2.putText(bgr,label,(4,14),cv2.FONT_HERSHEY_SIMPLEX,.43,(255,255,255),1,cv2.LINE_AA)
                views.append(bgr)
        panels.append(np.hstack(views))
    dest=outdir/(case.name+'-views.jpg')
    if not cv2.imwrite(str(dest),np.vstack(panels)):
        raise IOError(str(dest))
    return {'file':dest.name,'sim_times_s':[r['sim_time'] for r in picks]}

def audit(case,row,session):
    result=read(case/'result.json')
    audit=result['audit']
    if not row['model_audit']['passed'] or audit['unexpected_actions']:
        raise ValueError('Invalid control evidence '+str(case))
    arm=result['arm_joints']
    phases={c['command_id']:c for c in result['commands']}
    goals=[e for e in audit['accepted_actions'] if phases[e['command_id']]['phase'] in ('hover','servo','descend','lift')]
    seen=set()
    lift_start, lift_stop = None, None
    for line in (case/'gateway/gateway.jsonl').open():
        event=json.loads(line)
        is_lift=phases.get(event.get('command_id'),{}).get('phase')=='lift'
        if event['event']=='plan_validated':
            if set(event['trajectory']['joint_names'])!=set(arm): raise ValueError('Unexpected axis in trajectory')
            seen.add(event['command_id'])
            if is_lift:
                lift_start=event['source_state_stamp']
        if is_lift and event['event']=='result' and event.get('stop_evidence',{}).get('stopped'):
            lift_stop=read(Path(event['stop_evidence']['reference']))['raw_source_stamp']
    if not all(e['command_id'] in seen for e in goals): raise ValueError('Missing planned trajectory')
    physics=case/'physical_samples.jsonl'
    errors=[]
    lift_samples=[]
    for line in physics.open():
        sample=json.loads(line)
        if (sample.get('engine_session') or sample.get('isaac_session')) != session:
            raise ValueError('Physics session changed in '+str(physics))
        x,y,z,w=sample['tcp_quaternion']
        heading=math.atan2(2*(x*y+w*z),1-2*(y*y+z*z))
        delta=heading-sample['joint_positions']['arm_base']
        errors.append(abs(math.degrees(math.atan2(math.sin(delta),math.cos(delta)))))
        if lift_start is not None and lift_stop is not None and lift_start<=sample['source_stamp']<=lift_stop:
            lift_samples.append((sample['tcp_world'],sample['object']['position']))
    measured_lift=None
    if len(lift_samples)>=2:
        tcp0,obj0=lift_samples[0]
        tcp1,obj1=lift_samples[-1]
        offset=lambda t,o: [a-b for a,b in zip(o,t)]
        measured_lift=dict(source_interval_s=[lift_start,lift_stop],samples=len(lift_samples),
            tcp_rise_m=tcp1[2]-tcp0[2],object_rise_m=obj1[2]-obj0[2],
            max_relative_slip_m=max(math.dist(offset(t,o),offset(tcp0,obj0)) for t,o in lift_samples))
    return {'joint_names':arm,'checked_arm_goals':len(goals),'trajectory_ids':sorted(seen),
        'physics_count':len(errors),'max_tcp_vs_arm_base_deg':max(errors),'source_sha256':sha(physics),
        'measured_lift_window':measured_lift}

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('out',type=Path);parser.add_argument('roots',nargs='+',type=Path)
    parser.add_argument('--require-review-suite', action='store_true',
                        help='Require exactly the original 27 fixed-wrist cases for one backend')
    args=parser.parse_args()
    output=args.out
    output.mkdir(exist_ok=False)
    attempts=[]
    rate_configs={}
    declarations={}
    runtime_digests=set()
    scene_digests=set()
    sessions=set()
    backends=set()
    for root in args.roots:
        selection=read(root/'selection.json') if (root/'selection.json').exists() else {'backend':'isaac'}
        backend=selection['backend']
        backends.add(backend)
        if len(backends)!=1:
            raise ValueError('Summarize each physics backend separately')
        matrix=read(root/'matrix-freeze.json')
        rate=matrix['physics']['step_hz']
        contract=dict(matrix,physics={k:v for k,v in matrix['physics'].items() if k!='step_hz'})
        scene_digests.add(json.dumps(contract, sort_keys=True))
        if len(scene_digests)!=1:
            raise ValueError('Physics-rate comparison has different scene or control parameters')
        bundle={p.name:sha(p) for p in (root/'fixed_wrist').iterdir()}
        source=read(root/'baseline.json')
        root_prefix=str(root.resolve())+'/'
        runtime_digests.add(json.dumps({k:v for k,v in source.items() if not k.startswith(root_prefix)},sort_keys=True))
        rate_configs.setdefault(rate,[]).append({'root':str(root),'scene_sha256':sha(root/'matrix-freeze.json'),
             'source_sha256':sha(root/'baseline.json'),'fixed_model_files':bundle})
        for spec in matrix['cases']:
            x,y=spec['world_xy_m']
            heading=math.atan2(y,x)
            diff=math.radians(spec['yaw_deg'])-heading
            length,width,_=spec['dimensions_m']
            required=width if spec['shape']=='cylinder' else abs(math.sin(diff))*length+abs(math.cos(diff))*width
            declarations[spec['id']]=dict(layout_check_only=True,nominal_heading_deg=math.degrees(heading),nominal_width_m=required)
        for row in read(root/'matrix_results.json'):
            if row.get('backend', 'isaac')!=backend:
                raise ValueError('Backend mismatch in '+str(root))
            case=Path(row['path'])
            if row.get('classification')=='infrastructure_failure' or not (case/'result.json').exists():
                reason=row.get('detail') or {}
                attempts.append(dict(case=row['case'],backend=backend,hz=rate,gui=row['gui'],passed=False,
                    outcome=row['outcome'],classification='infrastructure_failure',detail=reason.get('error'),
                    phase=reason.get('stage'),path=str(case)))
                continue
            result=read(case/'result.json')
            engine=read(case/'engine_readback.json')
            session=engine.get('engine_session') or engine.get('isaac_session')
            if (not session or row.get('engine_session',session)!=session
                    or engine.get('backend','isaac')!=backend):
                raise ValueError('Engine identity mismatch for '+str(case))
            extra=audit(case,row,session)
            if session in sessions: raise ValueError('Physics session was reused')
            sessions.add(session)
            if read(case/'run.json')['model_sha256']!=bundle['robot_absolute.urdf']:
                raise ValueError('Source URDF hash differs from this case’s frozen fixed-wrist model')
            gui_data=read(case/'recording/capture.json') if (case/'recording/capture.json').exists() else None
            if gui_data:
                gui_data['review']=gui_review(case,output)
            detail=result.get('details',{})
            gate=result.get('gate',detail)
            headings=result['headings']
            measured=[x for x in headings if x['source']=='joint_feedback']
            classification=row.get('classification') or (
                ('physical_pass' if row['outcome']=='GRASP_PASS' else 'expected_rejection') if row['passed'] else 'unexpected_result')
            attempts.append(dict(case=row['case'],backend=backend,hz=rate,gui=row['gui'],classification=classification,
                passed=row['passed'],outcome=row['outcome'],detail=detail.get('detail',detail.get('reason')),phase=detail.get('phase'),
                measured_heading_deg=math.degrees(measured[-1]['pad_axis_rad']) if measured else None,
                width_m=gate.get('required_width_m',gate.get('required_m',headings[-1]['projected_width_m'] if headings else None)),
                opening_m=gate.get('observed_open_m',gate.get('available_m') if any(c['phase']=='open' for c in result['commands']) else None),contact_lengths_m=gate.get('contact_lengths_m'),clearance_m=gate.get('swept_clearance_lower_bound_m'),
                goals=row['accepted_goal_counts'],physical=result['physical'],
                entire_run_physics=read(case/'physical-summary.json'),verification=extra,engine_session=session,
                synchronized_recording=gui_data,path=str(case)))
    if len(runtime_digests)!=1 or len({json.dumps(entry['fixed_model_files'],sort_keys=True)
           for group in rate_configs.values() for entry in group})!=1:
        raise ValueError('Source or derived model differs between runs')
    expected={(f'M{i:02d}',120,False) for i in range(1,15)}
    expected.update((case,120,True) for case in ('M05','M08','M09'))
    expected.update((case,hz,False) for hz in (240,480) for case in ('M01','M02','M03','M04','M09'))
    observed=Counter((a['case'],a['hz'],a['gui']) for a in attempts)
    missing=sorted(expected-set(observed))
    additional=sorted(set(observed)-expected)
    repeated=sorted(k for k,v in observed.items() if v>1)
    coverage=dict(expected=27,observed=len(attempts),complete=not (missing or additional or repeated),
                  missing=missing,additional=additional,repeated=repeated)
    totals={}
    for hz in rate_configs:
        group=[a for a in attempts if a['hz']==hz and not a['gui']]
        totals[hz]=dict(cases=len(group),physical_pass=[a['case'] for a in group if a['passed'] and a['outcome']=='GRASP_PASS'],
            expected_rejections=[a['case'] for a in group if a['passed'] and a['outcome']!='GRASP_PASS'],
            other_results=[a['case'] for a in group if a['classification']=='unexpected_result'],
            infrastructure_failures=[a['case'] for a in group if a['classification']=='infrastructure_failure'])
    records={'backend':backend,'coverage':coverage,'simulated_installation_angle_rad':0,'configurations':rate_configs,'nominal_geometry':declarations,
             'headless_results_by_hz':totals,'attempts':attempts}
    (output/'matrix_results.json').write_text(json.dumps(records,ensure_ascii=False,indent=2)+'\n')
    lines=['# 固定夹爪双摄抓取复测','',f"后端 {backend}，本次汇总包含 {len(attempts)} 条记录，涵盖原定 27 项中的 {len(expected & set(observed))} 项。",'','夹爪沿原模型零位刚性安装，指垫长轴随转盘改变朝向。每次从新渲染的 RGB-D 和腕部画面定位、计算投影宽度并规划。物体摆放角用来建场景和评分，控制器按视觉估计与关节反馈计算。M05 和 M08 重复同一 45° 工况。','',
     '每一行是一次独立启动。角度为关节反馈推得的指垫长轴相对基座角度，长度单位为 mm。整段双侧接触时长取连续接触最长值；抬升和滑移取独立评分器在抬升阶段的读数。','',
     '|工况|Hz|运行方式|结果与失败阶段|指垫角度 °|投影宽 / 开口|双侧预计接触长度|后方净空|下探 / 闭合 / 抬升 Goal|最长双触 s|全程最大物体升高|验收抬升 / 滑移|',
     '|---|---|---|---|---:|---|---|---:|---|---:|---:|---|']
    for a in attempts:
        status=' '.join(str(a[k]) for k in ('outcome','phase','detail') if a.get(k))
        rel=os.path.relpath(a['path'],output)
        lift=a.get('physical',{}).get('lift',{})
        goals=a.get('goals') or {}
        lengths=a.get('contact_lengths_m') or []
        lines.append('|'+ '|'.join([f"[{a['case']}]({rel}/)",str(a['hz']),'GUI' if a['gui'] else '无头',status,num(a.get('measured_heading_deg')),mm(a.get('width_m'))+' / '+mm(a.get('opening_m')),
            ' / '.join(map(mm,lengths)) or '—',mm(a.get('clearance_m')),' / '.join(str(goals.get(k,'—')) for k in ('descend','close','lift')),
            num(a.get('entire_run_physics',{}).get('longest_bilateral_contact_s')),
            mm(a.get('entire_run_physics',{}).get('maximum_object_rise_m')),
            mm(lift.get('lift_m'))+' / '+mm(lift.get('relative_slip_m'))])+'|')
    lines+=['','物理抓取要求双侧接触至少 0.12 s，物体抬升至少 40 mm，滑移不超过 20 mm。闭合阶段保留原停稳门限。抓取成功、预期反例拦截、基础设施故障分别计数。','',
        '上一版 M01、M02 抓取成功时，悬停腕轴分别约为 +9.79°、−14.43°。旧版 M01–M14 及 GUI 均使用含活动腕轴的物理模型，全部退出固定夹爪验收。']
    lines+=['','## 固定安装下的计算','','仿真采用原安装零位。预抓位的指垫长轴方向等于从转盘到估计目标中心的方位角。抵达后使用转盘关节反馈更新方向。长方体的横向投影为 `L × |sin(θ − ψ)| + W × |cos(θ − ψ)|`，其中 θ 是物体长边的视觉估计角，ψ 是指垫长轴方向。圆柱使用重建直径。开口两侧各留 8 mm，闭合目标等于终检投影宽度减 4 mm。','',
        '下表按建场景参数独立算出名义值，便于对照上表的视觉估计。控制器每次只读取当次视觉观测和关节反馈。','',
        '|工况|名义指垫角度 °|名义投影宽 mm|','|---|---:|---:|']
    lines.extend(f"|{case}|{row['nominal_heading_deg']:.2f}|{mm(row['nominal_width_m'])}|"
                 for case,row in declarations.items())
    lifted=[a for a in attempts if a.get('verification',{}).get('measured_lift_window')]
    if lifted:
        lines+=['','## 抬升时物体与夹爪的相对运动','',
            '每次从抬升轨迹规划的物理时间戳取样，截止于该命令停稳记录的物理时间戳。滑移取物体相对 TCP 位移的最大变化量。','',
            '|工况|Hz|TCP 升高 mm|物体净升高 mm|最大相对滑移 mm|','|---|---:|---:|---:|---:|']
        for a in lifted:
            sample=a['verification']['measured_lift_window']
            lines.append(f"|{a['case']}|{a['hz']}|{mm(sample['tcp_rise_m'])}|{mm(sample['object_rise_m'])}|{mm(sample['max_relative_slip_m'])}|")
    lines+=['','## 复核','','逐条核对实际物理引擎自由度、控制器关节名和已接收手臂 Goal 对应的 MoveIt 轨迹。完整的轨迹 ID、模型哈希、原始采样数量以及按 TCP 四元数独立核对的转盘角误差保存在 matrix_results.json。每个有物理记录的工况都有独立的引擎会话。']
    for a in attempts:
        recording=a.get('synchronized_recording') or {}
        if recording.get('review'):
            lines+=['',f"[{a['case']} GUI 三个视角，原始同步记录 {recording['frames']} 帧]({recording['review']['file']})"]
    summary=['## 实测结果','',
        '|物理频率|无头用例数|通过抓取验收|按预期拦截的反例|其他结果|基础设施故障|','|---|---:|---|---|---|---|']
    for hz,c in totals.items():
        summary.append(f"|{hz} Hz|{c['cases']}|{', '.join(c['physical_pass']) or '0'}|{', '.join(c['expected_rejections']) or '无'}|{', '.join(c['other_results']) or '无'}|{', '.join(c['infrastructure_failures']) or '无'}|")
    summary+=['','保持原闭合量、0.3 N·m 力矩和 0.02 rad/s 连续 0.5 s 的停稳门限。相同工况改变物理步长时重新取图、估计轮廓并规划。','']
    lines[6:6]=summary
    (output/'MATRIX_REPORT.md').write_text('\n'.join(lines)+'\n')
    print(Counter((a['hz'],a['gui'],a['outcome']) for a in attempts))
    if args.require_review_suite and not coverage['complete']:
        raise SystemExit('Incomplete or repeated review cases; see matrix_results.json')
if __name__=='__main__':main()
