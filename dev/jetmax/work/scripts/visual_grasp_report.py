"""Format per-case measurements and camera overlays from immutable trial records."""
import json
import os
from pathlib import Path
import cv2
import numpy as np

def millimeters(value):
    return '—' if value is None else f'{1000*value:.2f}'

def overlay(run,result):
    panels=[]
    refs=result.get('frames',[])
    for camera in ('base','wrist'):
        ref=next((r for r in reversed(refs) if r['camera']==camera),None)
        if ref is None:
            continue
        with np.load(ref.get('effective_packet',ref['path']),allow_pickle=False) as packet:
            frame=cv2.cvtColor(packet['rgb'],cv2.COLOR_RGB2BGR)
            if camera=='base':
                gate=result.get('gate') or result.get('details',{})
                obj=gate.get('object') or result.get('coarse')
                if obj:
                    points=[[*obj['center_xy'],obj['top_m']]]
                    optical=(np.asarray(points)-packet['base_from_optical'][:3,3])@packet['base_from_optical'][:3,:3]
                    projected=optical@packet['K'].T
                    if projected[0,2]>0:
                        px=tuple(np.rint(projected[0,:2]/projected[0,2]).astype(int))
                        cv2.drawMarker(frame,px,(255,255,255),cv2.MARKER_CROSS,12,1)
            elif result.get('servo'):
                servo=result['servo'][-1]
                for point in servo['pad_pixels']:
                    cv2.circle(frame,tuple(np.rint(point).astype(int)),4,(20,240,40),1)
                cv2.drawMarker(frame,tuple(np.rint(servo['pixel']).astype(int)),(255,255,255),cv2.MARKER_CROSS,12,1)
        label=f"{camera}  frame {ref['frame_id']}   t={ref['sim_time']:.3f} s"
        cv2.rectangle(frame,(0,0),(frame.shape[1],18),(25,25,25),-1)
        cv2.putText(frame,label,(4,13),cv2.FONT_HERSHEY_SIMPLEX,.38,(255,255,255),1,cv2.LINE_AA)
        panels.append(frame)
    if panels:
        cv2.imwrite(str(run/'observations.jpg'),np.hstack(panels))

def summarize_contacts(run):
    """Independent full-run telemetry, including trials blocked before a terminal action."""
    path=run/'physical_samples.jsonl'
    if not path.exists():
        return {}
    previous=since=baseline=None
    longest=rise=0.
    count=0
    with path.open() as stream:
        for line in stream:
            row=json.loads(line)
            stamp=row['source_stamp']
            if previous is not None and not previous<stamp<=previous+.2:
                since=None
            previous=stamp
            height=row['object']['position'][2]
            if baseline is None:
                baseline=height
            rise=max(rise,height-baseline)
            contacts=set()
            for item in row['contacts']:
                pair={item['body0'],item['body1']}
                if item.get('object_id') == 'red_cube' or '/World/Task/Object' in pair or 'red_cube' in pair:
                    contacts.update(pair)
            if all(any('gripper_'+side+'_finger' in name for name in contacts) for side in ('left', 'right')):
                if since is None:
                    since=stamp
                longest=max(longest,stamp-since)
            else:
                since=None
            count+=1
    data=dict(source=path.name,samples=count,longest_bilateral_contact_s=longest,
              maximum_object_rise_m=rise,scope='entire_run_independent_physics')
    (run/'physical-summary.json').write_text(json.dumps(data,indent=2)+'\n')
    return data


def write_report(root,rows):
    backend = rows[0].get('backend', 'isaac')
    domain = rows[0].get('ros_domain_id', 71)
    lines=['# 双摄视觉伺服抓取实测','',f'{backend}，ROS 域 {domain}，绿色 132 mm 齿轮夹爪按零位刚性安装。手臂主动关节为转盘、肩和肘。M05 与 M08 独立重复同一工况。长度单位为 mm。每项的原帧、控制请求、停稳证据和物理采样保存在对应目录。','',
        '|用例|模式|指垫长轴朝向 °|实测结果|腕部初差 → 末差（帧数）|径向中心差 / 原始中位差|后缘差|两侧预计接触区长度|扫掠净空|所需宽度 / 实测开口|双指接触 s / 抬升 / 滑移|下探 / 闭合 / 抬升 Goal|',
        '|---|---|---|---|---|---|---|---|---|---|---|---|']
    for row in rows:
        run=Path(row['path'])
        path=run/'result.json'
        if row.get('classification') == 'infrastructure_failure':
            error = row.get('detail') or {}
            cells = [f"[{run.name}]({os.path.relpath(run,root)}/session-error.json)", 'GUI' if row['gui'] else '无头',
                     '—', f"{row['outcome']} {error.get('stage','')} {error.get('error','')}".replace('|','\\|').replace('\n',' ')]
            lines.append('|' + '|'.join(cells + ['—'] * 8) + '|')
            continue
        result=json.loads(path.read_text()) if path.is_file() else {}
        if not (run/'physical-summary.json').is_file():
            summarize_contacts(run)
        if not (run/'observations.jpg').exists():
            overlay(run,result)
        gate=result.get('gate') or result.get('details',{})
        servo=result.get('servo',[])
        physical=result.get('physical',{})
        detail=result.get('details',{})
        status=row['outcome']
        if detail.get('phase'):
            status+=' '+str(detail['phase'])+' '+str(detail.get('detail',''))
        durations=physical.get('grasp',{})
        lift=physical.get('lift',{})
        counts=row.get('accepted_goal_counts')
        counts=' / '.join(str(counts[x]) for x in ('descend','close','lift')) if counts is not None else '—'
        name=run.name
        relative=os.path.relpath(run,root)
        label=f'[{name}]({relative}/result.json)' if path.exists() else name
        if (run/'physical-summary.json').exists():
            label+=f' · [接触]({relative}/physical-summary.json)'
        if (run/'observations.jpg').exists():
            label+=f' · [图]({relative}/observations.jpg)'
        headings=[h for h in result.get('headings',[]) if h['source']=='joint_feedback']
        angle=f"{np.degrees(headings[-1]['pad_axis_rad']):.2f}" if headings else '—'
        values=[label,'GUI' if row['gui'] else '无头',angle,status,
            (millimeters(servo[0]['error_m'])+' → '+millimeters(servo[-1]['error_m'])+f' ({len(servo)})') if servo else '—',
            millimeters(gate.get('radial_error_m'))+' / '+millimeters(gate.get('raw_radial_median_error_m')),
            millimeters(gate.get('delta_rear_m')),' / '.join(map(millimeters,gate.get('contact_lengths_m',[]))) or '—',
            millimeters(gate.get('swept_clearance_lower_bound_m')),
            millimeters(gate.get('required_width_m',gate.get('required_m')))+' / '+millimeters(gate.get('observed_open_m')),
            (f"{durations['hold_s']:.3f}" if durations else '—')+' / '+millimeters(lift.get('lift_m'))+' / '+millimeters(lift.get('relative_slip_m')),counts]
        lines.append('|'+'|'.join(values)+'|')
    lines+=['','径向门限为 12 mm。物体后缘可以超出指垫。后方下探扫掠净空至少为 4 mm，双侧须各有可接触区域。','',
        '通过抓取要求双指持续接触至少 0.12 s，物体抬升至少 40 mm，滑移不超过 20 mm。表中空项表示该阶段没有取得测量值。']
    strategy_rows=[row for row in rows if (row.get('model_audit') or {}).get('strategy_columns')]
    if strategy_rows:
        lines+=['','## 分项验收','','A 栏要求取得闭合与微抬验证记录，B 栏依靠独立物理采样验证双侧接触、净抬升和滑移，C 栏记录租约、限位和控制器故障。','',
                '|工况|A 感知与控制|B 物理抬升|C 基础设施|步进 / 预紧 / 微抬 / 正式抬升|','|---|---|---|---|---|']
        for row in strategy_rows:
            c=row['model_audit']['strategy_columns']
            count=row['accepted_goal_counts']
            labels=['通过' if c[k] else '未通过' for k in ('A_planning_and_verify','B_physical_lift','C_infrastructure')]
            goals=' / '.join(str(count[k]) for k in ('stepped_close','preload','pre_lift','lift'))
            lines.append('|'+'|'.join([row['case'],*labels,goals])+'|')
    (root/'MATRIX_REPORT.md').write_text('\n'.join(lines)+'\n')

