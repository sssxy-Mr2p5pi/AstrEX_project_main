"""Append the verified study results to S3 without changing earlier report sections."""
import argparse
from collections import Counter
import fcntl
import hashlib
import json
from pathlib import Path

import numpy as np

from run_fixed_wrist_campaign import WORK, atomic_json, digest, load_campaign, sha


def read(path):
    return json.loads(path.read_text())


def fmt(value,digits=2):
    return '无可评分样本' if value is None else f'{value:.{digits}f}'


def audit_simulation_routes(root):
    """Trace every attempt, including retries, to its recorded launch domain and gateway profile."""
    domains = {'isaac': 71, 'mujoco': 74}
    endpoints = ('/jetmax_sim/arm_controller/follow_joint_trajectory', '/jetmax_sim/gripper_controller/gripper_cmd')
    result = {}
    for name in ('smoke', 'historical', 'phase1', 'closure-floor', 'office-smoke', 'office-grid'):
        queue = root/name
        if not queue.is_dir():
            continue
        manifest, checkpoint = load_campaign(queue, verify_sources=False)
        totals = Counter()
        missing = []
        for task in manifest['selection']:
            for attempt in checkpoint['tasks'][task['task_id']]['attempts']:
                if attempt['status'] != 'finished':
                    continue
                totals['attempts'] += 1
                trial = queue/attempt['relative_root']/task['case']['id']
                files = [trial/'launcher.json', trial/'freeze.json', trial/'controller.json',
                         trial.parent/'fixed_wrist/robot_profile.json']
                if not all(path.is_file() for path in files):
                    missing.append(dict(task=task['task_id'], attempt=attempt['attempt_id'],
                                        files=[p.name for p in files if not p.is_file()]))
                    continue
                launcher, pin, controller, profile = map(read, files)
                backend = task['backend']
                if (backend not in domains or launcher['backend'] != backend or pin['backend'] != backend
                        or launcher['ros_domain_id'] != domains[backend] or pin['ros_domain_id'] != domains[backend]
                        or sha(files[2]) != pin['controller_sha256']
                        or (profile['arm_action'], profile['gripper_action']) != endpoints
                        or profile['moveit_namespace'] != '/jetmax_sim' or controller['strategy']['qwen_verify_mode'] != 'off'):
                    raise ValueError(f'unexpected launch, action route or model setting in {trial}')
                totals['verified_launches'] += 1
                controller_result = trial/'result.json'
                if controller_result.is_file():
                    models = read(controller_result).get('models', {})
                    if models.get('qwen') == {'mode': 'off'} and models.get('qwen_last') is None:
                        totals['model_off_readbacks'] += 1
                    elif models.get('qwen') or models.get('qwen_last') is not None:
                        raise ValueError(f'unexpected model readback in {trial}')
                ledger = trial/'gateway/gateway.jsonl'
                if not ledger.is_file():
                    continue
                startups = []
                accepted = 0
                with ledger.open() as stream:
                    for event in map(json.loads, filter(str.strip, stream)):
                        if event['event'] == 'startup':
                            startups.append(event['robot_config_hash'])
                        if event['event'] == 'action_accepted':
                            accepted += 1
                if startups != [digest(profile)]:
                    raise ValueError(f'gateway and frozen action routes differ in {trial}')
                totals['verified_gateways'] += 1
                totals['accepted_simulation_goals'] += accepted
        result[name] = dict(**totals, missing_launch_evidence=missing)
    return dict(queues=result, simulation_domains=domains, verified_action_endpoints=list(endpoints))


def size_replay_example(root, output):
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    from matplotlib.patches import Rectangle

    # The case cited when the repair was specified, fixed before training.
    task = '00035-isaac-120-A3hi-M04-y30-g60-f0.45'
    replay = next(r for r in map(json.loads, (root/'size-replay.jsonl').read_text().splitlines())
                  if r['task'] == task)
    review = read(root/'selection-review.json')
    case = next(r for r in review['review'] if r['task'] == task)
    terminal = Path(review['source'])/case['receipt']
    if hashlib.sha256(terminal.read_bytes()).hexdigest() != case['receipt_sha256']:
        raise ValueError('reference receipt for the size comparison changed')
    record = read(Path(read(terminal)['row']['path'])/'result.json')
    path = Path(next(f['path'] for f in record['frames'] if f['sha256'] == replay['frame']))
    if hashlib.sha256(path.read_bytes()).hexdigest() != replay['frame']:
        raise ValueError('reference RGB-D packet for the size comparison changed')
    with np.load(path, allow_pickle=False) as sample:
        rgb = sample['rgb']
    figure = Figure(figsize=(9.2, 4.35), layout='constrained')
    FigureCanvasAgg(figure)
    for axis, size in zip(figure.subplots(1, 2), ('416','640'), strict=True):
        candidates = replay['sizes'][size]['candidates']
        axis.imshow(rgb)
        axis.set_axis_off()
        axis.set_title(f"imgsz {size}   |   candidates {len(candidates)}", fontsize=12)
        for c in candidates:
            x1,y1,x2,y2 = c['bbox_xyxy']
            color = '#62eed4' if c['eligible'] else '#ffbb67'
            axis.add_patch(Rectangle((x1,y1),x2-x1,y2-y1,fill=False,ec=color,
                                     lw=1.5,ls='-' if c['eligible'] else '--'))
            y = y2+2 if y1<19 else y1-1
            axis.text(x1, y, f"{c['confidence']:.3f}", color=color, fontsize=10,
                      va='top' if y1<19 else 'bottom',
                      bbox=dict(facecolor='#17252e',edgecolor='none',pad=1.4))
    figure.supxlabel('Same base RGB-D frame. Solid: supported by depth and workspace. Dashed: outside spatial support.',
                     fontsize=10)
    figure.savefig(output, dpi=160)


def repair_comparison(rows):
    labels = {
        'camera_freshness': '帧过期',
        'ambiguous_detections': '候选歧义',
        'worker_timeout_or_pipe_failure': '推理超时或管道故障',
        'no_detection': '无检出',
        'positive_with_contact_or_uncertain': '正例空夹或过窄',
    }
    groups = {}
    for row in rows:
        reason = labels.get(row['selection_reason'], '其余待排除的感知影响')
        groups.setdefault(reason, []).append(row)
    out = ['| 原因 | 复测数 | 终态同原回执 | 物理新增通过 | 物理失去通过 | 物理证据缺失 |',
           '|---|---:|---:|---:|---:|---:|']
    for label, group in sorted(groups.items(), key=lambda item: -len(item[1])):
        valid = [r for r in group if r.get('telemetry_valid')]
        same = sum(r['outcome'] == r['original_outcome'] for r in group)
        gain = sum(r['original_physical_hold_pass'] is False and r['physical_hold_pass'] is True for r in valid)
        loss = sum(r['original_physical_hold_pass'] is True and r['physical_hold_pass'] is False for r in valid)
        out.append(f'| {label} | {len(group)} | {same} | {gain} | {loss} | {len(group)-len(valid)} |')
    return out


def load_duration_row(label, rows):
    episodes = [e for r in rows if r.get('telemetry_valid') for e in r['load_episodes']]
    closed = [e for e in episodes if not e['left_censored'] and not e['right_censored']
              and e['wall_duration_upper_s'] is not None and e['wall_duration_lower_s'] is not None]
    max_lo = max((e['wall_duration_lower_s'] for e in closed), default=None)
    max_hi = max((e['wall_duration_upper_s'] for e in closed), default=None)
    return (f"| {label} | {len(episodes)} | {len(closed)} | {fmt(max_lo)} | {fmt(max_hi)} | "
            f"{sum(bool(r.get('pressure_timeout')) for r in rows)} |")


def paired_control_table(pairs):
    groups = {}
    for row in pairs:
        group = groups.setdefault((row['hz'], row['group']), {})
        if row['scene'] in group:
            raise ValueError('duplicate scene in the paired office results')
        group[row['scene']] = (row['old'], row['new'])
    from office_scenes import CONTROL
    design = [(hz, name) for hz in (120, 240) for name, _, _ in CONTROL]
    if set(groups) != set(design) or any(len(group) != 66 for group in groups.values()):
        raise ValueError('each controller and frequency must have 66 paired office scenes')
    table = ['| 物理步频 Hz | 控制组 | 两版均通过 | 旧失败、新通过 | 旧通过、新失败 | 两版均失败 | 证据不足 |',
             '|---:|---|---:|---:|---:|---:|---:|']
    for hz, name in design:
        counts = Counter(groups[hz, name].values())
        unknown = sum(n for states, n in counts.items() if None in states)
        table.append(f'| {hz} | {name} | {counts[True, True]} | {counts[False, True]} | '
                     f'{counts[True, False]} | {counts[False, False]} | {unknown} |')
    return table


def main(root):
    repair=read(root/'phase1-scores.json')
    repaired=repair['summary']
    floor_checks=read(root/'closure-floor-results.json')
    grid=read(root/'office-grid-scores.json')
    summary, cases=grid['summary'],grid['cases']
    pairs=read(root/'office-pairs.json')
    filmed=read(root/'office-replay.json')
    heads=read(root/'office-training/heads.json')
    historical=read(root/'office-retention.json')
    archive=read(root/'office-archived-83.json')
    reference=read(root/'coco80/original/metrics.json')
    general=read(root/'coco80/candidate/metrics.json')
    gauge=read(root/'office-data/gauges/readback.json')
    isolation = audit_simulation_routes(root)
    atomic_json(root/'simulation-routes.json', isolation)
    routes = Counter()
    for queue in isolation['queues'].values():
        routes.update({key: count for key, count in queue.items() if isinstance(count, int)})
    assets=read(root/'office-asset-audit.json')
    tests=read(root/'office-tests.json')
    protection=read(root/'protected-main-comparison.json')
    replay=[json.loads(line)['sizes'] for line in (root/'size-replay.jsonl').read_text().splitlines()]
    multi={s:sum(len(r[s]['candidates'])>1 for r in replay) for s in ('416','640')}
    selected={s:sum(r[s]['selected'] for r in replay) for s in multi}
    if ((repaired['completed'],summary['completed'],len(pairs))!=(383,1056,528)
            or len(reference['classes'])!=80 or len(general['classes'])!=80):
        raise ValueError('study not complete')
    size_replay_example(root, root/'size-replay-example.png')
    loader_record = root/'training-preprocessing.json'
    fault_rows = [(r, item) for r in repair['cases'] for item in r['engine_faults']
                  if item['kind'] == 'mimic_joint_error']
    old=Path(read(root/'selection-review.json')['source'])
    previous=read(old/'retention.json')
    link='../work/artifacts/sim/'+root.name+'/'
    def asset(name,label):return f'[{label}]({link}{name})'
    guard_table = []
    if fault_rows:
        affected = len({row['task'] for row, _ in fault_rows})
        guard_table = [f"{affected} 个工况共 {len(fault_rows)} 次因被动连杆偏差超过 0.030 rad 停机。",'',
                       '| 工况 | 最后一条指令 | 关节 | 偏差 rad | 引擎记录 |', '|---|---|---|---:|---|']
        for row, fault in fault_rows:
            evidence = asset(str(Path(fault['receipt']).relative_to(root)), '原始回执')
            guard_table.append(f"| {row['task']} | {fault['last_command_phase']} | {fault['joint']} | "
                               f"{fault['error_rad']:.5f} | {evidence} |")
        guard_table.append('')
    heading='## 固定腕感知修复与留出办公物体配对'
    lines=['',heading,'',
        f"审计原始 996 份回执后，383 个工况进入原引擎、原步频和原力矩的独立复测。其中 {repaired['telemetry_valid']} 项有可复核的物理时序。"
        f"视觉指令提交时的 P95 帧龄为 {fmt(repaired['frame_age_p95_ms'])} ms，超过 200 ms 的发令共 {repaired['expired_publishes']} 次。"
        f"同帧重复推理 {repaired['repeated_frame_inferences']} 次。保压看门狗释放 {repaired['watchdog_releases']} 次。"
        +asset('phase1-scores.json','逐工况修复前后回执与负载时长'),'',
        *repair_comparison(repair['cases']),'',
        *guard_table,
        f"另有 {len(floor_checks)} 个在闭合下限结束的工况用原引擎、步频和旧权重再跑一次。控制器记录了空夹或过窄判定所用的实测开度。"
        f"其中 {sum(r['outcome']=='GRASP_EMPTY_OR_TOO_NARROW' for r in floor_checks.values())} 项在复测中以该判定终止。"
        +asset('closure-floor-results.json','闭合下限复测回执'),'',
        f"{len(replay)} 张冻结基座首帧中，416 输入有 {multi['416']} 张检出多个候选，640 输入有 {multi['640']} 张检出多个候选。加入同帧桌面与深度筛选后，两种尺寸分别有 {selected['416']}、{selected['640']} 张留下唯一候选。历史办公杯三个摆位的旧权重复测均在腕部未检出时停止。"
        +asset('size-replay-example.png','同帧 416 与 640 检出框')+' · '+asset('size-replay.jsonl','逐帧尺寸对照')+' · '+asset('historical/checkpoint.json','历史杯回执'),'',
        '下表统计所有已推理帧，包含提交前已过期的帧。各列分别取 P95。采样到出队包含渲染结果交付，推理包含与模型进程往返，候选筛选包含几何校验。','',
        '| 后端 | 相机 | 帧数 | 采样到出队 ms | 推理 ms | 候选筛选 ms | 筛选完成帧龄 ms | 筛选时已过期的帧 |',
        '|---|---|---:|---:|---:|---:|---:|---:|',
        *[f"| {r['backend']} | {r['camera']} | {r['samples']} | {fmt(r['p95_ms']['capture_to_dequeue_ms'])} | "
          f"{fmt(r['p95_ms']['inference_ms'])} | {fmt(r['p95_ms']['candidate_geometry_ms'])} | "
          f"{fmt(r['p95_ms']['age_after_filter_ms'])} | {r['over_200ms_after_filter']} |"
          for r in repaired['inference_latency']],'',
        f"每类办公物体使用 4 件训练、2 件验证、3 件留出。{assets['assets']} 件扫描资产有 {assets['distinct_signatures']} 个几何指纹，集合间重复 {assets['cross_partition_matches']} 个。基座使用 Gemini 305 出厂内参和畸变，腕部使用 320×240、名义水平视场 80°。两机安装位姿与腕部镜头是仿真估计。"
        f"两组控制使用同一条像素间距与开度的换算曲线，由 {len(gauge['rows'])} 档 Isaac 空爪图像量得。"
        +asset('office-asset-audit.json','几何分组核对')+' · '+asset('office-assets/metric-assets.json','资产尺寸与来源')+' · '+asset('office-data/gauges/readback.json','腕部量规'),'',
        "尺寸标签按固定腕在各摆位的夹持方向核对。接近时最大开口为 110 mm，两侧各留 8 mm，可夹范围对应物体中段投影宽度至多 94 mm。"
        +asset('office-data/heldout-widths.json','54 个单目标场景的实尺度投影宽度'),'',
        f"任务头使用 5 类，原通用头保留 80 类。训练后逐项比对第 0–21 层的 {heads['verified_state_tensors']} 项状态，其中包括 {heads['verified_bn_buffers']} 个 BN 缓冲区。"
        f"历史 20 帧的 83 个原始预测中，旧混合头匹配 {sum(v['matched'] for v in previous['retention'].values())} 个。按类别、帧号与原始置信度逐条复现 {archive['reproduced']} 个，其中 {archive['preserved']} 个与导出通用头的掩膜 IoU 达到 0.5。此次同设备复跑共检出 {archive['regenerated']} 个，通用头匹配 {sum(v['matched'] for v in historical['retention'].values())} 个。"
        f"COCO val2017 共 5,000 张图，置信度门限 {general['preprocessing']['conf']}，原通用头与导出通用头的掩膜 AP 分别为 {fmt(reference['score'][0],4)} 与 {fmt(general['score'][0],4)}。"
        +asset('office-training/heads.json','权重与哈希')+' · '+asset('office-archived-83.json','历史 83 项逐条核对')+' · '+asset('coco80/original/metrics.json','原版逐类指标')+' · '+asset('coco80/candidate/metrics.json','导出版逐类指标'),'',
        '通用头的复测衡量原 COCO 能力在导出后的留存。任务头同时更换了训练数据和可更新层，办公室配对衡量这两项改动的共同效果。','',
        '### 冻结图像中的身份与掩膜','',
        f"每组使用同一批 66 个场景，每场景两张图。回放与办公室控制使用同一推理设备 `{filmed['device']}`。两组输入尺寸均为 {filmed['preprocessing']['imgsz']}，置信度阈值 {filmed['preprocessing']['conf']}。CPU 推理使用 {filmed['cpu_threads']} 个线程。"
        '实例按可见掩膜计数，IoU 由一对一匹配计算，漏检计零。身份命中要求所选掩膜过半像素落在指定物体上，且重叠至少 12 像素。身份分母仅包含有可见目标的单物体帧。','',
        '| 权重 | 相机 | 类别 | IoU 中位数 | 身份命中 / 可见单目标 | 漏检 / 可见实例 | 背景误检 | 基座中心误差 P95 mm（样本数） |',
        '|---|---|---|---:|---:|---:|---:|---:|']
    for r in filmed['metrics']:
        geometry = f"{fmt(r['center_p95_mm'])}（{r['center_samples']}）" if r['camera']=='base' else '—'
        lines.append(f"| {r['policy']} | {r['camera']} | {r['category']} | {fmt(r['median_mask_iou'],3)} | {r['correct_selected']}/{r['visible_single_frames']} | {r['misses']}/{r['visible_instances']} | {r['background_fp']} | {geometry} |")
    if loader_record.is_file():
        comparison = read(loader_record)
        stock = comparison['default_val']['base']['loader_chw'][1:]
        measured = comparison['task_val']['base']['loader_chw'][1:]
        if not all(v['equal_pixels'] for key in ('task_val','task_validator') for v in comparison[key].values()):
            raise ValueError('validation-to-inference pixel comparison failed')
        lines += ['', f"同帧核对发现，Ultralytics 默认验证张量为 {stock[0]}×{stock[1]}（高×宽）。"
                  f"调整 letterbox 后，训练和验证均为 {measured[0]}×{measured[1]}。"
                  "两张不同原始分辨率的相机图像在验证与推理入口逐像素一致。"
                  + asset('training-preprocessing.json','张量尺寸和像素核对')]
    lines+=['','对照图取每类第一件可夹留出物体的第一个摆位，展示同一帧上的评分轮廓与两套预测。青色为评分目标或所选掩膜，橙色为未选候选。'+asset('office-replay-examples.png','双摄原图与轮廓对照')+' · '+asset('office-replay.json','全部 264 次预测、掩膜和几何误差'),'',
        '### 独立闭环中的下探和抬升','',
        '下探按 ROS 已接受 Goal 计，目标身份取自发令所引用的那帧掩膜。两组在微抬前后各采三对双摄图，每处理完一对再请求下一对。物理通过要求双侧接触、物体与 TCP 均抬升至少 40 mm、相对滑移不超过 20 mm，连续保持至少 0.40 s。','',
        '| 权重 | 可夹物理通过 / 实测 | 正确下探 | 错目标下探 | 过宽下探 | 正确尺寸拒抓 | 确认视觉误拒 / 视觉拒绝 | 禁止场景下探 | 过期发令 | 保压超时 | 帧龄 P95 ms | 基座中心误差中位数 mm |',
        '|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
    for policy in ('old','new'):
        sample=[r for r in cases if r['policy']==policy and 'decision' in r]
        positives=[r for r in sample if r['role']=='within_width' and r['telemetry_valid']]
        d=Counter(r['decision'] for r in sample)
        errors=[r['center_error_mm'] for r in sample if r['kind']=='single' and r['center_error_mm'] is not None]
        ages=[v for r in sample for v in r['frame_ages_ms']]
        lines.append(f"| {policy} | {sum(r['physical_hold_pass'] is True for r in positives)}/{len(positives)} | {d['correct_descent']} | {d['wrong_target_descent']} | {d['oversize_descent']} | {d['correct_width_rejection']} | {sum(r['confirmed_visual_false_rejection'] for r in sample)}/{d['visual_rejection']} | {sum(r['descent_goals'] for r in sample if r['kind']!='single')} | {sum(r['expired_publishes'] for r in sample)} | {sum(r['pressure_timeout'] for r in sample)} | {fmt(np.percentile(ages,95) if ages else None)} | {fmt(np.median(errors) if errors else None)} |")
    lines += ['', '下表将有回执可证的拒抓按原因计数。过宽场景须选中指定物体并触发宽度门禁。同类歧义须从图像检出两个符合几何约束的实例。','',
              '| 权重 | 正确尺寸拒抓 | 正确无目标拒抓 | 正确同类歧义拒抓 | 同类场景未下探但未证实歧义 |',
              '|---|---:|---:|---:|---:|']
    for policy in ('old','new'):
        decisions = Counter(r.get('decision') for r in cases if r['policy']==policy)
        lines.append(f"| {policy} | {decisions['correct_width_rejection']} | {decisions['correct_absence_rejection']} | "
                     f"{decisions['correct_ambiguity_rejection']} | {decisions['ambiguity_withheld_unresolved']} |")
    timing = {(t['policy'], t['category'], t['camera']):t for t in summary['timing']}
    lines += ['', '按下发指令关联的观测计帧龄，每格给出毫秒 P95 和观测数。没有下发指令的组合显示为空。','',
              '| 权重 | 类别 | 基座 P95 ms（观测数） | 腕部 P95 ms（观测数） |', '|---|---|---:|---:|']
    for policy in ('old','new'):
        for category in ('cup','bottle','carton'):
            cells = []
            for camera in ('base','wrist'):
                entry = timing.get((policy,category,camera))
                cells.append(f"{fmt(entry['p95_ms'])}（{entry['count']}）" if entry else '—')
            lines.append(f"| {policy} | {category} | {cells[0]} | {cells[1]} |")
    lines += ['', '下表按物理采样统计连续负载段。完整段的最长时长以墙钟下界和上界表示。采样未覆盖起点、终点或无法换算墙钟的段只计入总数。','',
              '| 阶段 | 负载段总数 | 可定界的完整段 | 最长下界 s | 最长上界 s | 保压超时工况 |',
              '|---|---:|---:|---:|---:|---:|',
              load_duration_row('第一阶段旧权重', repair['cases']),
              *[load_duration_row(name, [r for r in cases if r['policy'] == policy])
                for policy, name in [('old','办公室旧权重'), ('new','办公室新权重')]]]
    gain=sum(p['old'] is False and p['new'] is True for p in pairs)
    loss=sum(p['old'] is True and p['new'] is False for p in pairs)
    uncertain=sum(p['old'] is None or p['new'] is None for p in pairs)
    safety = summary['descent_safety']
    startup = [p['first_sample_delta_mm'] for p in pairs if p.get('first_sample_delta_mm') is not None]
    if startup:
        obj = np.percentile([p['object'] for p in startup],95)
        tcp = np.percentile([p['tcp'] for p in startup],95)
        lines += ['', f"{len(startup)} 对工况均取得首次物理采样。两次独立运行的起始位置差 P95 为物体 "
                  f"{fmt(obj,3)} mm、TCP {fmt(tcp,3)} mm。每对的场景、控制参数和接触材质读回均按哈希核对。"]
    lines+=['', f"可核对指令的 {safety['observed']}/{safety['planned']} 项中，无目标场景下探 {safety['absent']} 次，同类歧义场景下探 {safety['ambiguous']} 次，过期帧下探 {safety['expired']} 次。这三项的验收要求均为零。",'',f"528 对工况中，新版新增通过 {gain} 对，失去通过 {loss} 对，{uncertain} 对至少一侧运行证据不足。"
        '可夹正例同时要求选对目标并通过物理保持，负例按尺寸、无目标或明确歧义各自评分。'
        +asset('office-pairs.json','同工况双侧回执')+' · '+asset('office-grid-scores.json','逐帧、指令、负载时长及物理判据'),'',
        *paired_control_table(pairs),'',
        f"连同冒烟测试与重试，{routes['attempts']} 次尝试中有 {routes['verified_launches']} 次可用冻结配置核对仿真域、动作端点和 Qwen 关闭设置，"
        f"{routes['model_off_readbacks']} 次另有控制器模型状态回读。{routes['verified_gateways']} 份网关日志与启动时加载的配置哈希一致，"
        f"其中 {routes['accepted_simulation_goals']} 个已接收 Goal 均归于仿真机械臂或夹爪。"
        +asset('simulation-routes.json','逐队列的启动、网关和模型核对'),'',
        "杯、瓶、纸盒均为实尺度扫描件，刚体接触使用凸包近似，质量统一设为 60 g。视觉和接触结果适用于本次桌面、姿态与仿真模型。",'',
        f"办公室版本的默认测试结果为 `{tests['summary']}`。主仓保护检查覆盖 {protection['checked_files']} 个历史条目，两次快照之间有 {len(protection['changed_during_study'])} 个条目发生变化。"+asset('office-tests.log','默认回归日志')+' · '+asset('protected-main-comparison.json','主仓指纹对照'),'']
    report=WORK.parent/'reports/S3_REPORT.md'
    with report.open('a+') as file:
        fcntl.flock(file,fcntl.LOCK_EX)
        file.seek(0)
        if heading in file.read():return
        file.write('\n'.join(lines)+'\n')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    main(parser.parse_args().root.resolve())
