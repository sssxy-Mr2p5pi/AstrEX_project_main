#!/usr/bin/env python3
"""Pinned sequential campaigns. Planning/status never start an engine; run does.

Each attempt keeps its own matrix freeze, generated profile, engine session and
terminal receipt. A checkpoint is only an index into these preserved receipts.
Resume refuses source drift, duplicate sessions, and live orphan processes.
"""
from __future__ import annotations

import argparse
from collections import Counter
from contextlib import contextmanager
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import sys
import tempfile
import time
import uuid

WORK = Path(__file__).resolve().parents[1]
SCHEMA = 'jetmax.fixed_wrist_campaign.v1'
BACKENDS = ('isaac', 'mujoco', 'gazebo')
PRESETS = {
    'core': ['M01', 'M02', 'M03', 'M04', 'M09', 'S-SLIP-1', 'S-EMPTY-1'],
    'cross': ['M01', 'M02', 'M04', 'M09', 'S-SLIP-1'],
    'full': None,
}
ENV_KEYS = ('JETMAX_MUJOCO_PYTHON', 'JETMAX_YOLO_WEIGHTS', 'JETMAX_YOLO_PYTHON',
            'JETMAX_YOLO_RUNTIME_PATH', 'JETMAX_QWEN_KEY_FILE')


class CampaignError(RuntimeError):
    pass


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


def sha(path):
    with Path(path).open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def read(path):
    return json.loads(Path(path).read_text())


def atomic_json(path, value):
    """Rename only after the complete record and its containing directory sync."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile('w', dir=path.parent, prefix='.' + path.name, delete=False) as stream:
        temporary = Path(stream.name)
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write('\n'); stream.flush(); os.fsync(stream.fileno())
    os.replace(temporary, path)
    fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try: os.fsync(fd)
    finally: os.close(fd)


def source_files(work=WORK):
    files = []
    for directory in ('scripts', 'python/jetmax_core', 'ros2_ws/src/jetmax_sim_bridge', 'config', 'models/jetmax_composite'):
        for path in (work / directory).rglob('*'):
            if (path.is_file() and '__pycache__' not in path.parts and '.egg-info' not in str(path)
                    and path.suffix not in ('.pyc', '.pyo') and not path.name.startswith('.')):
                files.append(path.resolve())
    if (work / 'edge_sim/gazebo_passive.py').is_file():
        files.extend([work / 'edge_sim/gazebo_passive.py', work / 'edge_sim/jetmax-bullet-3.24.patch',
                      work / 'edge_sim/build_passive_bullet.py'])
    return sorted(set(files))


def snapshot_sources(work=WORK, extra=()):
    return {str(path): sha(path) for path in sorted(set(source_files(work) + list(map(Path, extra))))}


def make_selection(matrix, backends, rates, cases=None):
    if len(set(backends)) != len(backends) or not set(backends) <= set(BACKENDS):
        raise CampaignError('INVALID_BACKEND_SELECTION')
    if len(set(rates)) != len(rates) or not set(rates) <= {120, 240}:
        raise CampaignError('INVALID_PHYSICS_RATE_SELECTION')
    ids = [c['id'] for c in matrix['cases']]
    if len(set(ids)) != len(ids): raise CampaignError('DUPLICATE_CASE_ID')
    if cases and (len(set(cases)) != len(cases) or not set(cases) <= set(ids)):
        raise CampaignError('UNKNOWN_OR_DUPLICATE_CASE')
    selected = [c for c in matrix['cases'] if cases is None or c['id'] in cases]
    rows = []
    for backend in backends:
        for hz in rates:
            for case in selected:
                if not isinstance(case['id'],str) or not case['id'] or not case['id'][0].isalnum() or any(c not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-._' for c in case['id']):
                    raise CampaignError('UNSAFE_CASE_ID')
                row = dict(index=len(rows), backend=backend, physics_hz=hz, case=case, gui=False)
                row['task_id'] = f"{len(rows):05d}-{backend}-{hz}-{case['id']}"
                rows.append(row)
    if not rows: raise CampaignError('EMPTY_SELECTION')
    return rows


def create_campaign(root, matrix, selection, sources, *, max_infra_retries=1, work=WORK, inventory=True):
    root = Path(root).resolve()
    if root.exists(): raise CampaignError('CAMPAIGN_ALREADY_EXISTS')
    if not 0 <= max_infra_retries <= 3: raise CampaignError('INFRA_RETRY_LIMIT_MUST_BE_0_TO_3')
    root.parent.mkdir(parents=True, exist_ok=True)
    staging = Path(tempfile.mkdtemp(prefix='.campaign-create-', dir=root.parent))
    manifest = dict(schema=SCHEMA, campaign_id=uuid.uuid4().hex,
        created_utc=datetime.now(timezone.utc).isoformat(), work=str(Path(work).resolve()),
        matrix=matrix, selection=selection, sources=sources, inventory=inventory,
        environment={k: os.environ.get(k) for k in ENV_KEYS}, max_infra_retries=max_infra_retries,
        retry_policy='transient infrastructure only; never physics, perception, safety, or integrity failures')
    if inventory:
        # Compiled backend libraries and model weights are pinned individually.
        # The watched source directories must still detect added or removed files.
        manifest['additional_inputs'] = sorted(set(sources) - set(map(str, source_files(work))))
    manifest_hash = digest(manifest)
    checkpoint = dict(schema=SCHEMA, manifest_sha256=manifest_hash, sessions=[],
        tasks={t['task_id']: dict(status='pending', attempts=[]) for t in selection})
    try:
        atomic_json(staging / 'manifest.json', manifest)
        atomic_json(staging / 'manifest-hash.json', dict(sha256=manifest_hash))
        atomic_json(staging / 'checkpoint.json', checkpoint)
        os.rename(staging, root)
    except BaseException:
        shutil.rmtree(staging, ignore_errors=True)
        raise
    return manifest


@contextmanager
def campaign_lock(root, work=None):
    # Different campaign directories must not dispatch different engines at once.
    global_path=(Path(work)/'artifacts/sim/.fixed-wrist-campaign.lock') if work else Path(root).parent/'.fixed-wrist-campaign.lock'
    global_path.parent.mkdir(parents=True,exist_ok=True)
    with global_path.open('a') as global_lock, (Path(root) / 'campaign.lock').open('a') as lock:
        try: fcntl.flock(global_lock,fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc: raise CampaignError('ANOTHER_CAMPAIGN_IS_RUNNING') from exc
        try: fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc: raise CampaignError('CAMPAIGN_ALREADY_RUNNING') from exc
        yield


def load_campaign(root, verify_sources=True):
    root = Path(root)
    manifest, checkpoint = read(root / 'manifest.json'), read(root / 'checkpoint.json')
    expected = read(root / 'manifest-hash.json')['sha256']
    if manifest.get('schema') != SCHEMA or digest(manifest) != expected or checkpoint.get('manifest_sha256') != expected:
        raise CampaignError('MANIFEST_OR_CHECKPOINT_IDENTITY_MISMATCH')
    if set(checkpoint['tasks']) != {t['task_id'] for t in manifest['selection']}:
        raise CampaignError('CHECKPOINT_SELECTION_MISMATCH')
    for task_id, state in checkpoint['tasks'].items():
        for attempt in state['attempts']:
            if attempt['status']=='finished':
                receipt_path=root / attempt['relative_root'] / 'terminal.json'
                if not receipt_path.is_file() or sha(receipt_path)!=attempt['receipt_sha256']:
                    raise CampaignError('TERMINAL_RECEIPT_CHANGED:' + task_id)
    if verify_sources:
        verify_source_pin(manifest)
    return manifest, checkpoint


def verify_source_pin(manifest):
    sources = manifest['sources']
    changed = [p for p, h in sources.items() if not Path(p).is_file() or sha(p) != h]
    if manifest['inventory']:
        current = set(map(str, source_files(Path(manifest['work']))))
        if 'additional_inputs' in manifest:
            watched = set(sources).difference(manifest['additional_inputs'])
        else:
            watched = {p for p in sources if Path(p).is_relative_to(manifest['work'])}
        changed.extend(sorted(current.symmetric_difference(watched)))
    if changed: raise CampaignError('SOURCE_PIN_CHANGED:' + ','.join(changed[:8]))
    if any(os.environ.get(k) != value for k, value in manifest['environment'].items()):
        raise CampaignError('RUNTIME_ENVIRONMENT_CHANGED')


def process_identity(pid):
    """Linux start ticks plus boot identity prevent PID reuse from claiming ownership."""
    try:
        raw = Path(f'/proc/{pid}/stat').read_text()
        fields = raw[raw.rfind(')') + 2:].split()
        return dict(pid=int(pid), start_ticks=int(fields[19]), state=fields[0],
                    boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip())
    except (OSError, ValueError, IndexError):
        return None


def process_is_alive(record):
    current = process_identity(record['pid'])
    return (current is not None and current['state'] != 'Z'
            and all(current[k] == record[k] for k in ('pid', 'start_ticks', 'boot_id')))


def check_no_orphans(attempt_root):
    for launch in sorted(Path(attempt_root).glob('processes/*.launch.json')):
        data = read(launch)
        receipt = launch.with_name(launch.name.replace('.launch.json', '.pid.json'))
        if not receipt.exists():
            if data.get('dispatch_error') or data.get('reaped'):
                continue
            raise CampaignError('UNCONFIRMED_OWNED_PROCESS:' + str(launch))
        if process_is_alive(read(receipt)):
            raise CampaignError('OWNED_PROCESS_STILL_RUNNING:' + str(receipt))


def owned_exec(receipt, argv):
    """Child writes durable ownership before replacing itself with the engine/ROS."""
    record = process_identity(os.getpid())
    record.update(argv=argv, process_group=os.getpgrp())
    atomic_json(receipt, record)
    os.execvpe(argv[0], argv, os.environ)


def outcome_fields(row):
    columns = row.get('model_audit', {}).get('strategy_columns', {})
    text = json.dumps([row.get('outcome'), row.get('controller_outcome'), row.get('detail'), columns.get('infra_reasons')])
    safety = any(code in text for code in ('GRIPPER_HOLD_TIMEOUT', 'LOCAL_JOINT_LIMIT', 'JOINT_LIMIT', 'ARM_TRACKING_ERROR'))
    detail = row.get('detail') or {}
    stage = detail.get('stage') if isinstance(detail, dict) else None
    infra = row.get('classification') == 'infrastructure_failure' or columns.get('C_infrastructure') is False
    transient_codes = ('LEASE_EXPIRED', 'RAW_STATE_STALE', 'ACTION_ACK_TIMEOUT', 'ACTION_FEEDBACK_STALE',
                       'SIM_LONG_FRAME', 'SIM_CLOCK_FROZEN', 'COMMAND_STREAM_STALE')
    integrity = stage in ('evidence_audit', 'engine_readback', 'source_integrity') or row.get('classification') == 'integrity_failure'
    occupied = 'domain is occupied' in text.lower()
    retryable = (not safety and not integrity and not occupied and infra and
        (stage in ('engine_start', 'ros_start', 'controller', 'interrupted') or any(c in text for c in transient_codes)))
    kind = ('safety' if safety else 'integrity' if integrity else 'infrastructure' if infra
            else 'none' if row.get('passed') else 'physics' if row.get('controller_outcome') == 'GRASP_PASS' else 'gate')
    return dict(gate=dict(planning_and_verify=columns.get('A_planning_and_verify'),
                         controller_outcome=row.get('controller_outcome')),
        physical=dict(lift_pass=columns.get('B_physical_lift'), evidence=row.get('physical')),
        fault=dict(kind=kind, retryable=retryable, infrastructure_healthy=columns.get('C_infrastructure'),
                   reasons=columns.get('infra_reasons', []), stage=stage),
        expected_outcome=row.get('expected'), expected_matched=bool(row.get('passed')))


def finalize_attempt(root, manifest, checkpoint, task, attempt, row, *, recovered=False):
    attempt_root = Path(root) / attempt['relative_root']
    fields = outcome_fields(row)
    fault = fields['fault']
    guard_file = attempt_root/task['case']['id']/'physics_failure.json'
    if (task['backend'] == 'isaac' and fault['kind'] == 'infrastructure' and
            fault['stage'] in ('controller', 'interrupted') and guard_file.is_file()):
        guard = read(guard_file)
        if 'Mimic relation not maintained:' in guard.get('error', ''):
            # Isaac can exit normally after the physics guard pauses the world.
            # Keep the adapter error along with the engine's causal evidence.
            row = dict(row, classification='physics_constraint', outcome='PHYSICS_CONSTRAINT_INTERRUPTED', passed=False,
                       adapter_outcome=row.get('outcome'), physics_guard=dict(file=str(guard_file), sha256=sha(guard_file),
                       sim_time=guard['time'], error=guard['error']))
            fault.update(kind='physics', stage='linkage_constraint', retryable=False)
            fields['expected_matched'] = False
    receipt = dict(schema=SCHEMA, manifest_sha256=checkpoint['manifest_sha256'],
        task_id=task['task_id'], attempt_id=attempt['attempt_id'], recovered=recovered,
        finished_utc=datetime.now(timezone.utc).isoformat(), row=row, **fields)
    atomic_json(attempt_root / 'terminal.json', receipt)
    apply_receipt(root, manifest, checkpoint, task, attempt, receipt)


def apply_receipt(root, manifest, checkpoint, task, attempt, receipt):
    if (receipt['manifest_sha256'] != checkpoint['manifest_sha256'] or
            receipt['task_id'] != task['task_id'] or receipt['attempt_id'] != attempt['attempt_id']):
        raise CampaignError('ATTEMPT_RECEIPT_IDENTITY_MISMATCH')
    session = receipt['row'].get('engine_session')
    if session:
        previous = [a.get('engine_session') for state in checkpoint['tasks'].values() for a in state['attempts']
                    if a['attempt_id'] != attempt['attempt_id']]
        if session in previous: raise CampaignError('DUPLICATE_ENGINE_SESSION')
        if session not in checkpoint['sessions']: checkpoint['sessions'].append(session)
    state = checkpoint['tasks'][task['task_id']]
    attempt.update(status='finished', receipt_sha256=sha(Path(root) / attempt['relative_root'] / 'terminal.json'),
                   engine_session=session, outcome=receipt['row'].get('outcome'), fault=receipt['fault'])
    can_retry = receipt['fault']['retryable'] and len(state['attempts']) <= manifest['max_infra_retries']
    state['status'] = 'pending' if can_retry else 'exhausted' if receipt['fault']['kind'] == 'infrastructure' else 'complete'
    state['final_attempt'] = attempt['attempt_id']
    atomic_json(Path(root) / 'checkpoint.json', checkpoint)


def recovered_result(task, attempt_root):
    """Audit an already produced result instead of repeating its physical experiment."""
    import run_visual_grasp_matrix as runner
    run = Path(attempt_root) / task['case']['id']
    result = read(run / 'result.json')
    engine = runner.inspect_engine(run, task['backend'])
    audit, counts, passed = runner.assess(run, task['case'], engine, False, result)
    category = 'physical_pass' if passed and task['case']['expected'] == 'GRASP_PASS' else 'expected_rejection' if passed else 'unexpected_result'
    return dict(case=task['case']['id'], backend=task['backend'], physics_hz=task['physics_hz'],
        expected=task['case']['expected'], engine_session=engine['session'], model_audit=audit,
        accepted_goal_counts=counts, passed=passed, classification=category, outcome=result['outcome'],
        controller_outcome=result['outcome'], physical=result.get('physical'), detail=result.get('details'), path=str(run))


def recover_running(root, manifest, checkpoint, recover_result=recovered_result):
    for task in manifest['selection']:
        state = checkpoint['tasks'][task['task_id']]
        if state['status'] != 'running': continue
        attempt = state['attempts'][-1]
        attempt_root = Path(root) / attempt['relative_root']
        check_no_orphans(attempt_root)
        if (attempt_root / 'terminal.json').exists():
            apply_receipt(root, manifest, checkpoint, task, attempt, read(attempt_root / 'terminal.json'))
            continue
        run = attempt_root / task['case']['id']
        if (run / 'result.json').exists():
            try: row = recover_result(task, attempt_root)
            except Exception as exc:
                row = dict(outcome='RECOVERY_EVIDENCE_INVALID', classification='integrity_failure', passed=False,
                           detail=dict(stage='evidence_audit', error=type(exc).__name__ + ':' + str(exc)))
        else:
            session = None
            if (run / 'engine_readback.json').exists():
                data = read(run / 'engine_readback.json')
                session = data.get('engine_session') or data.get('isaac_session')
            row = dict(outcome='CAMPAIGN_INTERRUPTED', classification='infrastructure_failure', passed=False,
                engine_session=session, detail=dict(stage='interrupted', error='No terminal result before interruption'))
        finalize_attempt(root, manifest, checkpoint, task, attempt, row, recovered=True)


class RunnerAdapter:
    def __init__(self, root, manifest):
        self.root, self.manifest = Path(root), manifest

    def overlay(self, backend):
        import run_visual_grasp_matrix as runner
        receipt_file = self.root / 'builds' / (backend + '.json')
        if receipt_file.exists():
            receipt = read(receipt_file)
            if receipt['manifest_sha256'] != digest(self.manifest): raise CampaignError('BUILD_IDENTITY_MISMATCH')
            if any(not Path(p).is_file() or sha(p) != h for p, h in receipt['files'].items()):
                raise CampaignError('BUILD_FILES_CHANGED')
            return Path(receipt['overlay'])
        build_root = self.root / 'builds' / (backend + '-' + uuid.uuid4().hex)
        build_root.mkdir(parents=True)
        overlay = runner.build(build_root, backend)
        files = {str(p): sha(p) for p in overlay.rglob('*') if p.is_file() and '__pycache__' not in p.parts}
        atomic_json(receipt_file, dict(manifest_sha256=digest(self.manifest), overlay=str(overlay), files=files))
        return overlay

    def __call__(self, task, attempt_root, sessions):
        import run_visual_grasp_matrix as runner
        from fixed_wrist_model import freeze
        matrix = {**self.manifest['matrix'], 'physics': {**self.manifest['matrix']['physics'], 'step_hz': task['physics_hz']}}
        atomic_json(attempt_root / 'matrix-freeze.json', matrix)
        atomic_json(attempt_root / 'selection.json', dict(backend=task['backend'], physics_hz=task['physics_hz'],
            ros_domain_id=runner.DOMAINS[task['backend']], planned=[dict(case=task['case']['id'], gui=False)]))
        folder = freeze(WORK, attempt_root)
        baseline = {**self.manifest['sources'], **{str(p): sha(p) for p in folder.iterdir()}}
        atomic_json(attempt_root / 'baseline.json', baseline)
        overlay = self.overlay(task['backend'])
        verify_source_pin(self.manifest)
        original = runner.spawn
        processes = []
        def tracked_spawn(argv, run, logfile, env):
            token = uuid.uuid4().hex
            launch = attempt_root / 'processes' / (token + '.launch.json')
            pid_file = launch.with_name(token + '.pid.json')
            metadata = dict(argv=list(map(str, argv)), log=str(run / logfile), token=token)
            atomic_json(launch, metadata)
            command = [sys.executable, '-B', str(Path(__file__).resolve()), '_exec', str(pid_file), '--', *map(str, argv)]
            try: process = original(command, run, logfile, env)
            except BaseException:
                atomic_json(launch, {**metadata, 'dispatch_error': True})
                raise
            processes.append((process, launch, metadata))
            return process
        runner.spawn = tracked_spawn
        try:
            row = runner.run_case(attempt_root, task['case'], matrix, overlay, False, task['backend'], sessions)
            atomic_json(attempt_root / 'matrix_results.json', [row])
            return row
        finally:
            runner.spawn = original
            for process, launch, metadata in processes:
                if process.poll() is not None:
                    atomic_json(launch, {**metadata, 'reaped': True, 'returncode': process.returncode})


def summary(manifest, checkpoint):
    counts = Counter(state['status'] for state in checkpoint['tasks'].values())
    return dict(campaign_id=manifest['campaign_id'], planned=len(manifest['selection']),
        task_status=dict(counts), attempts=sum(len(s['attempts']) for s in checkpoint['tasks'].values()),
        distinct_engine_sessions=len(checkpoint['sessions']),
        complete=not any(counts[s] for s in ('pending', 'running')), checkpoint='checkpoint.json')


def run_campaign(root, *, executor=None, max_cases=None, max_wall_seconds=None, recover_result=recovered_result):
    # Engines and ROS launch from the checkout root, not the caller's directory.
    root = Path(root).resolve(strict=True)
    initial,_=load_campaign(root)
    with campaign_lock(root,initial['work']):
        manifest, checkpoint = load_campaign(root)
        recover_running(root, manifest, checkpoint, recover_result)
        executor = executor or RunnerAdapter(root, manifest)
        executed = 0; started = time.monotonic()
        for task in manifest['selection']:
            state = checkpoint['tasks'][task['task_id']]
            while state['status'] == 'pending':
                if ((max_cases is not None and executed >= max_cases) or
                    (max_wall_seconds is not None and time.monotonic() - started >= max_wall_seconds)):
                    return summary(manifest, checkpoint)
                verify_source_pin(manifest)
                attempt_id = uuid.uuid4().hex
                attempt_root = root / 'attempts' / task['task_id'] / attempt_id
                attempt_root.mkdir(parents=True)
                attempt = dict(attempt_id=attempt_id, relative_root=str(attempt_root.relative_to(root)),
                    status='running', started_utc=datetime.now(timezone.utc).isoformat())
                state['attempts'].append(attempt); state['status'] = 'running'
                atomic_json(root / 'checkpoint.json', checkpoint)
                print(json.dumps(dict(event='case_start', task=task['task_id'], attempt_id=attempt_id)), flush=True)
                try:
                    row = executor(task, attempt_root, set(checkpoint['sessions']))
                    atomic_json(attempt_root / 'adapter-row.json', row)
                    check_no_orphans(attempt_root)
                    try: verify_source_pin(manifest)
                    except CampaignError as exc:
                        row={**row, 'outcome':'SOURCE_PIN_CHANGED_DURING_ATTEMPT',
                            'classification':'integrity_failure', 'passed':False,
                            'detail':dict(stage='source_integrity',error=str(exc))}
                except KeyboardInterrupt:
                    # Runner's finally blocks stop its own children. Leave a running
                    # checkpoint so resume can audit any already completed result.
                    raise
                except CampaignError:
                    raise
                except Exception as exc:
                    row = dict(outcome='CAMPAIGN_ADAPTER_FAILURE', classification='infrastructure_failure', passed=False,
                        detail=dict(stage='campaign_adapter', error=type(exc).__name__ + ':' + str(exc)))
                finalize_attempt(root, manifest, checkpoint, task, attempt, row)
                executed += 1
                print(json.dumps(dict(event='case_terminal', task=task['task_id'], attempt_id=attempt_id,
                    outcome=row.get('outcome'), state=state['status'], fault=attempt['fault'])), flush=True)
                if state['status'] == 'exhausted' or attempt['fault']['kind'] == 'integrity':
                    return summary(manifest, checkpoint)
        return summary(manifest, checkpoint)


def main():
    if len(sys.argv) > 1 and sys.argv[1] == '_exec':
        owned_exec(Path(sys.argv[2]), sys.argv[4:]); return
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    plan = sub.add_parser('plan', help='Pin source and selection; no engines or builds')
    plan.add_argument('root', type=Path)
    plan.add_argument('--matrix', type=Path, default=WORK / 'config/fixed_wrist_strategy.json')
    plan.add_argument('--preset', choices=PRESETS, default='core')
    plan.add_argument('--backends', nargs='+', choices=BACKENDS)
    plan.add_argument('--physics-hz', nargs='+', type=int, choices=(120, 240), default=[120])
    plan.add_argument('--cases', nargs='+')
    plan.add_argument('--max-infra-retries', type=int, choices=range(4), default=1)
    run = sub.add_parser('run', help='Run or resume the pinned sequential selection')
    run.add_argument('root', type=Path)
    run.add_argument('--max-cases', type=int, help='Attempt budget for this invocation, including retries')
    run.add_argument('--max-wall-seconds', type=float, help='Stop between attempts after this budget')
    status = sub.add_parser('status', help='Read checkpoint without starting an engine')
    status.add_argument('root', type=Path)
    args = parser.parse_args()
    if not args.root.resolve().is_relative_to(WORK / 'artifacts/sim'):
        parser.error('Campaign output must stay in this worktree under artifacts/sim')
    try:
        if args.command == 'plan':
            from grasp_strategy_matrix import load_matrix
            matrix = load_matrix(args.matrix, args.preset == 'full')
            backends = args.backends or (list(BACKENDS) if args.preset == 'cross' else ['isaac'])
            selection = make_selection(matrix, backends, args.physics_hz, args.cases or PRESETS[args.preset])
            inputs=[args.matrix.resolve()]
            if 'gazebo' in backends and matrix['physics'].get('gazebo_dynamics') == 'source_mjcf_pads':
                solver = WORK/'generated/grasp_bullet'
                inputs.extend([solver/'build.json', solver/'libBulletDynamics.so.3.24'])
            # Pin learned weights as inputs; never hash or persist credentials.
            weights=Path(os.environ.get('JETMAX_YOLO_WEIGHTS',
                '/home/sssxy/Projects/AstrEX_project_main/artifacts/sim/20261130-cube-perception/training/fit/weights/best.pt'))
            if weights.is_file(): inputs.append(weights.resolve())
            create_campaign(args.root, matrix, selection, snapshot_sources(extra=inputs),
                            max_infra_retries=args.max_infra_retries)
            manifest, checkpoint = load_campaign(args.root)
            result = summary(manifest, checkpoint)
        elif args.command == 'status':
            manifest, checkpoint = load_campaign(args.root, verify_sources=False)
            result = summary(manifest, checkpoint)
        else:
            if args.max_cases is not None and args.max_cases <= 0: parser.error('--max-cases must be positive')
            if args.max_wall_seconds is not None and args.max_wall_seconds <= 0: parser.error('--max-wall-seconds must be positive')
            signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
            result = run_campaign(args.root, max_cases=args.max_cases, max_wall_seconds=args.max_wall_seconds)
        print(json.dumps(result, indent=2), flush=True)
        if (args.command == 'run' and args.max_cases is None and args.max_wall_seconds is None
                and not result['complete']):
            raise SystemExit(3)
    except KeyboardInterrupt:
        print('Campaign interrupted; attempts preserved. Use the same run command to resume.', file=sys.stderr)
        raise SystemExit(130)
    except CampaignError as exc:
        print(str(exc), file=sys.stderr)
        raise SystemExit(2)


if __name__ == '__main__':
    main()
