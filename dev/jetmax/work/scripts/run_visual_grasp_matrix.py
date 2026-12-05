#!/usr/bin/env python3
"""Run each fixed-wrist case in a fresh local Jazzy and physics session."""
import argparse
from collections import Counter
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

from grasp_strategy_matrix import load_matrix, engine_task, strategy_assessment
from static_session import WORK, SCRIPTS, PKG, env_for, ros_command, check_domain, save, sha, spawn, stop


DOMAINS = {'isaac': 71, 'gazebo': 72, 'mujoco': 74}
ARM = ['arm_base', 'arm_shoulder', 'arm_elbow']
ARM_PHASES = ('hover','servo','descend','relief_lift','pre_lift','lift','place_return','recovery_lower')
PHASES = ('open','open_adjust','hover','servo','descend','close','stepped_close','preload','relief_lift','reclamp','pre_lift','lift','place_return','release','recovery_lower','recovery_release')


def read(path):
    return json.loads(path.read_text())


def environment(run, overlay, backend):
    env = env_for(run, overlay)
    env.pop('JETMAX_STATIC_RUN_DIR', None)
    env.pop('JETMAX_OCCLUSION_RUN_DIR', None)
    env.update(JETMAX_VISUAL_GRASP_RUN=str(run), JETMAX_SIM_BACKEND=backend,
               ROS_DOMAIN_ID=str(DOMAINS[backend]), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               PYTHONUNBUFFERED='1', OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    if env.get('JETMAX_SIM_DDS_PROFILE'):
        profile=Path(env['JETMAX_SIM_DDS_PROFILE']).resolve(strict=True)
        env['FASTRTPS_DEFAULT_PROFILES_FILE']=str(profile)
        env['FASTDDS_DEFAULT_PROFILES_FILE']=str(profile)
    return env


def build(root, backend):
    cmd = ros_command('colcon', '--log-base', root/'colcon-log', 'build', '--base-paths', PKG,
                      '--build-base', root/'build', '--install-base', root/'install',
                      '--packages-select', 'jetmax_sim_bridge')
    with (root/'build.log').open('x') as out:
        subprocess.run(cmd, cwd=WORK, env=environment(root, None, backend), check=True,
                       stdout=out, stderr=subprocess.STDOUT)
    return root/'install'


def simulator_command(backend, run, gui, env):
    if backend == 'isaac':
        args = ['bash', str(SCRIPTS/'start_isaac.sh'), '--visual-grasp-spec', str(run/'scene.json'),
                '--mode', 'control', '--approval-file', env.get('JETMAX_SIM_APPROVAL',str(WORK.parent/'evidence/s2/gui_approval.json')),
                '--output-dir', str(run)]
        return args + (['--record-views'] if gui else ['--headless'])
    interpreter = '/usr/bin/python3'
    if backend == 'mujoco':
        projects = WORK.parents[4]  # .../Projects/AstrEX_worktrees/<checkout>/dev/jetmax/work
        interpreter = env.get('JETMAX_MUJOCO_PYTHON') or str(
            projects/'Mujoco_Isaacsim_simtosim_policy/.venv/bin/python')
    args = [interpreter, SCRIPTS/f'{backend}_matrix_worker.py', run, '--work', WORK]
    if gui:
        args.append('--gui')
    if backend == 'gazebo':
        args = ['bash', SCRIPTS/'gazebo_matrix_runtime.sh', *args]
    return ros_command(*args)


def inspect_engine(run, backend):
    data = read(run/'engine_readback.json')
    reported = data.get('backend')
    if backend == 'isaac' and reported is None and data.get('grasp_backend') == 'PhysX joint drives and contact':
        reported = 'isaac'
    if reported != backend:
        raise ValueError(f'Engine identity mismatch: requested {backend}, read {reported}')
    session = data.get('engine_session') or data.get('isaac_session')
    if not isinstance(session, str) or not session:
        raise ValueError('Engine session missing from readback')
    dofs = data['dof_names']
    if not isinstance(dofs, list) or not set(ARM).issubset(dofs) or 'tool_yaw' in dofs:
        raise ValueError(f'Fixed-wrist DOF mismatch: {dofs}')
    return dict(backend=reported, session=session, dofs=dofs)


def session_case(run, overlay, backend, gui, sessions):
    env = environment(run, overlay, backend)
    sim = ros = trial = None
    engine = {}
    error = None
    stage = 'domain_preflight'
    try:
        check_domain(run, env)
        stage = 'engine_start'
        cmd = simulator_command(backend, run, gui, env)
        save(run/'launcher.json', dict(backend=backend, ros_domain_id=DOMAINS[backend], argv=cmd, gui=gui))
        sim = spawn(cmd, run, f'{backend}.log', env)
        deadline = time.monotonic() + 220
        while not (run/'engine_readback.json').exists():
            if sim.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(f'Engine startup failed or timed out (exit={sim.poll()})')
            time.sleep(.25)
        stage = 'engine_readback'
        engine = inspect_engine(run, backend)
        if engine['session'] in sessions:
            raise ValueError('Engine session was reused')
        sessions.add(engine['session'])
        stage = 'ros_start'
        ros = spawn(['bash', str(SCRIPTS/'run_ros.sh')], run, 'ros.log', env)
        stage = 'controller'
        trial = spawn(ros_command('/usr/bin/python3', '-B', '-m',
                                  'jetmax_sim_bridge.visual_grasp_controller', run), run, 'trial.log', env)
        deadline = time.monotonic() + 280
        while trial.poll() is None:
            if sim.poll() is not None or ros.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(f'Simulator or ROS exited or timed out (engine={sim.poll()}, ros={ros.poll()})')
            time.sleep(.2)
        if trial.returncode or not (run/'result.json').exists():
            raise RuntimeError(f'Trial process failed (exit={trial.returncode})')
    except Exception as exc:
        error = dict(stage=stage, error=str(exc))
    finally:
        stop(trial)
        if sim is not None and sim.poll() is None:
            (run/'stop-requested').touch()
            try:
                sim.wait(timeout=12)
            except subprocess.TimeoutExpired:
                pass
        stop(ros)
        stop(sim)
    return engine, error


def assess(run, case, engine, gui, result):
    audit = result['audit']
    commands = {entry['command_id']: entry['phase'] for entry in result['commands']}
    actions = audit['accepted_actions']
    counts = Counter(commands.get(action['command_id']) for action in actions)
    events = [json.loads(line) for line in (run/'gateway/gateway.jsonl').read_text().splitlines()]
    plans = {e['command_id']: e['trajectory']['joint_names'] for e in events if e.get('event') == 'plan_validated'}
    accepted_arm = {e['command_id'] for e in actions if commands.get(e['command_id']) in ARM_PHASES}
    model_audit = dict(engine_dofs=engine['dofs'], arm_joints=result.get('arm_joints'),
                       trajectory_joints=list(plans.values()), plan_ids=list(plans),
                       passed=result.get('arm_joints') == ARM and accepted_arm.issubset(plans)
                       and all(len(names) == len(ARM) and set(names) == set(ARM) for names in plans.values()))
    if not model_audit['passed'] or audit['unexpected_actions']:
        raise ValueError('Fixed-wrist trajectory or ROS action audit failed')
    with (run/'physical_samples.jsonl').open() as stream:
        sample = json.loads(stream.readline())
    if (sample.get('engine_session') or sample.get('isaac_session')) != engine['session']:
        raise ValueError('Physical sample and engine readback sessions differ')
    if gui and read(run/'recording/capture.json')['frames'] <= 0:
        raise ValueError('GUI trial has no synchronized camera recording')
    passed = result['outcome'] == case['expected']
    if case['expected'] == 'GRASP_PASS':
        passed = (passed and counts['descend'] == counts['close'] == counts['lift'] == 1
                  and {'grasp', 'lift'}.issubset(result['physical']))
    else:
        passed = (passed and counts['descend'] == counts['close'] == counts['lift'] == 0
                  and (case['id'] == 'M14' or not actions))
    if 'strategy' in read(run/'controller.json'):
        columns,passed = strategy_assessment(run,result,case['expected'],counts,model_audit)
        model_audit['strategy_columns']=columns
    return model_audit, {p: counts[p] for p in PHASES}, passed


def run_case(root, case, matrix, overlay, gui, backend, sessions):
    run = root/(case['id'] + ('-gui' if gui else ''))
    run.mkdir()
    scene,task = engine_task(matrix, case)
    save(run/'controller.json', task)
    save(run/'scene.json', scene)
    save(run/'freeze.json', dict(scene_sha256=sha(run/'scene.json'), controller_sha256=sha(run/'controller.json'),
                                 baseline_sha256=sha(root/'baseline.json'), backend=backend, ros_domain_id=DOMAINS[backend]))
    engine, error = session_case(run, overlay, backend, gui, sessions)
    result, model_audit, counts, passed = {}, {}, None, False
    if error is None:
        try:
            result = read(run/'result.json')
            model_audit, counts, passed = assess(run, case, engine, gui, result)
        except (ValueError, KeyError, OSError, TypeError) as exc:
            error = dict(stage='evidence_audit', error=str(exc))
    if error:
        save(run/'session-error.json', error)
        category = 'infrastructure_failure'
    elif not passed:
        category = 'unexpected_result'
    elif case['expected'] == 'GRASP_PASS':
        category = 'physical_pass'
    else:
        category = 'expected_rejection'
    return dict(case=case['id'], backend=backend, engine_session=engine.get('session'),
                ros_domain_id=DOMAINS[backend], physics_hz=matrix['physics']['step_hz'], model_audit=model_audit,
                headings=result.get('headings'), gui=gui, expected=case['expected'],
                outcome='INFRASTRUCTURE_FAILURE' if error else result['outcome'], classification=category,
                controller_outcome=result.get('outcome'), passed=passed, accepted_goal_counts=counts,
                servo=result.get('servo'), gate=result.get('gate'), physical=result.get('physical'),
                detail=error or result.get('details'), path=str(run))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--backend', choices=DOMAINS, default='isaac')
    parser.add_argument('--matrix', type=Path, default=WORK/'config/fixed_wrist_strategy.json')
    parser.add_argument('--cases', nargs='+')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--physics-hz', choices=(120, 240, 480), type=int)
    parser.add_argument('--envelope', action='store_true', help='expand the frozen friction, mass and pose grid')
    parser.add_argument('--also-gui', action='store_true')
    args = parser.parse_args()

    def interrupted(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupted)
    backend = args.backend
    matrix = load_matrix(args.matrix,args.envelope)
    if backend == 'gazebo':
        matrix['physics'].setdefault('gazebo_dynamics', 'source_mjcf')
    if args.physics_hz is not None:
        matrix['physics']['step_hz'] = args.physics_hz
    if matrix.get('strategy') and matrix['physics']['step_hz'] not in (120,240):
        parser.error('Stepped strategy supports 120 or 240 Hz')
    if args.cases and not set(args.cases).issubset(c['id'] for c in matrix['cases']):
        parser.error('Unknown case in --cases')
    modes = [False, True] if args.headless and args.also_gui else [not args.headless]
    schedule = [(case, gui) for gui in modes for case in matrix['cases']
                if (not args.cases or case['id'] in args.cases) and (not gui or case['id'] in matrix['gui_cases'])]
    if not schedule:
        parser.error('No matching cases in the selected mode')
    prefix = '' if backend == 'isaac' else backend + '-'
    root = WORK/'artifacts/sim'/(datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '-' +
                                 uuid.uuid4().hex[:6] + '-' + prefix + 'visual-grasp-matrix')
    root.mkdir(parents=True)
    print(root, flush=True)
    save(root/'matrix-freeze.json', matrix)
    selection = dict(backend=backend, ros_domain_id=DOMAINS[backend], physics_hz=matrix['physics']['step_hz'],
                     planned=[dict(case=c['id'], gui=gui) for c, gui in schedule])
    save(root/'selection.json', selection)
    from fixed_wrist_model import freeze
    folder = freeze(WORK, root)
    scripts = ['grasp_strategy_physics.py','grasp_strategy_matrix.py','fixed_wrist_model.py', 'static_session.py', 'run_static_vision_trial.py', 'run_visual_grasp_matrix.py',
               'visual_grasp_report.py', 'scene_safety.py', 'ros_env.sh', 'run_ros.sh']
    scripts.extend(['run_isaac.py', 'start_isaac.sh', 'simulation.py', 'static_cameras.py'] if backend == 'isaac'
                   else [f'{backend}_matrix_worker.py'])
    if backend != 'isaac':
        scripts.append('matrix_worker_io.py')
    if backend == 'gazebo':
        scripts.extend(['gazebo_matrix_runtime.sh', 'gazebo_harmonic_env.sh', 'gazebo_fixed_scene.py',
                        'gazebo_fixed_backend.py', 'gazebo_native.cpp', 'build_gazebo_native.py'])
    if backend == 'mujoco':
        scripts.append('mujoco_matrix_model.py')
    paths = [*sorted(folder.iterdir()), args.matrix, WORK/'config/visual_grasp_markers.json',
             WORK/'config/ros_static_vision.json', WORK/'config/robot_profile.json', WORK/'config/ros_robot.urdf',
             WORK/'config/ros_trial.json', WORK/'python/jetmax_core/visual_grasp_perception.py',
             WORK/'models/jetmax_composite/robot_absolute.urdf', *(SCRIPTS/name for name in scripts),
             *sorted(PKG.rglob('*.py'))]
    if backend == 'gazebo' and matrix['physics'].get('gazebo_dynamics') in ('source_mjcf', 'source_mjcf_pads'):
        paths.extend([WORK/'edge_sim/gazebo_passive.py', WORK/'edge_sim/jetmax-bullet-3.24.patch'])
    if backend == 'gazebo' and matrix['physics'].get('gazebo_dynamics') == 'source_mjcf':
        paths.extend([WORK/'edge_sim/gazebo_passive.py', WORK/'edge_sim/jetmax-bullet-3.24.patch',
                      WORK/'generated/edge_bullet/build.json', WORK/'generated/edge_bullet/libBulletDynamics.so.3.24'])
    if backend == 'gazebo' and matrix['physics'].get('gazebo_dynamics') == 'source_mjcf_pads':
        paths.extend([SCRIPTS/'gazebo_pad_material.py', SCRIPTS/'gazebo-pad-contact.patch',
                      WORK/'edge_sim/build_passive_bullet.py', WORK/'generated/grasp_bullet/build.json',
                      WORK/'generated/grasp_bullet/libBulletDynamics.so.3.24'])
    if 'strategy' in matrix:
        paths.extend(sorted((WORK/'python/jetmax_core').glob('*.py')))
        paths.append(WORK/'config/visual_grasp_matrix.json')
        if matrix['strategy'].get('wrist_end_faces'):
            paths.append(args.matrix.parent/read(args.matrix)['end_face_profile'])
    rows, sessions = [], set()
    try:
        save(root/'baseline.json', {str(p): sha(p) for p in paths if 'build' not in p.parts})
        overlay = build(root, backend)
        for case, gui in schedule:
            row = run_case(root, case, matrix, overlay, gui, backend, sessions)
            rows.append(row)
            print(case['id'], row['outcome'], row['classification'], flush=True)
            save(root/'matrix_results.json', rows)
            from visual_grasp_report import write_report
            write_report(root, rows)
    except Exception as exc:
        save(root/'session-error.json', dict(error=str(exc)))
        raise
    finally:
        counts = Counter(row['classification'] for row in rows)
        save(root/'matrix_summary.json', dict(backend=backend, physics_hz=selection['physics_hz'],
             ros_domain_id=selection['ros_domain_id'], planned=len(schedule), completed=len(rows),
             counts={k: counts[k] for k in ('physical_pass','expected_rejection','unexpected_result','infrastructure_failure')},
             all_expected=len(rows) == len(schedule) and all(row['passed'] for row in rows)))
    if not all(row['passed'] for row in rows):
        raise SystemExit(1)


if __name__ == '__main__':
    main()

