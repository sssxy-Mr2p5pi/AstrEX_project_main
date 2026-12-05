"""Build, inspect and run the fixed-chassis JetMax visual approach on local ROS."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import uuid
from datetime import datetime, timezone

WORK = Path(__file__).resolve().parents[1]
CHECKOUT = WORK.parents[2]
MAIN = CHECKOUT.parent.parent / 'AstrEX_project_main'
ARTIFACTS = MAIN / 'artifacts/sim'
if os.environ.get('JETMAX_STATIC_WORKTREE_OUTPUT') == '1':
    ARTIFACTS = WORK.parent / 'evidence/static-vision'
SCRIPTS = WORK / 'scripts'
PKG = WORK / 'ros2_ws/src/jetmax_sim_bridge'
CASES = ('position_a', 'position_b', 'no_depth', 'stale', 'wrist_occluded')


def save(path, data):
    with tempfile.NamedTemporaryFile('w', dir=path.parent, delete=False) as stream:
        json.dump(data, stream, indent=2, ensure_ascii=False, allow_nan=False)
        stream.write('\n')
        temporary = stream.name
    os.replace(temporary, path)


def sha(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def scene_files():
    files = [WORK/'config'/name for name in (
        'robot_profile.json', 'ros_static_vision.json', 'ros_trial.json',
        'ros_physics_assumptions.json', 'controllers.yaml', 'ros_robot.urdf', 'ros_robot.srdf', 'ros_moveit.yaml')]
    files.extend(SCRIPTS/name for name in ('run_isaac.py', 'simulation.py', 'model_preview.py', 'static_cameras.py', 'static_recording.py', 'scene_safety.py'))
    model = WORK/'models/jetmax_composite'
    files.append(model/'robot_absolute.urdf')
    files.extend(path for path in (model/'meshes').rglob('*') if path.is_file())
    return {str(path.relative_to(WORK)): sha(path) for path in sorted(files)}


def key(files):
    return hashlib.sha256(json.dumps(files, sort_keys=True).encode()).hexdigest()


def scene_identity(rgbd_mount="rotor", files=None):
    if rgbd_mount not in ("rotor", "chassis"):
        raise ValueError("Unknown RGB-D mount")
    return key({"files": scene_files() if files is None else files, "rgbd_mount": rgbd_mount})


def implementation():
    files = [p for directory in (PKG, WORK/'python/jetmax_core') for p in directory.rglob('*')
             if p.is_file() and '__pycache__' not in p.parts and p.suffix not in ('.pyc', '.pyo') and '.egg-info' not in str(p)]
    files.extend([SCRIPTS/'run_static_vision_trial.py', SCRIPTS/'static_session.py', SCRIPTS/'ros_env.sh'])
    return {str(path.relative_to(WORK)): sha(path) for path in sorted(files)}


def new_run(label, case, rgbd_mount='rotor'):
    uid = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '-' + uuid.uuid4().hex[:6]
    run = ARTIFACTS / (uid + '-static-vision-' + label + '-' + rgbd_mount)
    run.mkdir(parents=True)
    scene = scene_files()
    save(run/'freeze.json', {'case': case, 'stage': label, 'scene_files': scene, 'rgbd_mount': rgbd_mount, 'scene_sha256': scene_identity(rgbd_mount, scene),
                             'implementation': implementation(), 'ros_domain': 71,
                             'chassis': 'JetMax original 12 V mecanum; existing approximate mesh; fixed base',
                             'gripper': 'fixed jaws; 50 mm nominal model initialization'})
    print(str(run), flush=True)
    return run


def validate_approval(path, digest):
    if not path:
        raise ValueError('A reviewed static-scene preview is required')
    path = Path(path).resolve(strict=True)
    if path.name != 'scene-acceptance.json' or path.parent.parent != ARTIFACTS:
        raise ValueError('Expected the acceptance record inside its preview run')
    data = json.loads(path.read_text())
    expected = {'source': 'user', 'accepted': True, 'scene_sha256': digest}
    if any(data.get(k) != v for k,v in expected.items()):
        raise ValueError('Scene acceptance missing or stale')
    files = preview_hashes(path.parent, digest)
    if data.get('reviewed') != files:
        raise ValueError('Preview evidence has changed')
    return path


def preview_hashes(run, digest):
    if run.parent != ARTIFACTS:
        raise ValueError('Select an archived static vision preview')
    freeze = json.loads((run/'freeze.json').read_text())
    record = json.loads((run/'run.json').read_text())
    if (freeze['stage'] != 'preview' or freeze['scene_sha256'] != digest or record.get('mode') != 'inspect'
            or record.get('scene_sha256') != digest or not record.get('scene_usd')):
        raise ValueError('Preview and current scene must match')
    return {f: sha(run/f) for f in ('viewport.png', 'vision/preview-base.png', 'vision/preview-wrist.png',
                                      'vision/preview-base.npz', 'vision/preview-wrist.npz', 'vision/preview-third.png',
                                      'vision/preview-third.npz', 'vision/camera_manifest.json', 'jetmax_mecanum_lab.usda', 'jaw_lock.json')}


def accept(run):
    run = run.resolve()
    digest = scene_identity(json.loads((run/'freeze.json').read_text())['rgbd_mount'])
    record = {'source':'user', 'accepted':True, 'scene_sha256':digest,
              'reviewed':preview_hashes(run, digest), 'recorded_utc':datetime.now(timezone.utc).isoformat()}
    path = run/'scene-acceptance.json'
    if path.exists():
        validate_approval(path, digest)
    else:
        save(path, record)
    print(path)


def env_for(run, install):
    env = os.environ.copy()
    for name in ('ROS_DISCOVERY_SERVER', 'ROS_STATIC_PEERS', 'ROS_LOCALHOST_ONLY', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                 'FASTDDS_DEFAULT_PROFILES_FILE', 'CYCLONEDDS_URI'):
        env.pop(name, None)
    env.update(JETMAX_STATIC_RUN_DIR=str(run), JETMAX_SIM_INSTALL=str(install) if install else '',
               PYTHONDONTWRITEBYTECODE='1')
    return env


def ros_command(*args):
    # Source only system Jazzy, the checkout's dependency prefix, and our selected overlay.
    return ['bash', '-c', 'set -eo pipefail; source "$1"; shift; exec "$@"', 'jetmax-ros',
            str(SCRIPTS/'ros_env.sh'), *map(str, args)]


def installed_overlay():
    reference = WORK/'ros2_ws_static/current'
    prefix = reference.resolve(strict=True)
    metadata = json.loads((prefix.parent/'build-record.json').read_text())
    if metadata['package_files'] != package_sources():
        raise RuntimeError('ROS source changed since build. Run the build command.')
    return prefix


def package_sources():
    return {str(p.relative_to(PKG)):sha(p) for p in sorted(PKG.rglob('*'))
            if p.is_file() and '__pycache__' not in p.parts and '.egg-info' not in str(p)}


def build():
    run = new_run('build', None)
    base = WORK/'ros2_ws_static'/run.name
    base.mkdir(parents=True)
    prefix = base/'install'
    cmd = ros_command('colcon','--log-base', run/'colcon-log','build','--base-paths',PKG,
                      '--build-base',base/'build','--install-base',prefix,'--packages-select','jetmax_sim_bridge')
    with (run/'build.log').open('w') as log:
        subprocess.run(cmd, cwd=base, env=env_for(run,None), stdout=log, stderr=subprocess.STDOUT, check=True)
    check = subprocess.check_output(ros_command('ros2','pkg','prefix','jetmax_sim_bridge'),
                                    env=env_for(run,prefix), text=True).strip()
    if Path(check).resolve() != prefix/'jetmax_sim_bridge':
        raise RuntimeError('ROS found a different sim package: '+check)
    record = {'package_files':package_sources(), 'ros_package_prefix': check, 'build_command':cmd}
    save(base/'build-record.json',record)
    save(run/'build-record.json',record)
    link=base.parent/('.current-'+uuid.uuid4().hex)
    link.symlink_to(prefix)
    os.replace(link,base.parent/'current')
    print(check)


def check_domain(run, env):
    command = ros_command('ros2','node','list','--no-daemon','--spin-time','2')
    result = subprocess.run(command, env=env, capture_output=True, text=True, timeout=20, check=True)
    (run/'ros-domain-before.txt').write_text(result.stdout+result.stderr)
    if any(line.startswith('/') and not line.startswith('/_ros2cli_') for line in result.stdout.splitlines()):
        raise RuntimeError('Simulation ROS domain is occupied. See ros-domain-before.txt.')


def spawn(cmd, run, logfile, env):
    with (run/logfile).open('w') as log:
        return subprocess.Popen(cmd, cwd=CHECKOUT, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def stop(process):
    if process is None or process.poll() is not None:
        return
    for sig, seconds in ((signal.SIGINT,15), (signal.SIGTERM,6), (signal.SIGKILL,4)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            return
        try:
            process.wait(timeout=seconds)
            return
        except subprocess.TimeoutExpired:
            continue


def run_case(case, approval, headless, rgbd_mount='rotor', record=False):
    approval = validate_approval(approval,scene_identity(rgbd_mount))
    overlay = installed_overlay()
    run = new_run(case, case, rgbd_mount)
    frozen = json.loads((run/'freeze.json').read_text())
    save(run/'freeze.json', {**frozen, 'approval_file': str(approval)})
    env = env_for(run, overlay)
    check_domain(run,env)
    sim_args = ['bash', str(SCRIPTS/'start_isaac.sh'), '--static-vision', case, '--mode','control',
                '--approval-file',str(approval), '--output-dir',str(run), '--rgbd-mount',rgbd_mount]
    if record:
        sim_args.append('--record-views')
    if headless:
        sim_args.append('--headless')
    sim = ros = trial = None
    status = {'status':'FAIL','case':case}
    try:
        sim = spawn(sim_args,run,'isaac.log',env)
        deadline=time.monotonic()+180
        while not (run/'engine_readback.json').is_file():
            if sim.poll() is not None or time.monotonic()>deadline:
                raise RuntimeError('Isaac failed to start; inspect isaac.log')
            time.sleep(.25)
        ros = spawn(['bash',str(SCRIPTS/'run_ros.sh')],run,'ros.log',env)
        # GatewayClient waits for its real endpoints; monitor both owning processes.
        trial = spawn(ros_command('/usr/bin/python3','-B',SCRIPTS/'run_static_vision_trial.py',
                                  '--case',case,'--run-dir',run),run,'trial.log',env)
        deadline=time.monotonic()+200
        while trial.poll() is None:
            if sim.poll() is not None or ros.poll() is not None or time.monotonic()>deadline:
                raise RuntimeError('Runtime exited or scenario deadline expired; inspect individual logs')
            time.sleep(.2)
        if trial.returncode:
            raise RuntimeError('Visual trial failed; inspect trial.log and its result')
        status['status']='SIM_PASS'
    except BaseException as exc:
        status['reason']=str(exc)
        raise
    finally:
        for proc in (trial,ros,sim):
            stop(proc)
        save(run/'session-result.json',status)


def preview(seconds, rgbd_mount='rotor'):
    run = new_run('preview','position_a',rgbd_mount)
    cmd = ['bash',str(SCRIPTS/'start_isaac.sh'),'--static-vision','position_a','--mode','inspect',
           '--output-dir',str(run),'--max-wall-seconds',str(seconds),'--rgbd-mount',rgbd_mount]
    env = env_for(run,None)
    with (run/'isaac.log').open('w') as log:
        return subprocess.call(cmd,cwd=CHECKOUT,env=env,stdout=log,stderr=subprocess.STDOUT)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest='command',required=True)
    sub.add_parser('build',help='Build a clean local Jazzy overlay')
    view=sub.add_parser('preview',help='Open a stationary Isaac GUI and capture both cameras')
    view.add_argument('--seconds',type=float,default=0,help='0 keeps the window open')
    approved=sub.add_parser('accept',help='Record the user’s approval of this exact scene preview')
    approved.add_argument('preview_dir',type=Path)
    trial=sub.add_parser('run',help='Run one case with an approved scene')
    trial.add_argument('case',choices=CASES)
    trial.add_argument('--approval',type=Path,required=True)
    trial.add_argument('--headless',action='store_true')
    for command in (view, trial):
        command.add_argument('--rgbd-mount', choices=('chassis','rotor'), default='rotor')
    trial.add_argument('--record-views', action='store_true', help='Save synchronized demo RGB, depth and camera poses')
    args=parser.parse_args()
    if args.command=='build':
        build()
    elif args.command=='preview':
        if args.seconds < 0: parser.error('seconds must be nonnegative')
        return preview(args.seconds, args.rgbd_mount)
    elif args.command=='accept':
        accept(args.preview_dir)
    else:
        run_case(args.case,args.approval,args.headless,args.rgbd_mount,args.record_views)
    return 0

if __name__=='__main__':
    sys.exit(main())
