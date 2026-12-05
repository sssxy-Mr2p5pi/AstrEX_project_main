"""Transport the original JetMax visual-grasp matrix on a native physics engine."""
from contextlib import ExitStack
import hashlib
from itertools import islice
import json
import math
import os
from pathlib import Path
import sys
import time

import numpy as np


VIEWS = ('base', 'wrist', 'third')
DOMAINS = {'gazebo': '72', 'mujoco': '74'}


def ensure_domain(backend):
    if os.environ.get('ROS_DOMAIN_ID') != DOMAINS[backend]:
        raise RuntimeError(f'{backend} matrix requires domain {DOMAINS[backend]}')
    if os.environ.get('ROS_DISTRO') != 'jazzy' or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        raise RuntimeError('Matrix requires ROS 2 Jazzy and LOCALHOST discovery')
    if os.environ.get('ROS_STATIC_PEERS') or os.environ.get('ROS_DISCOVERY_SERVER'):
        raise RuntimeError('Matrix requires isolated discovery')
    if os.environ.setdefault('JETMAX_SIM_BACKEND', backend) != backend:
        raise RuntimeError('Simulator backend differs from the isolated worker domain')


def sha(path):
    with Path(path).open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def contact_pairs(contacts):
    """Use the original gate's body aliases; preserve the native collision identifiers."""
    pairs = []
    for item in contacts:
        pair = dict(item)
        for field in ('body0', 'body1'):
            body = str(item[field])
            components = body.replace('::', '/').split('/')
            if 'red_cube' in components:
                pair[field] = '/World/Task/Object'
            for side in ('left', 'right'):
                link = f'gripper_{side}_finger'
                if link in components:
                    pair[field] = '/World/JetMax/' + link
            if pair[field] != body:
                pair['native_' + field] = body
        pairs.append(pair)
    return pairs


class CameraTransport:
    def __init__(self, run, engine, metadata, gui):
        from static_cameras import atomic_json
        from static_recording import SynchronizedRecorder
        self.engine = engine
        self.metadata = metadata
        self.directory = run / 'vision'
        self.directory.mkdir(exist_ok=True)
        self.previews = set()
        self.pending = {}
        self.next_poll = 0.
        self.count = 0
        self.started = time.monotonic()
        self.last_frame = {}
        self.gui = gui and not getattr(engine, 'native_gui', False)
        self.recorder = None
        if self.gui and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
            raise RuntimeError('GUI matrix requires a display')
        atomic_json(self.directory / 'camera_manifest.json', {
            **metadata, 'optical_axes': '+x right, +y down, +z forward',
            'depth_definition': 'optical z in metres', 'cameras': list(VIEWS)})
        if gui:
            self.recorder = SynchronizedRecorder(run / 'recording')

    def poll(self, sim_time):
        from static_cameras import (REQUEST_ID, MAX_PENDING, MAX_REQUEST_BYTES, MAX_PACKETS, atomic_json)
        now = time.monotonic()
        if now < self.next_poll:
            return
        self.next_poll = now + .015
        for path in islice(self.directory.glob('request-*.json'), MAX_PENDING):
            uid = path.stem.removeprefix('request-')
            try:
                if not REQUEST_ID.fullmatch(uid):
                    continue
                if path.is_symlink() or path.stat().st_size > MAX_REQUEST_BYTES:
                    raise ValueError('Invalid camera request')
                request = json.loads(path.read_text())
                if request.get('request_id') != uid or request['camera'] not in ('base', 'wrist'):
                    raise ValueError('Invalid camera identity')
                if (self.directory / (uid + '.npz')).exists() or uid in self.pending:
                    continue
                if self.count >= MAX_PACKETS or len(self.pending) >= MAX_PENDING:
                    raise ValueError('Camera request capacity reached')
                self.pending[uid] = (request['camera'], now, sim_time)
            except (ValueError, KeyError, TypeError, OSError) as exc:
                atomic_json(self.directory / (uid + '.error.json'), {'error': str(exc)})
            finally:
                path.unlink(missing_ok=True)

    def frame(self, camera):
        source = self.engine.capture(camera)
        # Allowlist the fields that may reach the original RGB-D and wrist controller.
        rgb = np.asarray(source['rgb'])
        allowed = ((480, 640),) if camera == 'third' else ((480, 640), (240, 320))
        if rgb.ndim != 3 or rgb.shape[:2] not in allowed or rgb.shape[2] != 3 or rgb.dtype != np.uint8 or np.std(rgb) < 1.:
            raise ValueError('Incomplete rendered RGB frame: ' + camera)
        expected = rgb.shape[:2]
        K, pose = (np.asarray(source[name], dtype=float) for name in ('K', 'base_from_optical'))
        if (K.shape != (3, 3) or pose.shape != (4, 4) or
                not np.isfinite(K).all() or not np.isfinite(pose).all() or
                min(K[0, 0], K[1, 1]) <= 0 or not np.allclose(pose[3], [0, 0, 0, 1])):
            raise ValueError('Invalid render calibration: ' + camera)
        if (source.get('camera', camera) != camera or
                source.get('sensor_origin', self.metadata['sensor_origin']) != self.metadata['sensor_origin']):
            raise ValueError('Camera identity differs from the selected engine')
        stamp = float(source['sim_time'])
        index = np.asarray(source['frame_id'])
        if index.shape != () or index.dtype.kind not in ('u', 'i'):
            raise ValueError('Invalid native frame identifier')
        frame_id = int(index)
        captured = float(source['capture_monotonic'])
        if not all(map(math.isfinite, (stamp, captured))) or stamp < 0 or captured <= 0 or captured > time.monotonic() + .02:
            raise ValueError('Invalid acquisition timestamps')
        packet = dict(rgb=rgb, K=K, base_from_optical=pose, sim_time=stamp, frame_id=frame_id,
                      camera=camera, capture_monotonic=captured, **self.metadata)
        if 'distortion' in source:
            packet['distortion'] = np.asarray(source['distortion'], dtype=float)
        if camera == 'base':
            depth = np.asarray(source['depth'], dtype=np.float32)
            if depth.shape != expected or (np.isfinite(depth) & (depth > 0) & (depth < 3)).sum() < 12:
                raise ValueError('Incomplete optical depth frame')
            packet['depth'] = depth
        return packet

    def collect(self, sim_time):
        from static_cameras import atomic_json, atomic_npz, REQUEST_TIMEOUT_S
        from static_recording import FPS
        now = time.monotonic()
        self.poll(sim_time)
        for uid, (_, accepted, _) in list(self.pending.items()):
            if now - accepted > REQUEST_TIMEOUT_S:
                atomic_json(self.directory / (uid + '.error.json'), {'error': 'No fresh rendered frame'})
                del self.pending[uid]
        want = set(VIEWS) - self.previews
        want.update(camera for camera, _, accepted_sim in self.pending.values() if sim_time > accepted_sim)
        tick = math.floor(sim_time * FPS + 1e-7)
        record_due = self.recorder is not None and sim_time > 0 and tick > self.recorder.last_tick
        if record_due:
            want.update(VIEWS)
        packets = {}
        for name in VIEWS:
            if name not in want:
                continue
            try:
                packet = self.frame(name)
            except (LookupError, TimeoutError) as exc:
                # Gazebo publishes camera images asynchronously as the world advances.
                if name not in self.previews and now - self.started > 25:
                    raise RuntimeError(f'No camera preview available: {name}') from exc
                continue
            packets[name] = packet
            if name not in self.previews:
                from PIL import Image
                atomic_npz(self.directory / ('preview-' + name + '.npz'), packet)
                path = self.directory / ('preview-' + name + '.png')
                Image.fromarray(packet['rgb']).save(path)
                self.previews.add(name)
                atomic_json(self.directory / 'capture_status.json', {'preview_complete': sorted(self.previews)})
            for uid, (camera, accepted, accepted_sim) in list(self.pending.items()):
                if (name != camera or packet['sim_time'] <= accepted_sim or
                        packet['capture_monotonic'] < accepted or
                        packet['frame_id'] <= self.last_frame.get(name, -1)):
                    continue
                path = self.directory / (uid + '.npz')
                atomic_npz(path, packet)
                archive = self.directory / f"{name}-{packet['frame_id']}.npz"
                if not archive.exists():
                    os.link(path, archive)
                self.count += 1
                self.last_frame[name] = packet['frame_id']
                del self.pending[uid]
        if record_due and len(packets) == len(VIEWS):
            self.record(packets)

    def record(self, packets):
        from static_recording import FPS
        recorder = self.recorder
        while recorder.pending and recorder.pending[0].done():
            recorder.pending.popleft().result()
        stamp = packets['base']['sim_time']
        if any(abs(p['sim_time'] - stamp) > 1e-7 for p in packets.values()):
            recorder.skipped['different_sim_times'] += 1
            return
        tick = math.floor(stamp * FPS + 1e-7)
        if tick <= recorder.last_tick:
            return
        recorder.last_tick = tick
        if self.gui:
            import cv2
            thumbs = [cv2.resize(packets[n]['rgb'], (320, 240)) for n in VIEWS]
            display = cv2.cvtColor(np.hstack(thumbs), cv2.COLOR_RGB2BGR)
            cv2.imshow(self.metadata['backend'] + ' | base, wrist, third', display)
            cv2.waitKey(1)
        if len(recorder.pending) >= 8:
            recorder.skipped['writer_busy'] += 1
            return
        arrays = {name: packet['rgb'].copy() for name, packet in packets.items()}
        for name, packet in packets.items():
            arrays[name + '_K'] = packet['K'].copy()
            arrays[name + '_base_from_optical'] = packet['base_from_optical'].copy()
        arrays['depth_m'] = packets['base']['depth'].copy()
        row = dict(file=f'{tick:08d}.npz', tick=tick, sim_time=stamp, reference=str(stamp),
                   frames={n: p['frame_id'] for n, p in packets.items()},
                   capture_monotonic=max(p['capture_monotonic'] for p in packets.values()), **self.metadata)
        recorder.pending.append(recorder.pool.submit(recorder._save, row, arrays))

    def close(self):
        if self.recorder is not None:
            self.recorder.close()
        if self.gui:
            import cv2
            cv2.destroyAllWindows()


def run_matrix_backend(run, work, backend, engine, model_paths, *, gui=False, shutdown=lambda: False):
    """Call the existing guarded bridge once per native frame; publish measured feedback."""
    ensure_domain(backend)
    run, work = Path(run), Path(work)
    sys.path[:0] = [str(work / 'python'), str(work / 'scripts'), str(work / 'ros2_ws/src/jetmax_sim_bridge')]
    import rclpy
    from jetmax_core import geometry_from_spec
    from jetmax_sim_bridge.sim_bridge import SimBridge
    from static_cameras import atomic_json
    from std_msgs.msg import String
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import TransformStamped
    from tf2_msgs.msg import TFMessage

    scene = json.loads((run / 'scene.json').read_text())
    hz = scene['physics']['step_hz']
    from grasp_strategy_physics import GraspFixture
    hook=GraspFixture(run,scene.get('injection')) if 'pad_stiffness_n_m' in scene['physics'] else None
    fixed = run.parent / 'fixed_wrist'
    profile = json.loads((fixed / 'robot_profile.json').read_text())
    if profile['arm_joint_names'] != ['arm_base', 'arm_shoulder', 'arm_elbow']:
        raise ValueError('Fixed-wrist profile must contain three active arm joints')
    geometry = geometry_from_spec(profile['gripper_geometry'])
    with ExitStack() as stack:
        rclpy.init()
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node('jetmax_' + backend + '_matrix_worker')
        stack.callback(node.destroy_node)
        bridge = SimBridge(node, fixed / 'robot_profile.json', enabled=True)
        stack.callback(bridge.close)
        metadata = dict(backend=backend, sensor_origin='sim_' + backend, engine_session=bridge.session)
        publisher = node.create_publisher(String, '/jetmax_sim/physical_state', 10)
        odometry = node.create_publisher(Odometry, '/jetmax_sim/odom', 10)
        transforms = node.create_publisher(TFMessage, '/tf', 10)
        stream = stack.enter_context((run / 'physical_samples.jsonl').open('x', buffering=65536))
        rig = CameraTransport(run, engine, metadata, gui)
        stack.callback(rig.close)
        state = engine.state()
        required = set(profile['initial_joint_positions'])
        names = set(state['positions'])
        if 'tool_yaw' in names or not required.issubset(names):
            raise ValueError(f'Engine DOFs differ from fixed wrist: missing {sorted(required - names)}, available {sorted(names)}')
        hashes = {name: sha(path) for name, path in model_paths.items()}
        record = dict(**metadata, isaac_session=bridge.session, model_sha256=sha(fixed / 'robot_absolute.urdf'),
                      profile_sha256=sha(fixed / 'robot_profile.json'), ros_domain_id=int(DOMAINS[backend]),
                      headless=not gui, pid=os.getpid(), case=scene['id'], mode='control', mount='rigid_source_zero',
                      source_model_hashes=hashes, physics_hz=hz,
                      gui_viewer=('native_engine_window' if getattr(engine, 'native_gui', False)
                                  else 'live_synchronized_camera_window') if gui else None)
        atomic_json(run / 'run.json', dict(record, status='RUNNING'))
        atomic_json(run / 'engine_readback.json', dict(record, dof_names=list(state['positions']),
                    native=getattr(engine, 'readback', {})))
        now = time.monotonic()
        next_tick, next_flush = now, now + 1
        previous = -math.inf
        last_physical_tick = -1
        frames = 0
        previous_encoder = None
        try:
            while rclpy.ok() and not shutdown() and not (run / 'stop-requested').exists():
                stamp = float(state['sim_time'])
                if not math.isfinite(stamp) or stamp <= previous:
                    raise RuntimeError('Engine clock did not advance')
                q, dq = state['positions'], state['velocities']
                if set(q) != names or set(dq) != names or not all(map(math.isfinite, (*q.values(), *dq.values()))):
                    raise RuntimeError('Invalid engine joint feedback')
                if max(map(abs, dq.values())) > 50:
                    raise RuntimeError('Unstable engine joint velocity')
                if stamp > .5:
                    for name, mimic in profile['mimic_joints'].items():
                        ref = q[mimic['joint']] * mimic['multiplier'] + mimic['offset']
                        if abs(q[name] - ref) > .03:
                            raise RuntimeError(f'Mimic relation exceeded 0.03 rad: {name} residual {q[name]-ref}')
                bridge.spin_pending()
                contacts = contact_pairs(state['contacts'])
                feedback_dq = dq
                if backend == 'gazebo' and 'gazebo_solver_hz' in scene['physics']:
                    # Bullet reports a constraint velocity even for a stationary
                    # encoder. Preserve native velocities alongside displacement.
                    from grasp_strategy_physics import encoder_velocity
                    feedback_dq = encoder_velocity(previous_encoder, stamp, q, dq, 1 / hz)
                    previous_encoder = (stamp, q)
                command = bridge.sample(stamp, q, feedback_dq, state['root_pose'], state['root_linear'], state['root_angular'], contacts, applied_targets=state.get('drive_targets_rad'))
                if any(command['base_twist']):
                    raise RuntimeError('Nonzero chassis command in fixed-base trial')
                physical_tick = math.floor(stamp * 60)
                if physical_tick != last_physical_tick:
                    grip = geometry.observed_width(q['gripper_drive'])
                    truth = dict(**metadata, schema='jetmax.physical.v1', isaac_session=bridge.session,
                        source_stamp=stamp, sample_monotonic=time.monotonic(), object=state['object'], contacts=contacts,
                        tcp_world=state['tcp_pose'][:3], tcp_quaternion=state['tcp_pose'][3:],
                        base_pose=state['root_pose'], base_model='fixed', base_feedback_source='native_engine',
                        joint_positions=q, joint_velocities=dq, gripper_width_m=grip.width_m,
                        gripper_joint_in_range=grip.in_range,
                        gripper_width_source='geometry_from_measured_joint_not_independent_gap_sensor')
                    if previous_encoder is not None:
                        truth['encoder_velocities_rad_s'] = feedback_dq
                    if 'pad_spacing_m' in state:
                        truth['pad_spacing_m'] = float(state['pad_spacing_m'])
                    for name in ('forces_nm', 'pd_demand_nm', 'drive_targets_rad', 'effort_limits_nm'):
                        if name in state:
                            truth[name] = state[name]
                    wire = json.dumps(truth, separators=(',', ':'), allow_nan=False)
                    publisher.publish(String(data=wire))
                    odom = Odometry()
                    odom.header.frame_id, odom.child_frame_id = 'odom', 'base_link'
                    ns = round(stamp * 1e9)
                    odom.header.stamp.sec, odom.header.stamp.nanosec = divmod(ns, 10**9)
                    x, y, yaw = state['root_pose']
                    position = odom.pose.pose.position
                    position.x, position.y, position.z = x, y, float(state.get('root_z', .005))
                    odom.pose.pose.orientation.z = math.sin(yaw / 2)
                    odom.pose.pose.orientation.w = math.cos(yaw / 2)
                    vx, vy, vz = state['root_linear']
                    linear = odom.twist.twist.linear
                    linear.x, linear.y, linear.z = vx * math.cos(yaw) + vy * math.sin(yaw), -vx * math.sin(yaw) + vy * math.cos(yaw), vz
                    odom.twist.twist.angular.z = state['root_angular'][2]
                    transform = TransformStamped(header=odom.header, child_frame_id=odom.child_frame_id)
                    offset = transform.transform.translation
                    offset.x, offset.y, offset.z = position.x, position.y, position.z
                    transform.transform.rotation = odom.pose.pose.orientation
                    odometry.publish(odom)
                    transforms.publish(TFMessage(transforms=[transform]))
                    stream.write(wire + '\n')
                    last_physical_tick = physical_tick
                if time.monotonic() >= next_flush:
                    stream.flush()
                    next_flush = time.monotonic() + 1
                if hook:
                    hook.tick(stamp,engine.remove_empty_fixture)
                rig.collect(stamp)
                engine.step(command['joint_targets'], command['effort_limits'])
                previous, state = stamp, engine.state()
                frames += 1
                next_tick = max(next_tick + 1 / hz, time.monotonic())
                time.sleep(max(0, next_tick - time.monotonic()))
        except BaseException as exc:
            atomic_json(run / 'run.json', dict(record, status='FAILED', reason=repr(exc), frames=frames))
            raise
        else:
            atomic_json(run / 'run.json', dict(record, status='STOPPED', frames=frames))
