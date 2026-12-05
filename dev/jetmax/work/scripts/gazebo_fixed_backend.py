"""Harmonic state, contact and RGB-D observations synchronized to simulation time."""
from collections import OrderedDict
import json
import math
from pathlib import Path
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image
from _gazebo_native import Native


def transform(pose):
    result = np.eye(4)
    result[:3, 3] = pose[:3]
    result[:3, :3] = Rotation.from_quat(pose[3:]).as_matrix()
    return result


class GazeboBackend:
    def __init__(self, path, hz, physics=None, *, actuate=True):
        self.path = Path(path)
        self.hz = hz
        sdf = ET.parse(self.path).getroot()
        robot = sdf.find("world/model[@name='jetmax']")
        joint_names = {n.get('name') for n in robot.findall("joint[@type='revolute']")}
        self.home = dict.fromkeys(joint_names, 0.)
        # The authored reset matches the green-large 50 mm initial opening.
        self.home.update(gripper_drive=.37075196029785273, gripper_opposite=-.37075196029785273)
        self.gains = {}
        self.damping = {}
        self.limits = {}
        self.speeds = {}
        self.bounds = {}
        for joint in robot.findall("joint[@type='revolute']"):
            name = joint.get('name')
            lim = joint.find('axis/limit')
            if lim.find('effort') is None:
                continue
            jaw = name == 'gripper_drive'
            self.gains[name] = (physics or {}).get('jaw_kp',6.) if jaw else 80.
            self.damping[name] = (physics or {}).get('jaw_kd',.25) if jaw else 5.
            self.limits[name] = float(lim.findtext('effort'))
            self.speeds[name] = .4 if jaw else float(lim.findtext('velocity'))
            self.bounds[name] = (float(lim.findtext('lower')), float(lim.findtext('upper')))
        self.lock = threading.Lock()
        self.images = {}
        self.history = OrderedDict()
        self.sensors = {}
        self.node = Node()
        self.topics = []
        for model in sdf.findall('world/model'):
            for link in model.findall('link'):
                for sensor in link.findall('sensor'):
                    name = sensor.get('name')
                    if name not in ('base', 'wrist', 'third'):
                        continue
                    pose = np.fromstring(sensor.findtext('pose'), sep=' ')
                    mount = np.eye(4)
                    mount[:3, 3] = pose[:3]
                    # Gazebo body X forward, Y left, Z up. Optical right, down, forward.
                    mount[:3, :3] = Rotation.from_euler('xyz', pose[3:]).as_matrix()@np.array([
                        [0, 0, 1], [-1, 0, 0], [0, -1, 0]])
                    cam = sensor.find('camera')
                    fov = float(cam.findtext('horizontal_fov'))
                    w, h = [int(cam.findtext('image/' + attr)) for attr in ('width', 'height')]
                    f = w / (2 * math.tan(fov / 2))
                    K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.]])
                    self.sensors[name] = (link.get('name') if model.get('name') ==
                                          'jetmax' else model.get('name'), mount, K)
                    topic = sensor.findtext('topic')
                    for stream in (['image', 'depth_image'] if name == 'base' else ['image']):
                        label = (name, stream)
                        self.images[label] = OrderedDict()
                        full = '/jetmax/camera/base/' + stream if name == 'base' else topic
                        self.node.subscribe(Image, full, lambda msg,
                                            label=label: self._receive(label, msg))
                        self.topics.append(full)
        self.native = Native(str(self.path.resolve()), self.home, self.gains if actuate else {},
                             self.damping, self.limits, self.speeds)
        self.step({}, 1)

    def _receive(self, label, msg):
        stamp = int(msg.header.stamp.sec) * 10**9 + msg.header.stamp.nsec
        with self.lock:
            cache = self.images[label]
            cache[stamp] = (msg, time.monotonic())
            while len(cache) > 20:
                cache.popitem(last=False)

    def state(self):
        return self.native.state()

    def step(self, targets, steps=1, effort_limits=None):
        for name, value in targets.items():
            if name not in self.bounds or not self.bounds[name][0] - 1e-12 <= value <= self.bounds[name][1] + 1e-12:
                raise ValueError(f'{name} target outside Gazebo drive range: {value}')
        # Remember the transforms associated with each exposure even for a multistep call.
        for i in range(steps):
            self.native.run(targets if i == 0 else {}, effort_limits or {}, 1)
            state = self.native.state()
            self.history[state['stamp_ns']] = state['poses']
            while len(self.history) > max(100, self.hz):
                self.history.popitem(last=False)
        return state

    def capture(self, camera):
        with self.lock:
            rgb = self.images[camera, 'image']
            stamps = rgb.keys() & self.history.keys()
            if camera == 'base':
                stamps &= self.images[camera, 'depth_image'].keys()
            if not stamps:
                raise LookupError(f'Awaiting synchronized Gazebo {camera} frame')
            stamp = max(stamps)
            msg, arrival = rgb[stamp]
            dep = self.images[camera, 'depth_image'][stamp][0] if camera == 'base' else None
        if msg.pixel_format_type != 3:
            raise ValueError(f'Unexpected Gazebo RGB pixel format {msg.pixel_format_type}')
        pixels = np.frombuffer(msg.data, dtype='u1').reshape(msg.height, msg.step)[
            :, :msg.width * 3].reshape(msg.height, msg.width, 3).copy()
        parent, mount, K = self.sensors[camera]
        poses = self.history[stamp]
        world = transform(poses[parent])@mount
        packet = {'rgb': pixels, 'stamp_ns': stamp, 'frame_id': stamp, 'camera': camera, 'origin': 'sim_gazebo', 'sim_time': stamp * 1e-9, 'capture_monotonic': arrival,
                  'capture_monotonic_ns': round(arrival * 1e9), 'K': K.copy(), 'world_from_optical': world, 'base_from_optical': np.linalg.solve(transform(poses['base_link']), world)}
        if dep is not None:
            if dep.pixel_format_type != 13:
                raise ValueError('Unexpected Gazebo depth pixel format')
            depth = np.frombuffer(dep.data, dtype='<f4').reshape(
                dep.height, dep.step // 4)[:, :dep.width].copy()
            depth[~np.isfinite(depth) | (depth <= 0)] = np.nan
            packet.update(depth=depth, depth_stamp_ns=stamp)
        return packet

    def close(self):
        for topic in self.topics:
            self.node.unsubscribe(topic)
        self.native = None
        self.node = None
