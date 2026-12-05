"""Deterministic MuJoCo task environment. All control and sampling use simulation time."""
import json
import math
import uuid
from collections.abc import Mapping
from pathlib import Path

import mujoco
import numpy as np

from .control import (ACTIVE_JOINTS, WHEEL_JOINTS, advance_base,
                      joint_to_width, vector, wheel_speeds, width_to_joint)


ASSETS = Path(__file__).parent / "model_assets"


class JetMaxEnv:
    """A step returns measured state. Arm and jaw targets latch; base twist lasts one step.

    arm is in radians (base, shoulder, elbow, tool yaw), gripper_width_m in metres,
    and base_velocity is body-frame (+X forward, +Y left, +yaw CCW) m/s, m/s, rad/s.
    """

    def __init__(self, model_path=None, *, control_dt=1 / 30, lock_base=False):
        self.model = mujoco.MjModel.from_xml_path(str(model_path or ASSETS / "jetmax.xml"))
        self.data = mujoco.MjData(self.model)
        self.profile = json.loads((ASSETS / "robot_profile.json").read_text())
        self.dt = float(self.model.opt.timestep)
        if not math.isfinite(control_dt) or control_dt < self.dt:
            raise ValueError("control_dt must be finite and at least one physics timestep")
        self.substeps = round(control_dt / self.dt)
        if not math.isclose(control_dt, self.substeps * self.dt, abs_tol=1e-10):
            raise ValueError("control_dt must be an integer multiple of the physics timestep")
        self.control_dt = self.dt * self.substeps
        self.lock_base = lock_base
        self._home = self.model.key("home").id
        self._base_body = self.model.body("base_link").id
        self._root = self.model.body_mocapid[self._base_body]
        self._robot_body_names = {self.model.body(i).name for i in range(self.model.nbody)
                                  if self.model.body_rootid[i] == self._base_body}
        self._cube = self.model.body("red_cube").id
        self._tcp = self.model.body("tool_tcp").id
        self._grip = self.profile["gripper_geometry"]
        self._base = self.profile["base"]
        self._joints = tuple(self.profile["initial_joint_positions"])
        self._qadr = np.array([self.model.joint(n).qposadr.item() for n in self._joints])
        self._dadr = np.array([self.model.joint(n).dofadr.item() for n in self._joints])
        self._active_ids = np.array([self.model.actuator(n).id for n in ACTIVE_JOINTS])
        self._wheel_ids = np.array([self.model.actuator(n).id for n in WHEEL_JOINTS])
        self._limits = np.array([[self.profile["joint_limits"][n][k]
                                  for k in ("lower", "upper", "velocity")] for n in ACTIVE_JOINTS])
        # The Isaac gripper action slews at 0.4 rad/s within the larger mechanical limit.
        self._limits[-1, 2] = min(self._limits[-1, 2], self.profile["gripper_velocity"])
        self._grip_act = self.model.actuator("gripper_drive").id
        self._grip_effort = self.profile["joint_limits"]["gripper_drive"]["effort"]
        self._force = np.empty(6)
        self._rig = None
        self.reset()

    def reset(self, seed=None):
        """Restore the source home keyframe, preserving the frozen fixture."""
        self.rng = np.random.default_rng(seed)
        mujoco.mj_resetDataKeyframe(self.model, self.data, self._home)
        self.model.actuator_forcerange[self._grip_act] = [-self._grip_effort, self._grip_effort]
        self._targets = self.data.ctrl[self._active_ids].copy()
        self._measured_twist = np.zeros(3)
        self._steps = 0
        self.source_epoch = uuid.uuid4().hex
        mujoco.mj_forward(self.model, self.data)
        self._base_pose = self._read_base()
        self._contact_state = self._contacts()
        return self.observe()

    def _read_base(self):
        rotation = self.data.xmat[self._base_body].reshape(3, 3)
        yaw = math.atan2(rotation[1, 0], rotation[0, 0])
        return np.array([*self.data.xpos[self._base_body, :2], yaw])

    def _action(self, action):
        if action is None:
            action = {}
        if not isinstance(action, Mapping):
            raise ValueError("action must be a mapping")
        supported = {"arm", "gripper_width_m", "gripper_effort_nm", "base_velocity"}
        if set(action) - supported:
            raise ValueError(f"unknown action fields: {set(action) - supported}")
        targets = self._targets.copy()
        if "arm" in action:
            targets[:4] = vector(action["arm"], 4, "arm")
        if "gripper_width_m" in action:
            targets[4] = width_to_joint(float(action["gripper_width_m"]), self._grip)
        if np.any(targets < self._limits[:, 0] - 1e-10) or np.any(targets > self._limits[:, 1] + 1e-10):
            raise ValueError("joint target outside source limits")
        effort = float(action.get("gripper_effort_nm", self.model.actuator_forcerange[self._grip_act, 1]))
        if not math.isfinite(effort) or not 0 < effort <= self._grip_effort:
            raise ValueError(f"gripper_effort_nm must be in (0, {self._grip_effort}]")
        twist = vector(action.get("base_velocity", (0, 0, 0)), 3, "base_velocity")
        if math.hypot(*twist[:2]) > self._base["max_linear_velocity"] or abs(twist[2]) > self._base["max_angular_velocity"]:
            raise ValueError("base twist exceeds source velocity limits")
        if self.lock_base and np.any(twist):
            raise ValueError("nonzero base velocity requested with lock_base=True")
        if np.any(twist):
            # Validate the complete interval before changing any actuator or root.
            check = self._base_pose
            for _ in range(self.substeps):
                check = advance_base(check, twist, self.dt)
                if not (-.20 - 1e-10 <= check[0] <= 1e-9 and abs(check[1]) <= .30 + 1e-10
                        and abs(check[2]) <= .35 + 1e-10):
                    raise ValueError("base velocity leaves the Isaac lab workspace")
        return targets, twist, effort

    def step(self, action=None):
        """Advance exactly one control interval, returning the post-step observation."""
        targets, twist, effort = self._action(action)
        self._targets = targets
        before = self._read_base()
        self.model.actuator_forcerange[self._grip_act] = [-effort, effort]
        self.data.ctrl[self._wheel_ids] = wheel_speeds(twist, self._base)
        moving = np.any(twist)
        max_step = self._limits[:, 2] * self.dt
        for _ in range(self.substeps):
            previous = self.data.ctrl[self._active_ids]
            self.data.ctrl[self._active_ids] = previous + np.clip(targets - previous, -max_step, max_step)
            if moving:
                self._base_pose = advance_base(self._base_pose, twist, self.dt)
                self.data.mocap_pos[self._root, :2] = self._base_pose[:2]
                half_yaw = self._base_pose[2] / 2
                self.data.mocap_quat[self._root] = [math.cos(half_yaw), 0, 0, math.sin(half_yaw)]
            mujoco.mj_step(self.model, self.data)
        # mj_step leaves derived kinematics at the previous integration time.
        mujoco.mj_forward(self.model, self.data)
        self._base_pose = self._read_base()
        world_vx, world_vy, wz = (self._base_pose - before) / self.control_dt
        c, s = math.cos(before[2]), math.sin(before[2])
        self._measured_twist[:] = (c * world_vx + s * world_vy, -s * world_vx + c * world_vy, wz)
        self._steps += 1
        self._contact_state = self._contacts()
        return self.observe()

    def _contacts(self):
        contacts = []
        for i in range(self.data.ncon):
            contact = self.data.contact[i]
            if contact.efc_address < 0:
                continue
            mujoco.mj_contactForce(self.model, self.data, i, self._force)
            impulse = float(np.linalg.norm(self._force[:3]) * self.dt)
            if impulse <= 1e-8:
                continue
            names = []
            for geom_id in (contact.geom1, contact.geom2):
                body = self.model.geom_bodyid[geom_id]
                names.append(self.model.body(body).name if body else self.model.geom(geom_id).name)
            contacts.append({"body0": names[0], "body1": names[1], "impulse_ns": impulse})
        return contacts

    def observe(self):
        """Snapshot measured state. Quaternions at this interface use xyzw."""
        q = self.data.qpos[self._qadr]
        positions = dict(zip(self._joints, q.tolist()))
        return {
            "sim_time": float(self.data.time), "source_epoch": self.source_epoch,
            "frame_id": self._steps, "joint_positions": positions,
            "joint_velocities": dict(zip(self._joints, self.data.qvel[self._dadr].tolist())),
            "base_pose": self._read_base().tolist(), "base_velocity": self._measured_twist.tolist(),
            "tcp_world": self.data.xpos[self._tcp].tolist(),
            "tcp_quaternion": self.data.xquat[self._tcp, [1, 2, 3, 0]].tolist(),
            "gripper_width_m": joint_to_width(positions["gripper_drive"], self._grip),
            "contacts": [dict(c) for c in self._contact_state
                         if c["body0"] in self._robot_body_names or c["body1"] in self._robot_body_names],
        }

    def evaluation_state(self, observation=None):
        """Augment an observation with privileged rigid-body truth for evaluator use."""
        if observation is None:
            observation = self.observe()
        if observation["source_epoch"] != self.source_epoch or observation["frame_id"] != self._steps:
            raise ValueError("evaluation requires an observation from the current step")
        velocity = np.empty(6)
        mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_BODY, self._cube, velocity, 0)
        obj = {"id": "red_cube", "position": self.data.xpos[self._cube].tolist(),
               "quaternion": self.data.xquat[self._cube, [1, 2, 3, 0]].tolist(),
               "linear": velocity[3:].tolist(), "angular": velocity[:3].tolist()}
        return {**observation, "object": obj, "contacts": [dict(c) for c in self._contact_state]}

    def capture(self, camera="base", *, depth=False):
        from .camera import CameraRig
        if self._rig is None:
            self._rig = CameraRig(self.model)
        return self._rig.capture(self.data, camera, frame_id=self._steps, source_epoch=self.source_epoch, depth=depth)

    def render(self, camera="base"):
        return self.capture(camera)["rgb"]

    def close(self):
        if self._rig is not None:
            self._rig.close()
            self._rig = None

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()
