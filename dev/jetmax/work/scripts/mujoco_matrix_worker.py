"""Run the fixed-wrist visual-grasp matrix against native MuJoCo dynamics."""
import argparse
import json
import os
from pathlib import Path
import signal
import sys

# Use the same NumPy ABI as Jazzy's cv_bridge and the system OpenCV build.
sys.path.insert(0, "/usr/lib/python3/dist-packages")
os.environ.setdefault("MUJOCO_GL","egl")

import mujoco
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'search_sim/mujoco_support'))
from camera import CameraRig
from mujoco_matrix_model import ASSETS, Physics, digest


class MatrixEngine:
    def __init__(self, work, run, scene, profile):
        self.physics = Physics(work,run,profile,scene)
        self.rig = CameraRig(self.physics.model)
        self.captures = {name:0 for name in ("base","wrist","third")}
        self.profile = profile
        self.run = run
        model = self.physics.model
        assets = {p.name:digest(p) for p in sorted((ASSETS/"meshes").iterdir()) if p.is_file()}
        self.readback = {
            "engine":"MuJoCo", "version":mujoco.__version__, "fixed_wrist":True,
            "physics_hz":1/model.opt.timestep, "substeps_per_physics_tick":self.physics.substeps,
            "control_tick_hz":1/(model.opt.timestep * self.physics.substeps),
            "solver":mujoco.mjtSolver(model.opt.solver).name,
            "iterations":model.opt.iterations,"integrator":mujoco.mjtIntegrator(model.opt.integrator).name,
            "cone":mujoco.mjtCone(model.opt.cone).name, "impratio":model.opt.impratio,
            "ndof_robot":len(self.physics.names), "robot_dof_names":self.physics.names,
            "gripper_zero_installation_rad":0.,
            "object_finger_pair_frictions":model.pair_friction.tolist(),
            "object_geom":mujoco.mjtGeom(model.geom("red_cube").type.item()).name,
            "object_mass_kg":float(model.body("red_cube").mass[0]),
            "object_principal_inertias_kg_m2":model.body("red_cube").inertia.tolist(),
            "drive_law":"bounded implicit PD, one native mj_step per timestamp; no integration during force solve",
            "drive_gains":{name:{"kp":float(kp),"kd":float(kd)}
                           for name,kp,kd in zip(self.physics.motors,self.physics.kp,self.physics.kd)},
            "velocity_reference_limits_rad_s":self.physics.speed,
            "initial_force_limits_nm":{n:self.physics.limits[n]["effort"] for n in self.physics.motors},
            "mimic_gate_rad":.03,"torque_equation_tolerance_nm":2e-5,
            "sensor_origin":"sim_mujoco", "mesh_sha256":assets,
        }

    def state(self):
        p = self.physics
        q,dq = p.observed()
        tcp, orientation = p.body_pose(p.tcp)
        base = p.data.body("base_link")
        rotation = base.xmat.reshape(3,3)
        yaw = float(np.arctan2(rotation[1,0],rotation[0,0]))
        left,right = p.fingers
        left_point = p.data.xpos[left]+p.data.xmat[left].reshape(3,3)@np.array([0.,-.016,.066])
        right_point = p.data.xpos[right]+p.data.xmat[right].reshape(3,3)@np.array([0.,.016,.066])
        return {
            "sim_time":float(p.data.time), "positions":q, "velocities":dq,
            "root_pose":[*base.xpos[:2].tolist(),yaw], "root_linear":[0.,0.,0.],
            "root_angular":[0.,0.,0.], "object":p.object_state(), "tcp_pose":[*tcp,*orientation],
            "pad_spacing_m":float(np.linalg.norm(left_point-right_point)),
            "contacts":p.contact_rows(), "sensor_origin":"sim_mujoco",
            "drive_targets_rad":dict(zip(p.motors,map(float,p.ref))),
            "forces_nm":dict(zip(p.motors,map(float,p.data.actuator_force[p.ids]))),
            "effort_limits_nm":dict(zip(p.motors,map(float,p.model.actuator_forcerange[p.ids,1]))),
        }

    def step(self,joint_targets,effort_limits):
        self.physics.step(dict(joint_targets=joint_targets,effort_limits=effort_limits,base_twist=(0.,0.,0.)))

    def remove_empty_fixture(self):
        # Only the explicit empty negative fixture can invoke this reset.
        p = self.physics
        joint = p.model.body('red_cube').jntadr[0]
        offset = p.model.jnt_qposadr[joint]
        p.data.qpos[offset:offset+3] = [-.7,.6,.07]
        p.data.qvel[p.model.jnt_dofadr[joint]:p.model.jnt_dofadr[joint]+6] = 0
        mujoco.mj_forward(p.model,p.data)

    def capture(self,camera):
        p = self.physics
        self.captures[camera] += 1
        frame = self.rig.capture(p.data,camera,frame_id=self.captures[camera],depth=camera=="base")
        packet = {name:frame[name] for name in ("rgb","K","base_from_optical","sim_time","frame_id","camera")}
        if camera=="base":
            packet["depth"] = frame["depth"]
            packet["distortion"] = np.zeros(5, dtype=float)
        packet["capture_monotonic"] = frame["capture_monotonic_ns"]/1e9
        packet["sensor_origin"] = "sim_mujoco"
        return packet

    def close(self):
        self.rig.close()
        from static_cameras import atomic_json
        p = self.physics
        atomic_json(self.run/"mujoco_diagnostics.json",dict(
            physics_steps=p.tick,sim_time_s=p.data.time,max_mimic_error_rad=p.max_mimic,
            max_drive_equation_residual_nm=p.max_torque_residual,
            max_drive_solver_iterations=p.max_solver_iterations, captured=self.captures))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    parser.add_argument("--work",type=Path,default=Path(__file__).resolve().parents[1])
    parser.add_argument("--gui",action="store_true")
    args = parser.parse_args()
    if os.environ.get("ROS_DOMAIN_ID") != "74" or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE")!="LOCALHOST":
        raise SystemExit("MuJoCo matrix requires ROS domain 74 and localhost discovery")
    work,run = args.work.resolve(),args.run.resolve()
    sys.path[:0] = [str(work/"scripts"),str(work/"python"),str(work/"ros2_ws/src/jetmax_sim_bridge")]
    from matrix_worker_io import run_matrix_backend
    model_dir = run.parent/"fixed_wrist"
    profile = json.loads((model_dir/"robot_profile.json").read_text())
    scene = json.loads((run/"scene.json").read_text())
    stop = False

    def stopped(_sig,_frame):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT,stopped)
    signal.signal(signal.SIGTERM,stopped)
    engine = MatrixEngine(work,run,scene,profile)
    try:
        paths = {"fixed_urdf":model_dir/"robot_absolute.urdf",
                 "mujoco_xml":run/"mujoco_scene.xml","mujoco_source_xml":ASSETS/"jetmax.xml",
                 "worker":Path(__file__),"model_builder":Path(__file__).with_name("mujoco_matrix_model.py")}
        run_matrix_backend(run,work,"mujoco",engine,paths,gui=args.gui,shutdown=lambda:stop)
    finally:
        engine.close()


if __name__ == "__main__":
    main()
