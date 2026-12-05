"""Native fixed-wrist JetMax model derived from the validated MuJoCo assets."""
import hashlib
import json
import math
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import cv2
import mujoco
import numpy as np
ASSETS = Path(__file__).resolve().parents[1] / 'search_sim/assets/mjmodel'


def numbers(values):
    return " ".join(format(float(value), ".17g") for value in values)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _export_oriented_obj(src_obj: Path, dst_obj: Path, category: str) -> None:
    """Apply the exact centering + carton upright transform from office_metric_mesh.py while preserving UVs."""
    verts, uvs, face_tokens = [], [], []
    for line in src_obj.read_text().splitlines():
        parts = line.split()
        if not parts:
            continue
        if parts[0] == 'v':
            verts.append(list(map(float, parts[1:4])))
        elif parts[0] == 'vt':
            uvs.append(list(map(float, parts[1:3])))
        elif parts[0] == 'f':
            tokens = []
            for corner in parts[1:]:
                subs = corner.split('/')
                v_i = subs[0]
                vt_i = subs[1] if len(subs) > 1 and subs[1] else None
                tokens.append(f'{v_i}/{vt_i}' if vt_i else v_i)
            face_tokens.append(tokens)
    v = np.asarray(verts, dtype=float)
    v -= (v.max(0) + v.min(0)) / 2
    if category == 'carton':
        rect = cv2.minAreaRect(v[:, :2].astype('float32'))
        corners = cv2.boxPoints(rect)
        edges = np.roll(corners, -1, axis=0) - corners
        long = edges[np.argmax(np.linalg.norm(edges, axis=1))]
        long = long / np.linalg.norm(long)
        v[:, :2] = v[:, :2] @ np.array([[long[0], -long[1]], [long[1], long[0]]])
        if np.ptp(v[:, 2]) < np.ptp(v[:, 1]):
            v = v[:, [0, 2, 1]] * np.array([1.0, -1.0, 1.0])
    v -= (v.max(0) + v.min(0)) / 2
    lines = [f'v {row[0]:.10g} {row[1]:.10g} {row[2]:.10g}' for row in v]
    lines.extend(f'vt {uv[0]:.10g} {uv[1]:.10g}' for uv in uvs)
    lines.extend('f ' + ' '.join(toks) for toks in face_tokens)
    dst_obj.write_text('\n'.join(lines) + '\n')


def make_model(work, directory, scene, profile):
    source = ASSETS / "jetmax.xml"
    root = ET.parse(source).getroot()
    if profile["arm_joint_names"] != ["arm_base", "arm_shoulder", "arm_elbow"]:
        raise ValueError("Expected the fixed-wrist profile")
    if profile["fixed_gripper_installation"]["yaw_rad"] != 0:
        raise ValueError("Expected the zero-angle installation")
    original = json.loads((ASSETS / "robot_profile.json").read_text())
    for attr in ("gripper_geometry", "mimic_joints", "base", "arm_mount"):
        if profile[attr] != original[attr]:
            raise ValueError(f"Profile differs from the source model: {attr}")
    for name, limits in profile["joint_limits"].items():
        if limits != original["joint_limits"][name]:
            raise ValueError(f"Source limits changed for {name}")

    root.find("compiler").set("meshdir",str((ASSETS / "meshes").resolve()))
    rotor = root.find(".//body[@name='tool_rotor']")
    rotor.remove(rotor.find("joint[@name='tool_yaw']"))
    motors = root.find("actuator")
    motors.remove(motors.find("position[@joint='tool_yaw']"))
    # These drives implement the source PD law with endpoint velocities. MuJoCo
    # solves the constrained mechanism once per physical tick. The preview of
    # accelerations used in the bounded torque solve never advances the state.
    for motor in motors.findall("position"):
        motor.tag = "motor"
        for attr in ("kp", "kv", "ctrlrange"):
            del motor.attrib[attr]
    root.remove(root.find("keyframe"))
    # Step scanned office convex hulls at 480 Hz (4 substeps per 120 Hz tick)
    # matching Gazebo's source_mjcf_pads 960 Hz solver rate and eliminating elliptic-cone jitter.
    hz = scene["physics"]["step_hz"]
    if hz not in (120, 240, 480):
        raise ValueError("Unsupported matrix frequency")
    substeps = 4 if 'office_scan' in scene else 1
    root.find("option").set("timestep",numbers([1/(hz * substeps)]))
    world = root.find("worldbody")
    world.remove(world.find("body[@name='place_region']"))
    if not scene["neighbor"]:
        world.remove(world.find("body[@name='test_obstacle']"))
    obj = world.find("body[@name='red_cube']")
    length, width, height = scene["dimensions_m"]
    geom = obj.find("geom")
    material=scene['physics']
    mass = material.get('mass_kg',float(obj.find('inertial').get('mass')))
    if 'pad_stiffness_n_m' in material:
        from grasp_strategy_physics import validate_physics
        validate_physics(material)
        obj.find('inertial').set('mass',numbers([mass]))
        obj.find('inertial').set('pos',numbers(material.get('com_offset_m',[0.,0.,0.])))
        # Explicit pairs fix the sliding coefficient under MuJoCo's max-friction mixing rule.
        for side in ('left','right'):
            pad='gripper_'+side+'_finger_collision_0'
            ET.SubElement(root.find('contact'),'pair',geom1=pad,geom2='red_cube',
                condim='4',friction=numbers([material['mu'],material['mu'],.005,.0001,.0001]))
        root.find('option').set('cone','elliptic')
    if 'office_scan' in scene:
        scan = scene['office_scan']
        inst = scan['instances'][0]
        usd_dir = Path(inst['usd']).parent
        src_obj = usd_dir / 'scan.obj'
        if not src_obj.is_file():
            raise FileNotFoundError(f'Missing scan.obj for {inst["id"]}: {src_obj}')
        dst_obj = (directory / 'oriented.obj').resolve()
        _export_oriented_obj(src_obj, dst_obj, inst['category'])
        tex_dst = (directory / 'obj_tex.png').resolve()
        albedo_src = usd_dir / 'albedo.png'
        diffuse_src = usd_dir / 'diffuse.jpg'
        if albedo_src.is_file():
            shutil.copyfile(albedo_src, tex_dst)
        elif diffuse_src.is_file():
            img = cv2.imread(str(diffuse_src))
            if img is None or not cv2.imwrite(str(tex_dst), img):
                raise RuntimeError(f'Failed to convert texture to PNG: {diffuse_src}')
        else:
            raise FileNotFoundError(f'Missing texture for {inst["id"]} in {usd_dir}')

        asset_el = root.find('asset')
        ET.SubElement(asset_el, 'texture', name='obj_tex', type='2d', file=str(tex_dst))
        ET.SubElement(asset_el, 'material', name='obj_mat', texture='obj_tex', specular='0.15', shininess='0.2')
        ET.SubElement(asset_el, 'mesh', name='obj_mesh', file=str(dst_obj))

        obj.remove(geom)
        ET.SubElement(obj, 'geom', name='red_cube_vis', type='mesh', mesh='obj_mesh', material='obj_mat', **{'class': 'visual'})
        ET.SubElement(obj, 'geom', name='red_cube', type='mesh', mesh='obj_mesh', **{'class': 'collision'})

        inertia = [mass*(a*a+b*b)/12 for a,b in ((width,height),(length,height),(length,width))]
        obj.find('inertial').set('mass', numbers([mass]))
        obj.find('inertial').set('diaginertia', numbers(inertia))

        from office_scene import tray_fixture
        base_body = world.find("body[@name='base_link']")
        root_z = float(base_body.get('pos', '0 0 0').split()[2])
        support = float(scan['support_base_m'])
        tray = tray_fixture(support)
        table_body = world.find("body[@name='table']")
        table_body.set('pos', numbers(np.asarray(tray['position'], dtype=float) + np.array([0.0, 0.0, root_z])))
        table_geom = table_body.find('geom')
        table_geom.set('size', numbers(np.asarray(tray['dimensions'], dtype=float) / 2.0))
        table_geom.set('rgba', '0.22 0.14 0.10 1')

        obj.set('pos', numbers([*scene['world_xy_m'], root_z + support + height / 2.0 + 0.0001]))
        half_angle = math.radians(scene['yaw_deg']) / 2.0
        obj.set('quat', numbers([math.cos(half_angle), 0.0, 0.0, math.sin(half_angle)]))

        cam_pair = json.loads((work / 'config/office_camera_pair.json').read_text())['base']['intrinsics']
        cam_w, cam_h = int(cam_pair['width']), int(cam_pair['height'])
        cam_fovy = math.degrees(2.0 * math.atan(cam_h / (2.0 * float(cam_pair['fy']))))
        cam_base = root.find(".//camera[@name='base']")
        cam_base.set('resolution', f'{cam_w} {cam_h}')
        cam_base.set('fovy', numbers([cam_fovy]))
        vis_el = root.find('visual')
        if vis_el is None:
            vis_el = ET.SubElement(root, 'visual')
        glob_el = vis_el.find('global')
        if glob_el is None:
            glob_el = ET.SubElement(vis_el, 'global')
        glob_el.set('offwidth', str(max(cam_w, int(glob_el.get('offwidth', '0')))))
        glob_el.set('offheight', str(max(cam_h, int(glob_el.get('offheight', '0')))))
    else:
        if scene["shape"] == "box":
            size = [length/2, width/2, height/2]
            inertia = [mass*(a*a+b*b)/12 for a,b in ((width,height),(length,height),(length,width))]
        elif scene["shape"] == "cylinder" and length == width:
            radius = width/2
            size = [radius,height/2]
            inertia = [mass*(3*radius**2+height**2)/12]*2+[mass*radius**2/2]
        else:
            raise ValueError("Unsupported matrix object")
        geom.set("type",scene["shape"])
        geom.set("size",numbers(size))
        obj.find("inertial").set("diaginertia",numbers(inertia))
        obj.set("pos",numbers([*scene["world_xy_m"],.15+height/2]))
        half_angle = math.radians(scene["yaw_deg"])/2
        obj.set("quat",numbers([math.cos(half_angle),0,0,math.sin(half_angle)]))

    # Strip coloured finger sticker coatings in memory and render inner rubber pads matte black.
    for side in ('left', 'right'):
        finger = root.find(f".//body[@name='gripper_{side}_finger']")
        marker = finger.find(f"geom[@name='{side}_finger_marker']")
        if marker is not None:
            finger.remove(marker)
        pad = finger.find(f"geom[@name='gripper_{side}_finger_visual_19']")
        if pad is not None:
            pad.set('rgba', '0.12 0.13 0.14 1')

    model_path = directory/"mujoco_scene.xml"
    model_path.write_bytes(ET.tostring(root,encoding="utf-8",xml_declaration=True))
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    for name, value in profile["initial_joint_positions"].items():
        joint = model.joint(name)
        data.qpos[joint.qposadr[0]] = value
        actuator = mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_ACTUATOR,name)
        if actuator >= 0:
            data.ctrl[actuator] = 0.
    mujoco.mj_forward(model,data)
    return model, data


class Physics:
    def __init__(self, work, directory, profile, scene):
        self.model,self.data = make_model(work,directory,scene,profile)
        model = self.model
        self.names = [model.joint(i).name for i in range(model.njnt)
                      if model.jnt_type[i] != mujoco.mjtJoint.mjJNT_FREE]
        if set(self.names) != set(profile["initial_joint_positions"]):
            raise ValueError("Compiled DOFs differ from fixed-wrist profile")
        self.qadr = [model.joint(n).qposadr[0] for n in self.names]
        self.vadr = [model.joint(n).dofadr[0] for n in self.names]
        self.motors = {n:model.actuator(n).id for n in profile["arm_joint_names"]+profile["gripper_joint_names"]}
        self.limits = profile["joint_limits"]
        self.speed = {n:self.limits[n]["velocity"] for n in self.motors}
        self.speed["gripper_drive"] = min(self.speed["gripper_drive"],profile["gripper_velocity"])
        self.mimics = profile["mimic_joints"]
        names = list(self.motors)
        self.ids = np.array(list(self.motors.values()))
        self.motor_pos = [model.joint(n).qposadr[0] for n in names]
        self.motor_vel = [model.joint(n).dofadr[0] for n in names]
        self.kp = np.array([scene["physics"].get("jaw_kp",6.) if n == "gripper_drive" else 80. for n in names])
        self.kd = np.array([scene["physics"].get("jaw_kd",.25) if n == "gripper_drive" else 5. for n in names])
        self.ref = self.data.qpos[self.motor_pos].copy()
        self.targets = dict(zip(names,self.ref))
        self.max_torque_residual = 0.
        self.max_solver_iterations = 0
        self.object = model.body("red_cube").id
        self.tcp = model.body("tool_tcp").id
        self.fingers = [model.body(f"gripper_{side}_finger").id for side in ("left","right")]
        self.force = np.empty(6)
        self.velocity = np.empty(6)
        self.contacts = {}
        self.tick = 0
        self.substeps = 4 if 'office_scan' in scene else 1
        self.max_mimic = 0.
        self.report_names = {}
        for i in range(model.ngeom):
            body = model.geom_bodyid[i]
            name = model.body(body).name if body else model.geom(i).name
            self.report_names[i] = {
                "red_cube":"/World/Task/Object", "table":"/World/Task/Table",
                "test_obstacle":"/World/Task/Obstacle", "ground":"/World/defaultGroundPlane/GroundPlane"
            }.get(name,"/World/JetMax/"+name)

    def observed(self):
        q = dict(zip(self.names,self.data.qpos[self.qadr].tolist()))
        dq = dict(zip(self.names,self.data.qvel[self.vadr].tolist()))
        if not np.isfinite(self.data.qpos).all() or not np.isfinite(self.data.qvel).all():
            raise RuntimeError("Nonfinite MuJoCo state")
        if max(map(abs,dq.values())) > 50:
            raise RuntimeError("Unstable engine joint velocity")
        if self.data.time > .5:
            worst = max(abs(q[n]-q[v["joint"]]*v["multiplier"]-v["offset"]) for n,v in self.mimics.items())
            self.max_mimic = max(self.max_mimic,worst)
            if worst > .03:
                raise RuntimeError(f"Mimic residual {worst:.6g} rad exceeds original 0.03 rad gate")
        return q,dq

    def contact_rows(self):
        current = {}
        step = self.model.opt.timestep * self.substeps
        for i,contact in enumerate(self.data.contact):
            if contact.efc_address < 0:
                continue
            mujoco.mj_contactForce(self.model,self.data,i,self.force)
            magnitude = float(np.linalg.norm(self.force[:3])*step)
            if magnitude <= 1e-8:
                continue
            pair = tuple(sorted((self.report_names[contact.geom1],self.report_names[contact.geom2])))
            current[pair] = current.get(pair,0.)+magnitude
        for pair, impulse in current.items():
            self.contacts[pair] = (self.data.time,impulse)
        # Same 50 ms contact-report retention window as the source physics hook.
        self.contacts = {k:v for k,v in self.contacts.items() if self.data.time-v[0]<=.05}
        return [dict(body0=a,body1=b,impulse_ns=v[1]) for (a,b),v in self.contacts.items()]

    def body_pose(self, body):
        return (self.data.xpos[body].tolist(), self.data.xquat[body,[1,2,3,0]].tolist())

    def object_state(self):
        mujoco.mj_objectVelocity(self.model,self.data,mujoco.mjtObj.mjOBJ_BODY,self.object,self.velocity,0)
        pos, quat = self.body_pose(self.object)
        return dict(id="red_cube",position=pos,quaternion=quat,
                    linear=self.velocity[3:].tolist(),angular=self.velocity[:3].tolist())

    def step(self, action):
        if any(action["base_twist"]):
            raise RuntimeError("Nonzero base velocity in fixed-base trial")
        commands = action["joint_targets"]
        if set(commands)-self.motors.keys():
            raise ValueError("Unexpected actuator target")
        self.targets.update(commands)
        cap = np.array([float(action["effort_limits"][n]) for n in self.motors])
        if any(not 0 <= effort <= self.limits[n]["effort"]+1e-7
               for effort,n in zip(cap,self.motors)):
            raise ValueError("Drive effort exceeds profile")
        self.model.actuator_forcerange[self.ids] = np.column_stack((-cap,cap))
        dt = self.model.opt.timestep
        rate = np.array([self.speed[n] for n in self.motors])
        targets = np.array([self.targets[n] for n in self.motors])
        for _ in range(self.substeps):
            self.ref += np.clip(targets-self.ref,-rate*dt,rate*dt)
            self._solve_drive_torques(cap)
            mujoco.mj_step(self.model,self.data)
        mujoco.mj_forward(self.model,self.data)
        self.tick += 1

    def _solve_drive_torques(self, cap):
        # Solve tau = clip(Kp*(r-q_next)-Kd*v_next, -limit, limit).
        # Semi-implicit Euler gives v_next=v+h*a(q,v,tau), q_next=q+h*v_next.
        # Velocity/position are frozen throughout all forward dynamics evaluations.
        model, data = self.model,self.data
        dt = model.opt.timestep
        scale = (self.kd+dt*self.kp)*dt
        demand = self.kp*(self.ref-data.qpos[self.motor_pos])-(self.kd+dt*self.kp)*data.qvel[self.motor_vel]

        def evaluate(torque):
            data.ctrl[self.ids] = torque
            mujoco.mj_forwardSkip(model,data,mujoco.mjtStage.mjSTAGE_VEL,1)
            gradient = (torque-demand)/scale+data.qacc[self.motor_vel]
            residual = torque-np.clip(torque-scale*gradient,-cap,cap)
            return gradient,residual

        torque = np.clip(data.ctrl[self.ids],-cap,cap)
        for iteration in range(20):
            gradient,residual = evaluate(torque)
            norm = np.linalg.norm(residual)
            if max(abs(residual)) < 2e-5:
                self.max_torque_residual = max(self.max_torque_residual,float(max(abs(residual))))
                self.max_solver_iterations = max(self.max_solver_iterations,iteration+1)
                return
            locked = ((torque<=-cap+1e-8)&(gradient>=0))|((torque>=cap-1e-8)&(gradient<=0))|(cap==0)
            free = np.flatnonzero(~locked)
            jacobian = np.empty((len(free),len(free)))
            for j,axis in enumerate(free):
                inc = 1e-5 if torque[axis] < cap[axis]-2e-5 else -1e-5
                shifted = torque.copy()
                shifted[axis] = np.clip(shifted[axis]+inc,-cap[axis],cap[axis])
                inc = shifted[axis]-torque[axis]
                next_gradient,_ = evaluate(shifted)
                jacobian[:,j] = (next_gradient[free]-gradient[free])/inc
            direction = np.zeros_like(torque)
            direction[free] = np.linalg.solve(jacobian,-gradient[free])
            for attempt in range(12):
                candidate = np.clip(torque+direction*(.5**attempt),-cap,cap)
                _,new_residual = evaluate(candidate)
                if np.linalg.norm(new_residual) < norm:
                    torque = candidate
                    break
            else:
                # Dry friction and switching contacts produce nonsmooth derivatives.
                # Solve the four bounded scalar equations in sequence in that case.
                for axis in free:
                    low,high = -cap[axis],cap[axis]
                    for _ in range(20):
                        torque[axis] = (low+high)*.5
                        value,_ = evaluate(torque)
                        if value[axis] < 0:
                            low = torque[axis]
                        else:
                            high = torque[axis]
        raise RuntimeError(f"Bounded implicit drive did not converge: {residual.tolist()} N m")
