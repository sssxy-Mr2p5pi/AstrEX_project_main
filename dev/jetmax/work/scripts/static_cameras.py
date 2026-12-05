"""Rendered camera observations for the stationary-base vision experiment.

No ROS imports or object/robot ground truth enter a frame packet. Camera
calibration comes from the same render product as the pixels. The base frame is
fixed for this experiment; movement invalidates captures rather than silently
using a transform from a different time.

Coordinator order: construct before reset; initialize after reset (or directly
in paused inspect); poll_requests before app/world update; after_render after
that update. USD jaw limits must be authored before the PhysX reset.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import re
import time
import uuid

import numpy as np

RESOLUTION = (320, 240)
OPTICAL_TO_USD = np.diag([1., -1., -1., 1.])
REQUEST_ID = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]{0,95}\Z")
MAX_REQUEST_BYTES = 2048
MAX_PENDING = 8
MAX_PACKETS = 256
PREVIEW_WARMUP_FRAMES = 60
REQUEST_TIMEOUT_S = 15.0


def optical_pose(position, forward, up):
    """Return parent_from_optical, with image x right, y down, z forward."""
    position = np.asarray(position, dtype=float)
    direction = np.asarray(forward, dtype=float)
    if position.shape != (3,) or direction.shape != (3,) or not np.isfinite([position, direction]).all():
        raise ValueError("Camera position and forward direction must be finite three-vectors")
    length = np.linalg.norm(direction)
    if length < 1e-12:
        raise ValueError("Camera forward direction is zero")
    z = direction / length
    x = np.cross(z, np.asarray(up, dtype=float))
    if np.linalg.norm(x) < 1e-10:
        raise ValueError("Camera forward direction and image-up axis are parallel")
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    pose = np.eye(4)
    pose[:3, :3] = np.column_stack((x, y, z))
    pose[:3, 3] = position
    return pose


def camera_specs(rgbd_mount="rotor"):
    from model_preview import urdf_pose

    if rgbd_mount not in ("rotor", "chassis"):
        raise ValueError("Unknown RGB-D mount: " + rgbd_mount)
    work = Path(__file__).resolve().parents[1]
    mounts = json.loads((work/"config/ros_static_vision.json").read_text())["camera_mounts"]
    specs = {}
    for name, parent, up in (("base", "arm_rotor", [0, 0, 1]),
                             ("wrist", "gripper_mount", [0, 0, -1]),
                             ("third", "/World", [0, 0, 1])):
        mount = mounts[name]
        pose = optical_pose(mount["position_m"], mount["forward_local"], up)
        if name == "base" and rgbd_mount == "chassis":
            profile = json.loads((work/"config/robot_profile.json").read_text())
            links, _ = urdf_pose(work/"models/jetmax_composite/robot_absolute.urdf",
                                 profile["initial_joint_positions"])
            parent = "arm_mount"
            pose = np.linalg.solve(links[parent], links["arm_rotor"] @ pose)
        specs[name] = {"parent": parent, "hfov_deg": mount["horizontal_fov_deg"],
                       "aperture": mount["horizontal_aperture"], "depth": name == "base",
                       "resolution": (640, 480) if name == "third" else RESOLUTION,
                       "parent_from_optical": pose}
    return specs


def fixed_jaw_positions(profile, width_m=.05):
    """Derive the geared-jaw angle from the frozen model's width equation."""
    geometry = profile["gripper_geometry"]
    if geometry["type"] != "geared_large":
        raise ValueError("Static lock requires the green large geared gripper")
    inward, down = geometry["contact_inward"], geometry["contact_down"]
    ratio = (width_m/2 - geometry["pivot_half_span"])/math.hypot(inward, down)
    if not math.isfinite(ratio) or not -1 <= ratio <= 1:
        raise ValueError("Invalid static jaw width")
    q = math.asin(ratio) + math.atan2(inward, down)
    limits = profile["joint_limits"]["gripper_drive"]
    if not limits["lower"] <= q <= limits["upper"]:
        raise ValueError("Static jaw angle is outside the model limits")
    mimic = profile["mimic_joints"]["gripper_opposite"]
    if mimic["joint"] != "gripper_drive":
        raise ValueError("Unexpected jaw mimic relation")
    return {"gripper_drive": q,
            "gripper_opposite": q*mimic["multiplier"] + mimic["offset"]}


def measured_pad_spacing(link_poses):
    """Distance between actual inner-face reference points, from PhysX links.

    PhysX link arrays are [x,y,z,qx,qy,qz,qw]. The frozen URDF pads are centred
    at y=-.015 (left) / +.015 (right), with 2 mm thickness and z=.066. Thus the
    inner faces use y=-.016 / +.016. These are physical link transforms, not
    commanded widths or TCP estimates. This scalar belongs only in independent
    scoring/guard telemetry, never in the observation transport packets.
    """
    points = []
    for name, local_y in (("gripper_left_finger", -.016),
                          ("gripper_right_finger", .016)):
        pose = np.asarray(link_poses[name], dtype=float)
        if pose.shape != (7,) or not np.isfinite(pose).all():
            raise ValueError("Invalid measured finger link pose")
        quat = pose[3:7]
        length = np.linalg.norm(quat)
        if not math.isclose(float(length), 1., abs_tol=1e-4):
            raise ValueError("Invalid measured finger quaternion")
        vector, scalar = quat[:3]/length, float(quat[3]/length)
        local = np.array([0., local_y, .066])
        rotated = local + 2*np.cross(vector, np.cross(vector, local) + scalar*local)
        points.append(pose[:3] + rotated)
    return float(np.linalg.norm(points[0]-points[1]))


def apply_static_jaw_lock(stage, robot_path, profile, width_m=.05):
    """Set equal revolute limits without removing named DOFs or changing profile.

    Initial profile positions must already match the requested lock. This avoids
    silently diverging from the profile hash accepted by the existing bridge.
    A coordinator command guard is still required for gripper and base commands.
    """
    from pxr import PhysxSchema, UsdPhysics
    positions = fixed_jaw_positions(profile, width_m)
    by_name = {p.GetName(): p for p in stage.Traverse()
               if str(p.GetPath()).startswith(robot_path + "/")
               and p.IsA(UsdPhysics.RevoluteJoint)}
    for name, q in positions.items():
        if not math.isclose(profile["initial_joint_positions"][name], q, abs_tol=1e-9):
            raise ValueError("Frozen initial pose differs from static lock: " + name)
        if name not in by_name:
            raise RuntimeError("Static jaw joint missing: " + name)
    readback = {}
    for name, q in positions.items():
        prim = by_name[name]
        joint = UsdPhysics.RevoluteJoint(prim)
        degrees = math.degrees(q)
        joint.CreateLowerLimitAttr(degrees)
        joint.CreateUpperLimitAttr(degrees)
        state = PhysxSchema.JointStateAPI.Apply(prim, "angular")
        state.CreatePositionAttr(degrees)
        state.CreateVelocityAttr(0.)
        drive = UsdPhysics.DriveAPI.Get(prim, "angular")
        if drive:
            drive.CreateTargetPositionAttr(degrees)
            drive.CreateTargetVelocityAttr(0.)
        low, high = joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get()
        if not (math.isclose(low, degrees, abs_tol=1e-5)
                and math.isclose(high, degrees, abs_tol=1e-5)):
            raise RuntimeError("Static lock USD readback mismatch")
        readback[name] = {"path": str(prim.GetPath()), "position_rad": q,
                          "lower_deg": low, "upper_deg": high,
                          "joint_type": prim.GetTypeName()}
    return {"nominal_width_m": width_m, "method": "equal_revolute_limits_before_reset",
            "named_dofs_preserved": True, "joints": readback,
            "runtime_joint_feedback_check_required": True}


def calibration_from_render(params, base_from_world, resolution=RESOLUTION):
    """Convert same-render Replicator camera parameters to CV calibration.

    cameraViewTransform is a USD row-vector WORLD-to-camera view matrix (the
    shipped translated-camera example contains -camera_translation). Transpose,
    invert, then apply the USD-to-optical axis change. Do not interpret the
    misleading CameraParams prose as a camera-to-world matrix.
    """
    width, height = np.asarray(params["renderProductResolution"], dtype=int)
    if (width, height) != resolution:
        raise ValueError("Unexpected rendered resolution")
    if not math.isclose(float(params["metersPerSceneUnit"]), 1., abs_tol=1e-7):
        raise ValueError("Camera world units must be metres")
    aperture = np.asarray(params["cameraAperture"], dtype=float)
    offset = np.asarray(params["cameraApertureOffset"], dtype=float)
    focal = float(params["cameraFocalLength"])
    if aperture.shape != (2,) or np.any(aperture <= 0) or focal <= 0:
        raise ValueError("Invalid rendered camera intrinsics")
    if not np.allclose(offset, 0., atol=1e-8):
        raise ValueError("Unexpected lens shift")
    K = np.array([[width*focal/aperture[0], 0., width/2.],
                  [0., height*focal/aperture[1], height/2.], [0., 0., 1.]])
    if "cameraProjection" in params:
        projection = np.asarray(params["cameraProjection"], dtype=float).reshape(4, 4)
        rendered_focal = np.abs(np.diag(projection)[:2]) * np.array([width, height])/2
        if not np.allclose(rendered_focal, np.diag(K)[:2], rtol=1e-3, atol=.05):
            raise ValueError("Rendered camera projection differs from authored pinhole calibration")
    world_from_usd = np.linalg.inv(np.asarray(params["cameraViewTransform"],
                                             dtype=float).reshape(4, 4).T)
    pose = np.asarray(base_from_world) @ world_from_usd @ OPTICAL_TO_USD
    if not (np.isfinite(K).all() and np.isfinite(pose).all()
            and np.allclose(pose[3], [0, 0, 0, 1], atol=1e-6)
            and np.allclose(pose[:3, :3].T @ pose[:3, :3], np.eye(3), atol=2e-5)
            and np.linalg.det(pose[:3, :3]) > .999):
        raise ValueError("Invalid rendered camera transform")
    return K, pose


def atomic_npz(path, packet):
    """Publish complete immutable files; existing request IDs are never replaced."""
    path = Path(path)
    tmp = path.with_name("." + path.name + "." + uuid.uuid4().hex + ".tmp")
    try:
        with tmp.open("xb") as stream:
            np.savez(stream, **packet)
            stream.flush()
        os.link(tmp, path)  # Atomic no-clobber publication on the same filesystem.
    finally:
        tmp.unlink(missing_ok=True)


def atomic_json(path, value):
    path = Path(path)
    tmp = path.with_name("." + path.name + "." + uuid.uuid4().hex + ".tmp")
    try:
        tmp.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")
        os.replace(tmp, path)
    finally:
        tmp.unlink(missing_ok=True)


def _cube(stage, path, position, size, rgb):
    from pxr import Gf, Sdf, UsdGeom, UsdShade
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.)
    cube.AddTranslateOp().Set(Gf.Vec3d(*position))
    cube.AddScaleOp().Set(Gf.Vec3f(*size))
    color = tuple(float(c)/255. for c in rgb)
    cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    material = UsdShade.Material.Define(stage, path + "/Material")
    shader = UsdShade.Shader.Define(stage, path + "/Material/Surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(1.)
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(material)
    return cube


class StaticVisionRig:
    """Two fixed-mount rendered cameras and bounded local request/response I/O."""
    office_lens = None
    engine_session = None

    def __init__(self, stage, robot_path, output, profile, rgbd_mount="rotor", *, office_optics=False):
        from isaacsim.sensors.camera import Camera
        from pxr import Gf, UsdGeom

        class FrameCamera(Camera):
            # Use the actual rendered-product event, including in paused inspect
            # where ReferenceTime and simulation time remain constant.
            def _data_acquisition_callback(sensor, event):
                parsed = sensor._sdg_interface.parse_rendered_simulation_event(
                    event.payload["product_path_handle"], event.payload["results"])
                if parsed[0] != sensor._render_product_path:
                    return
                super(FrameCamera, sensor)._data_acquisition_callback(event)
                sensor.capture_sequence += 1
                sensor.capture_monotonic = time.monotonic()

        self.stage, self.robot_path = stage, robot_path
        self.output = Path(output)/"vision"
        self.output.mkdir(parents=True, exist_ok=True)
        self.rgbd_mount = rgbd_mount
        self.specs = camera_specs(rgbd_mount)
        self.office_lens = None
        if office_optics:
            from office_camera import configure,optics
            configure(self.specs)
            self.office_lens=optics()['base']['intrinsics']
            self.score_dir=self.output.parent/'independent-frames'
            self.score_dir.mkdir(exist_ok=True)
        self.cameras, self.pending = {}, {}
        self.last_seen, self.preview_done = {}, set()
        self.packet_count, self.last_poll = 0, 0.
        self.response_owners, self.request_specs = {}, {}
        self.initialized = False
        self.last_error = None
        self._reported_error = None
        self.base_prim = stage.GetPrimAtPath(robot_path + "/" + profile["base_frame"])
        if not self.base_prim:
            raise RuntimeError("Camera base frame is absent")
        for name, spec in self.specs.items():
            parent = spec["parent"]
            parent_path = parent if parent.startswith("/") else robot_path + "/" + parent
            if not stage.GetPrimAtPath(parent_path):
                raise RuntimeError("Camera parent link is absent: " + parent_path)
            camera_path = parent_path + "/StaticVision_" + name
            camera_prim = UsdGeom.Camera.Define(stage, camera_path)
            camera_prim.AddTransformOp().Set(Gf.Matrix4d(
                (spec["parent_from_optical"] @ OPTICAL_TO_USD).T.tolist()))
            sensor = FrameCamera(prim_path=camera_path, name="static_vision_" + name,
                                 resolution=spec["resolution"], frequency=-1,
                                 annotator_device="cpu")
            sensor.capture_sequence, sensor.capture_monotonic = 0, 0.
            # RTX clamps extremely small authored focal lengths: USD 0.04
            # produced an effective 12.5x zoom in the first real inspect run.
            # Use a projection-equivalent scale safely above that floor. These
            # values define the ideal pinhole ratio, not physical lens dimensions.
            sensor.set_focal_length(spec["aperture"]/(2*math.tan(math.radians(spec["hfov_deg"])/2)))
            sensor.set_horizontal_aperture(spec["aperture"])
            sensor.set_clipping_range(.005, 3.)
            sensor.set_lens_aperture(0.)
            self.cameras[name] = sensor
            self.last_seen[name] = 0
            if name == "third":
                continue
            # USD cameras look along local -Z. The housing sits behind the lens,
            # inherits the camera transform, and can be inspected in the Stage tree.
            housing = _cube(stage, camera_path + "/Housing", [0., 0., .009],
                            [.022, .016, .014], (35, 39, 44))
            housing.GetPrim().SetCustomDataByKey("staticVisionVisualOnly", True)
        self.markers = []
        # Removed coloured VisionSurfaceMarker coatings so the gripper retains its native
        # green body and black rubber inner anti-slip pads (matching real hardware).

    def _world_from_base(self):
        from pxr import Usd, UsdGeom
        return np.asarray(UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(
            self.base_prim), dtype=float).T

    def initialize(self):
        if self.initialized:
            raise RuntimeError("Camera rig already initialized")
        self.world_from_base = self._world_from_base()
        self.base_from_world = np.linalg.inv(self.world_from_base)
        for sensor in self.cameras.values():
            sensor.initialize()
            sensor.attach_annotator("camera_params")
        self.cameras["base"].add_distance_to_image_plane_to_frame()
        if self.office_lens:
            for name in ('base','wrist'):
                self.cameras[name].attach_annotator('instance_id_segmentation')
        self.initialized = True
        atomic_json(self.output/"camera_manifest.json", self.describe())

    def describe(self):
        return {"schema": "jetmax.static_vision.camera_rig.v1",
                "resolution_wh": list(self.specs["base"]["resolution"]),
                "rgbd_mount": self.rgbd_mount,
                "base_factory_lens": self.office_lens,
                "preview_min_render_events": PREVIEW_WARMUP_FRAMES,
                "optical_axes": "+x right, +y down, +z forward",
                "depth_definition": "distance_to_image_plane, optical z metres",
                "base_frame": self.base_prim.GetName(),
                "base_condition": "stationary; any changed base transform rejects capture",
                "camera_calibration_source": "same_render_camera_params",
                "pinhole_authoring_scale": "fixed horizontal aperture per lens; focal length derived from requested horizontal FOV",
                "render_projection_consistency_check": True,
                "sim_time_source": "Camera ReferenceTime rendering_time; zero while inspect paused",
                "capture_monotonic_source": "host monotonic at new rendered product event",
                "packet_fields": ["rgb", "depth (base only)", "K", "base_from_optical",
                                  "sim_time", "frame_id", "camera", "capture_monotonic"],
                "cameras": {name: {"parent_link": spec["parent"],
                            "parent_from_optical": spec["parent_from_optical"].tolist(),
                            "resolution_wh": list(spec["resolution"]),
                            "horizontal_fov_deg": spec["hfov_deg"],
                            "vertical_fov_deg": math.degrees(2*math.atan(
                                math.tan(math.radians(spec["hfov_deg"])/2)*.75)),
                            "prim_path": self.cameras[name].prim_path,
                            "housing_prim_path": None if name == "third" else self.cameras[name].prim_path + "/Housing"}
                            for name, spec in self.specs.items()},
                "markers": self.markers,
                "bounds": {"max_pending": MAX_PENDING, "max_packets": MAX_PACKETS,
                           "request_timeout_s": REQUEST_TIMEOUT_S},
                "failure_case": "client may derive an occluded image; raw packet and fault provenance retained"}

    def _error(self, request_id, reason):
        self.last_error = str(reason)
        if (self.output/(request_id+".npz")).exists() or (self.output/(request_id+".error.json")).exists():
            return  # A terminal packet/error receipt is immutable.
        atomic_json(self.output/(request_id + ".error.json"),
                    {"request_id": request_id, "error": str(reason)})

    def poll_requests(self, sim_time=None):
        if not self.initialized:
            raise RuntimeError("Initialize camera rig before polling")
        now = time.monotonic()
        if now-self.last_poll < .02:
            return
        self.last_poll = now
        if not hasattr(self, 'response_owners'):
            self.response_owners, self.request_specs = {}, {}
        from itertools import islice
        paths = list(islice(self.output.glob("request-*.json"), MAX_PENDING))
        for path in paths:
            request_id = path.stem.removeprefix("request-")
            if not REQUEST_ID.fullmatch(request_id):
                path.unlink(missing_ok=True)
                continue
            known = request_id in self.request_specs
            owner = self.response_owners.get(request_id)
            # A parent error channel must never be another request's response.
            if owner not in (None, request_id):
                self.last_error = "Camera request ID is already reserved"
                path.unlink(missing_ok=True)
                continue
            if not known:
                if (len(self.request_specs) >= MAX_PACKETS or
                        (self.output/(request_id+".npz")).exists() or
                        (self.output/(request_id+".error.json")).exists()):
                    self.last_error = "Camera request ID unavailable"
                    path.unlink(missing_ok=True)
                    continue
                self.response_owners[request_id] = request_id
                self.request_specs[request_id] = None
            try:
                if path.is_symlink() or path.stat().st_size > MAX_REQUEST_BYTES:
                    raise ValueError("Request must be a small regular JSON file")
                request = json.loads(path.read_text())
                camera = request["camera"]
                if camera not in ("base", "wrist") or request.get("request_id", request_id) != request_id:
                    raise ValueError("Invalid camera or request identifier")
                response_ids = request.get("response_ids", [request_id])
                if (not isinstance(response_ids, list) or not 1 <= len(response_ids) <= 3
                        or any(not isinstance(value, str) or not REQUEST_ID.fullmatch(value) for value in response_ids)
                        or len(set(response_ids)) != len(response_ids)):
                    raise ValueError("Invalid bounded camera burst")
                signature = (camera, tuple(response_ids))
                if known:
                    if self.request_specs[request_id] != signature:
                        self.last_error = "Camera request ID reused with different contents"
                    continue  # Exact repeats are idempotent; altered repeats cannot poison the original.
                if any(self.response_owners.get(value) not in (None, request_id)
                       or (self.output/(value+".npz")).exists()
                       or (self.output/(value+".error.json")).exists() for value in response_ids):
                    raise ValueError("Camera burst response ID unavailable")
                if len(self.pending) >= MAX_PENDING:
                    raise ValueError("Camera request queue is full")
                if self.packet_count + len(response_ids) > MAX_PACKETS:
                    raise ValueError("Run camera packet limit reached")
                # Validate the whole batch before reserving any child response.
                for value in response_ids:
                    self.response_owners[value] = request_id
                self.request_specs[request_id] = signature
                self.pending[request_id] = {"camera": camera, "accepted": now,
                                           "next_sequence": self.cameras[camera].capture_sequence + 2,
                                           "response_ids": list(response_ids),
                                           "sim_time": float(sim_time or 0.)}
            except (ValueError, TypeError, KeyError, OSError) as exc:
                self.last_error = str(exc)
                if not known:
                    # No child IDs were reserved for rejected input. The client
                    # checks its own parent error instead of poisoning another
                    # pending/completed request's named response IDs.
                    self._error(request_id, exc)
            finally:
                path.unlink(missing_ok=True)

    def _packet(self, name):
        sensor = self.cameras[name]
        frame = sensor.get_current_frame()
        rgb = np.asarray(frame.get("rgb"))
        width, height = self.specs[name]["resolution"]
        if rgb.shape != (height, width, 4) or rgb.dtype != np.uint8:
            raise ValueError("RGB render is not ready")
        if float(np.std(rgb[:, :, :3])) < 1.:
            raise ValueError("RGB render is still blank")
        params = frame.get("camera_params")
        if not isinstance(params, dict) or "cameraViewTransform" not in params:
            raise ValueError("Camera calibration render is not ready")
        if not np.allclose(self._world_from_base(), self.world_from_base, atol=1e-7, rtol=0):
            raise RuntimeError("Stationary base moved; frame calibration invalid")
        if name not in self.preview_done and sensor.capture_sequence >= PREVIEW_WARMUP_FRAMES:
            # Preserve both raw rendered projection and authored lens values for
            # diagnosing renderer clamping without placing world truth in packets.
            diagnostic = {key: np.asarray(params[key]).tolist() for key in
                          ("cameraProjection", "cameraAperture", "cameraApertureOffset",
                           "cameraFocalLength", "renderProductResolution", "metersPerSceneUnit")
                          if key in params}
            diagnostic["frame_id"] = sensor.capture_sequence
            atomic_json(self.output/("render-calibration-"+name+".json"), diagnostic)
        K, pose = calibration_from_render(params, self.base_from_world, (width, height))
        stamp = float(frame["rendering_time"])
        if not math.isfinite(stamp) or stamp < 0:
            raise ValueError("Invalid camera simulation time")
        packet = {"rgb": rgb[:, :, :3].copy(), "K": K, "base_from_optical": pose,
                  "sim_time": np.float64(stamp), "frame_id": np.int64(sensor.capture_sequence),
                  "camera": np.str_(name), "capture_monotonic": np.float64(sensor.capture_monotonic)}
        if self.engine_session:
            packet.update(backend="isaac", sensor_origin="sim_isaac", engine_session=self.engine_session)
        if self.specs[name]["depth"]:
            depth = np.asarray(frame.get("distance_to_image_plane"))
            if depth.shape != (height, width):
                raise ValueError("Image-plane depth render is not ready")
            if np.count_nonzero(np.isfinite(depth) & (depth > 0) & (depth < 3.)) < 12:
                raise ValueError("Image-plane depth render has no usable surface")
            packet["depth"] = depth.astype(np.float32, copy=True)
        if self.office_lens and name in ('base','wrist'):
            from office_camera import instance_labels,sensor_packet,sensor_image
            labels=instance_labels(frame['instance_id_segmentation'])
            if name=='base':
                labels=sensor_image(labels,K,self.office_lens,categorical=True)
                sensor_packet(packet,self.office_lens)
            file=self.score_dir/(name+'-'+str(sensor.capture_sequence)+'.npz')
            if not file.exists():
                atomic_npz(file,dict(instances=labels,sim_time=packet['sim_time'],frame_id=packet['frame_id']))
        return packet

    def _preview(self, name, packet):
        from PIL import Image
        atomic_npz(self.output/("preview-"+name+".npz"), packet)
        path = self.output/("preview-"+name+".png")
        temp = path.with_name("." + path.name + ".tmp")
        Image.fromarray(packet["rgb"], "RGB").save(temp, format="PNG")
        os.replace(temp, path)
        self.preview_done.add(name)
        atomic_json(self.output/"capture_status.json", {
            "last_error": None, "preview_complete": sorted(self.preview_done)})

    def after_render(self, sim_time=None):
        if not self.initialized:
            return
        now = time.monotonic()
        for request_id, request in list(self.pending.items()):
            if now-request["accepted"] > REQUEST_TIMEOUT_S:
                self._error_pending(request_id, "Timed out waiting for a fresh complete render")
                del self.pending[request_id]
        for name, sensor in self.cameras.items():
            sequence = sensor.capture_sequence
            if sequence == self.last_seen[name]:
                continue
            self.last_seen[name] = sequence
            requests = [(key, item) for key, item in self.pending.items()
                        if item["camera"] == name and sequence >= item["next_sequence"]
                        and sensor.capture_monotonic > item["accepted"]
                        and (item["sim_time"] <= 0 or
                             float(sensor.get_current_frame()["rendering_time"]) > item["sim_time"])]
            # The first nonblank RTX frames still have unstable RGB edges.
            # Warm up the saved preview while serving fresh sensor requests on schedule.
            preview_due = name not in self.preview_done and sequence >= PREVIEW_WARMUP_FRAMES
            if sequence < 3 or (not requests and not preview_due):
                continue
            try:
                packet = self._packet(name)
            except (ValueError, RuntimeError) as exc:
                self.last_error = str(exc)
                if self.last_error != getattr(self, "_reported_error", None):
                    atomic_json(self.output/"capture_status.json", {
                        "last_error": self.last_error, "camera": name,
                        "preview_complete": sorted(self.preview_done)})
                    self._reported_error = self.last_error
                continue
            self.last_error = None
            if preview_due:
                self._preview(name, packet)
            for request_id, request in requests:
                if self.packet_count >= MAX_PACKETS:
                    self._error_pending(request_id, "Run camera packet limit reached")
                    del self.pending[request_id]
                    continue
                else:
                    response = self.output/(request["response_ids"].pop(0)+".npz")
                    atomic_npz(response, packet)
                    # Immutable human-readable frame archive, sharing bytes with
                    # the response. Multiple requests for one frame reuse it.
                    archive = self.output/(name+"-"+str(int(packet["frame_id"]))+".npz")
                    if not archive.exists():
                        os.link(response, archive)
                    self.packet_count += 1
                if request["response_ids"]:
                    request["next_sequence"] = sequence + 1
                    request["sim_time"] = float(packet["sim_time"])
                else:
                    del self.pending[request_id]

    def _error_pending(self, request_id, reason):
        for response_id in self.pending[request_id]["response_ids"]:
            self._error(response_id, reason)

    def close(self):
        for request_id in list(self.pending):
            self._error_pending(request_id, "Camera rig stopped")
        self.pending.clear()
        for sensor in self.cameras.values():
            sensor.destroy()

