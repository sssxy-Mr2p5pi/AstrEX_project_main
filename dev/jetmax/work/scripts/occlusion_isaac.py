"""Headless controlled acquisition or physics-free replay of the reviewed JetMax scene."""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import time
import traceback

import numpy as np

from static_session import WORK, ARTIFACTS, CHECKOUT, save, scene_identity, validate_approval


def reviews():
    result = {}
    for mount in ("rotor", "chassis"):
        candidates = sorted(ARTIFACTS.glob("*-preview-" + mount + "/scene-acceptance.json"))
        path = validate_approval(candidates[-1], scene_identity(mount))
        result[mount] = path.parent
    return result


def motion(app, stage, run, spec):
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleRigidPrim
    from simulation import JetMaxSimulation
    from pxr import Gf, UsdGeom
    from static_cameras import apply_static_jaw_lock

    class Recorder(JetMaxSimulation):
        def apply_guarded_step(self, sim_time, dt):
            super().apply_guarded_step(sim_time, dt)
            pos, wxyz = self.object.get_world_pose()
            stamps.append(sim_time)
            links.append(np.stack(list(self.link_poses.values())))
            objects.append([*pos, *wxyz[1:], wxyz[0]])
            roots.append(self.last_root.copy())

    profile = json.loads((WORK/"config/robot_profile.json").read_text())
    world = World(stage_units_in_meters=1., physics_dt=1/120, rendering_dt=1/30)
    world.scene.add(SingleRigidPrim("/World/Task/Object", name="object"))
    robot = "/World/JetMax"
    root = UsdGeom.Xformable(stage.GetPrimAtPath(robot))
    x, y, yaw = spec["spawn"]
    op = root.MakeMatrixXform()
    matrix = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(yaw)))
    matrix.SetTranslateOnly(Gf.Vec3d(x, y, .005))
    op.Set(matrix)
    save(run/"jaw-lock.json", apply_static_jaw_lock(stage, robot, profile))
    control = Recorder(world, profile, robot, run, fixture=spec.get("fixture"))
    stamps, links, objects, roots = [], [], [], []
    control.start()
    try:
        step = 1/120
        deadline = time.monotonic()
        start = deadline
        while not (run/"finish").exists() and app.is_running():
            if time.monotonic()-start > 210:
                raise TimeoutError("control client deadline")
            world.step(render=False)
            if control.failure:
                raise RuntimeError("physics callback failed") from control.failure
            deadline = max(deadline + step, time.monotonic())
            time.sleep(max(0, deadline-time.monotonic()))
    finally:
        np.savez_compressed(run/"trajectory.npz", t=stamps, names=control.link_names,
                            links=links, root=roots, **{("object_pose" if "fixture" in spec else "cube"): objects})
        control.close()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=("motion","chassis","rotor","desk-motion","desk-rotor"))
    p.add_argument("run", type=Path)
    args = p.parse_args()
    run = args.run.resolve()
    if CHECKOUT != Path.cwd() or not run.is_relative_to(WORK.parent/"evidence/static-vision"):
        raise ValueError("Unexpected checkout or output")
    with (WORK/"isaac.lock").open("a+") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        desk=args.mode.startswith("desk-")
        controlling=args.mode in ("motion","desk-motion")
        if desk:
            from desk_scene import validate_model
            validate_model()
        previews = {} if desk else reviews()
        spec = json.loads((run/"program.json").read_text())
        from isaacsim import SimulationApp
        app = SimulationApp(dict(headless=True, renderer="RayTracedLighting", anti_aliasing=0,
                sync_loads=True, width=640, height=480,
                extra_args=["--/app/settings/persistent=0","--/persistent/physics/visualizationDisplayJoints=0",
                            "--/app/viewport/createCameraModelRep=0"]),
                experience=str(Path(os.environ["ASTREX_ISAAC_LAB_ROOT"])/"apps/isaaclab.python.kit"))
        try:
            from isaacsim.core.utils.extensions import enable_extension
            import omni.usd
            import carb.settings
            from pxr import Usd, UsdGeom
            enable_extension("isaacsim.ros2.bridge" if controlling else "isaacsim.sensors.camera")
            app.update()
            for setting in ("reflections","indirectDiffuse","ambientOcclusion","translucency"):
                carb.settings.get_settings().set("/rtx/"+setting+"/enabled", False)
            ctx = omni.usd.get_context()
            ctx.new_stage()
            stage = ctx.get_stage()
            if desk:
                if spec.get("scene") != "office_desk_mug":
                    raise ValueError("Desk mode requires an office program")
                from desk_scene import compose
                compose(stage,run,spec,visual=not controlling)
            else:
                scene = Path(spec["control_scene"]) if controlling else previews[args.mode]/"jetmax_mecanum_lab.usda"
                stage.GetRootLayer().subLayerPaths.append(str(scene))
            UsdGeom.SetStageMetersPerUnit(stage, 1.)
            UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
            app.update()
            if controlling:
                motion(app, stage, run, spec)
            else:
                from occlusion_render import render
                render(app, stage, run, args.mode, previews.get(args.mode))
        except BaseException:
            (run/(args.mode+"-error.txt")).write_text(traceback.format_exc())
            raise
        finally:
            app.close()

if __name__=="__main__":
    main()

