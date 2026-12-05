"""Render strictly 200 pad-free fixed-base-angle YOLO-seg images in Isaac Sim.

Produces 160 train frames from the 12 train assets and 40 val frames from the
6 val assets (zero test-asset leakage), labeling:
  0: sim_block, 1: sim_cylinder, 2: office_cup, 3: office_bottle, 4: small_carton,
  5: gripper_left, 6: gripper_right
alongside val RGB-D/pose sidecars (`sensor/val/*.npz`) and binary masks
(`scorer/val/*.npz`) for quantitative 2D px and 3D mm edge auditing.
"""
from __future__ import annotations

import argparse
from collections import Counter
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys

import numpy as np

WORK = Path(__file__).resolve().parents[1]
ASSETS_JSON = WORK / 'artifacts/sim/20261204-office-formal-w4qhhu83/office-assets/metric-assets.json'
NAMES = [
    'sim_block',
    'sim_cylinder',
    'office_cup',
    'office_bottle',
    'small_carton',
    'gripper_left',
    'gripper_right',
]
OBJ_LABELS = {'cup': 2, 'bottle': 3, 'carton': 4}
PHASES = ('coarse_hover', 'descend_open', 'mid_close', 'tight_touch', 'pre_lift_occluded')


def _default_counts(n_assets: int, total: int) -> list[int]:
    base, rem = divmod(total, n_assets)
    return [base + (1 if i < rem else 0) for i in range(n_assets)]


def build_scene_specs(assets: list[dict], profile: dict, seed: int = 20261205) -> list[dict]:
    """Build strictly 160 train (12 train assets) + 40 val (6 val assets) scenes."""
    sys.path.insert(0, str(WORK / 'python'))
    from jetmax_core import geometry_from_spec
    from jetmax_core.kinematics import ArmGeometry, ArmLimits, JetMaxKinematics

    train_assets = [a for a in assets if a['split'] == 'train']
    val_assets = [a for a in assets if a['split'] == 'val']
    test_assets = [a for a in assets if a['split'] == 'test']
    train_ids = {a['id'] for a in train_assets}
    val_ids = {a['id'] for a in val_assets}
    test_ids = {a['id'] for a in test_assets}
    assert len(train_assets) == 12 and len(val_assets) == 6, (len(train_assets), len(val_assets))
    assert not (train_ids & val_ids), 'train/val asset overlap'
    assert not (train_ids & test_ids), 'train/test leakage'
    assert not (val_ids & test_ids), 'val/test leakage'

    geo = geometry_from_spec(profile['gripper_geometry'])
    limits = profile['joint_limits']
    arm = JetMaxKinematics(
        ArmGeometry(**profile['arm_geometry']),
        ArmLimits(*(tuple(limits[n][k] for n in profile['arm_joint_names']) for k in ('lower', 'upper'))),
    )
    mount = np.asarray(profile['arm_mount']['xyz_m'], dtype=float)
    q_home = np.array([profile['initial_joint_positions'][n] for n in profile['arm_joint_names']], dtype=float)
    width_lo, width_hi = 0.015, min(0.110, float(geo.max_width))

    specs: list[dict] = []
    global_idx = 0
    for split, split_assets, total in (('train', train_assets, 160), ('val', val_assets, 40)):
        counts = _default_counts(len(split_assets), total)
        assert sum(counts) == total
        for asset_idx, (asset, n_frames) in enumerate(zip(split_assets, counts)):
            for local_idx in range(n_frames):
                phase = PHASES[global_idx % len(PHASES)]
                frame_seed = seed + global_idx * 97 + asset_idx * 13 + local_idx
                rng = np.random.default_rng(frame_seed)
                h = float(asset['oriented_size_m'][2])
                mid_w = float(asset['mid_body_width_m'])
                support = float(np.clip(0.195 - h, 0.045, 0.115))
                if split == 'val' and local_idx % 2 == 0 and h <= 0.125:
                    support = 0.090

                solved = None
                for _attempt in range(80):
                    obj_x = float(rng.uniform(0.185, 0.228))
                    obj_y = float(rng.uniform(-0.055, -0.005))
                    obj_yaw = float(rng.uniform(-35.0, 35.0))
                    # Align carton short side across fingers with ±35 deg jitter around heading.
                    heading_deg = math.degrees(math.atan2(obj_y, obj_x))
                    if asset['category'] == 'carton':
                        obj_yaw = float(heading_deg + rng.uniform(-35.0, 35.0))

                    obj_z_offset = 0.0
                    tcp_xy = np.array([obj_x, obj_y], dtype=float)
                    if phase == 'coarse_hover':
                        tcp_z = support + min(h, 0.125) + float(rng.uniform(0.032, 0.058))
                        gap = float(np.clip(max(mid_w + 0.030, rng.uniform(0.068, 0.108)), width_lo, width_hi))
                        tcp_xy += rng.uniform(-0.012, 0.012, size=2)
                    elif phase == 'descend_open':
                        tcp_z = support + min(h * float(rng.uniform(0.45, 0.72)), 0.115)
                        gap = float(np.clip(mid_w + float(rng.uniform(0.020, 0.028)), width_lo, width_hi))
                        tcp_xy += rng.uniform(-0.005, 0.005, size=2)
                    elif phase == 'mid_close':
                        tcp_z = support + min(h * float(rng.uniform(0.40, 0.70)), 0.115)
                        gap = float(np.clip(mid_w + float(rng.uniform(0.008, 0.013)), width_lo, width_hi))
                        tcp_xy += rng.uniform(-0.004, 0.004, size=2)
                    elif phase == 'tight_touch':
                        tcp_z = support + min(h * float(rng.uniform(0.38, 0.68)), 0.115)
                        gap = float(np.clip(mid_w + float(rng.uniform(0.0, 0.003)), width_lo, width_hi))
                        tcp_xy += rng.uniform(-0.004, 0.004, size=2)
                    else:  # pre_lift_occluded
                        obj_z_offset = 0.015 if mid_w <= 0.105 else 0.0
                        tcp_z = support + obj_z_offset + min(h * float(rng.uniform(0.40, 0.72)), 0.115)
                        gap = float(np.clip(mid_w + float(rng.uniform(0.0, 0.003)), width_lo, width_hi))
                        tcp_xy += rng.uniform(-0.006, 0.006, size=2)

                    # Keep TCP height within comfortable workspace [support + 0.02, 0.24].
                    tcp_z = float(np.clip(tcp_z, support + 0.018, 0.238))
                    sols = arm.inverse_all(np.array([tcp_xy[0], tcp_xy[1], tcp_z], dtype=float) - mount)
                    if not sols:
                        continue
                    best_q = min(sols, key=lambda v: float(np.linalg.norm(np.asarray(v) - q_home)))
                    solved = dict(
                        id=f'{split[0].upper()}{global_idx:03d}',
                        split=split,
                        seed=int(frame_seed),
                        phase=phase,
                        asset_id=asset['id'],
                        category=asset['category'],
                        support_base_m=support,
                        obj_z_offset_m=obj_z_offset,
                        condition='day_wood' if global_idx % 2 == 0 else 'lamp_grey',
                        light_scale=float(rng.uniform(0.55, 1.30)),
                        tcp_target_xyz=[float(tcp_xy[0]), float(tcp_xy[1]), float(tcp_z)],
                        joint_angles=[float(v) for v in best_q],
                        true_width_m=float(gap),
                        instances=[dict(
                            id=asset['id'],
                            category=asset['category'],
                            usd=asset['usd'],
                            mesh_sha256=asset['mesh_sha256'],
                            usd_sha256=asset['usd_sha256'],
                            size_m=asset['oriented_size_m'],
                            xy=[obj_x, obj_y],
                            yaw_deg=obj_yaw,
                            mass_kg=0.060,
                        )],
                    )
                    break
                if solved is None:
                    raise RuntimeError(f'failed IK sampling for {asset["id"]} phase={phase}')
                specs.append(solved)
                global_idx += 1

    assert len([s for s in specs if s['split'] == 'train']) == 160
    assert len([s for s in specs if s['split'] == 'val']) == 40
    return specs


def _raster_from_instance_ids(raw: dict) -> np.ndarray:
    """Map Isaac instance_id_segmentation output to {1: object, 2: gripper_left, 3: gripper_right}."""
    ids = np.asarray(raw['data']).squeeze()
    if ids.ndim != 2 or not np.issubdtype(ids.dtype, np.integer):
        raise ValueError(f'invalid instance raster shape={ids.shape} dtype={ids.dtype}')
    out = np.zeros(ids.shape, dtype=np.uint8)
    mapping = raw['info']['idToLabels']
    for key, label in mapping.items():
        path = str(label)
        idx = int(key)
        if path == '/World/Task/Object' or path.startswith('/World/Task/Object/'):
            out[ids == idx] = 1
        elif path == '/World/JetMax/gripper_left_finger' or path.startswith('/World/JetMax/gripper_left_finger/'):
            out[ids == idx] = 2
        elif path == '/World/JetMax/gripper_right_finger' or path.startswith('/World/JetMax/gripper_right_finger/'):
            out[ids == idx] = 3
    return out


def _bridge_and_encode(mask: np.ndarray, class_id: int) -> str | None:
    """Encode multi-island binary mask into a single bridged YOLO-seg polygon row."""
    import cv2

    u8 = (mask.astype(np.uint8)) * 255
    contours, _ = cv2.findContours(u8, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    outlines = [c.reshape(-1, 2) for c in contours if len(c) >= 3 and cv2.contourArea(c) >= 8.0]
    if not outlines:
        return None
    outlines.sort(key=lambda pts: float(cv2.contourArea(pts)), reverse=True)
    outline = outlines[0]
    for ring in outlines[1:]:
        distances = np.sum((outline[:, None, :] - ring[None, :, :]) ** 2, axis=2)
        outer, inner = np.unravel_index(distances.argmin(), distances.shape)
        ring = np.roll(ring, -inner, axis=0)
        outline = np.concatenate((outline[: outer + 1], ring, ring[:1], outline[outer:]))
    poly = outline.astype(np.float64) / np.array([mask.shape[1], mask.shape[0]], dtype=np.float64)
    poly = np.clip(poly, 0.0, 1.0)
    return f'{class_id} ' + ' '.join(f'{v:.7f}' for v in poly.flat)


def encode_seven_class_labels(labels: np.ndarray, category: str) -> str:
    rows = []
    for inst_id, cls_id in ((1, OBJ_LABELS[category]), (2, 5), (3, 6)):
        row = _bridge_and_encode(labels == inst_id, cls_id)
        if row is not None:
            rows.append(row)
    return '\n'.join(rows) + ('\n' if rows else '')


def _draw_gt_overlay(rgb: np.ndarray, labels: np.ndarray, category: str, title: str) -> np.ndarray:
    import cv2

    img = rgb[:, :, ::-1].copy()  # RGB -> BGR for OpenCV drawing
    colors = {
        1: (0, 220, 255),   # yellow/gold: object
        2: (255, 80, 255),  # magenta: gripper_left
        3: (255, 220, 40),  # cyan: gripper_right
    }
    for inst_id, bgr in colors.items():
        m = (labels == inst_id).astype(np.uint8)
        contours, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(img, contours, -1, bgr, 2)
    cv2.putText(img, title, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2, cv2.LINE_AA)
    cv2.putText(img, f'{category} | L=mag R=cyan', (10, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (230, 230, 230), 1, cv2.LINE_AA)
    return img


def generate(app, out: Path, preview_out: Path | None = None, seed: int = 20261205) -> None:
    import cv2
    import yaml
    import carb.settings
    import omni.replicator.core as rep
    import omni.syntheticdata._syntheticdata as syntheticdata
    import omni.timeline
    import omni.usd
    from pxr import Gf, UsdGeom, UsdLux, UsdShade

    sys.path.insert(0, str(WORK / 'python'))
    sys.path.insert(0, str(WORK / 'scripts'))
    from desk_scene import compose
    from jetmax_core import geometry_from_spec
    from model_preview import apply_preview_pose, urdf_pose
    from office_camera import optics, sensor_image, sensor_packet
    from office_scene import office_spec, place_scan, tray_fixture
    from run_fixed_wrist_campaign import atomic_json
    from static_cameras import StaticVisionRig, calibration_from_render

    for setting in (
        '/rtx/reflections/enabled',
        '/rtx/indirectDiffuse/enabled',
        '/rtx/ambientOcclusion/enabled',
        '/rtx/translucency/enabled',
    ):
        carb.settings.get_settings().set(setting, False)

    assets = json.loads(ASSETS_JSON.read_text())
    import_paths = sorted((WORK / 'artifacts/sim/20261204-office-formal-w4qhhu83/historical').glob('attempts/*/*/*/import.json'))
    if not import_paths:
        raise FileNotFoundError('missing historical import.json for jetmax robot asset')
    robot_usd = Path(json.loads(import_paths[0].read_text())['asset'])
    fixed_dir = import_paths[0].parent.parent / 'fixed_wrist'
    profile = json.loads((fixed_dir / 'robot_profile.json').read_text())
    urdf = fixed_dir / 'robot_absolute.urdf'
    geo = geometry_from_spec(profile['gripper_geometry'])

    specs = build_scene_specs(assets, profile, seed=seed)

    if out.exists():
        raise FileExistsError(out)
    for split in ('train', 'val'):
        (out / 'images' / split).mkdir(parents=True)
        (out / 'labels' / split).mkdir(parents=True)
    (out / 'sensor/val').mkdir(parents=True)
    (out / 'scorer/val').mkdir(parents=True)

    ctx = omni.usd.get_context()
    ctx.new_stage()
    stage = ctx.get_stage()
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdLux.DomeLight.Define(stage, '/World/Lighting').CreateIntensityAttr(1200.0)

    robot = UsdGeom.Xform.Define(stage, '/World/JetMax')
    robot.GetPrim().GetReferences().AddReference(str(robot_usd))
    robot.ClearXformOpOrder()
    robot.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.005))

    first = specs[0]
    desk = office_spec(dict(office_scan=first, world_xy_m=first['instances'][0]['xy'], dimensions_m=first['instances'][0]['size_m']))
    compose(stage, out, desk, visual=True, combined=True)
    rig = StaticVisionRig(stage, '/World/JetMax', out, profile, office_optics=True)

    spec = rig.specs['base']
    product = rep.create.render_product(rig.cameras['base'].prim_path, spec['resolution'])
    anns = {}
    for name in ('rgb', 'CameraParams', 'instance_id_segmentation', 'distance_to_image_plane'):
        anns[name] = rep.AnnotatorRegistry.get_annotator(name)
        anns[name].attach(product)

    counts = {str(product.path): 0}
    interface = syntheticdata.acquire_syntheticdata_interface()

    def rendered(event):
        path, *_ = interface.parse_rendered_simulation_event(
            event.payload['product_path_handle'], event.payload['results']
        )
        key = str(path)
        if key in counts:
            counts[key] += 1

    subscription = ctx.get_rendering_event_stream().create_subscription_to_pop_by_type(
        int(omni.usd.StageRenderingEventType.NEW_FRAME),
        rendered,
        name='jetmax.gripper.dataset.new_frame',
        order=1000,
    )
    timeline = omni.timeline.get_timeline_interface()
    timeline.stop()
    base_from_world = np.eye(4)
    base_from_world[2, 3] = -0.005

    rows = []
    preview_tiles = []
    preview_wanted = {'T000', 'T003', 'V163', 'V164'}  # 2 train + 2 val incl. tight_touch & pre_lift_occluded
    try:
        for idx, sc in enumerate(specs):
            q = profile['initial_joint_positions'].copy()
            for name in profile['mimic_joints']:
                q.pop(name, None)
            q.update(zip(profile['arm_joint_names'], sc['joint_angles']))
            q['gripper_drive'] = geo.width_to_joint(sc['true_width_m'])
            apply_preview_pose(stage, '/World/JetMax', urdf, dict(profile, initial_joint_positions=q))

            for objname in ('Object', 'Second'):
                stage.RemovePrim('/World/Task/' + objname)
            place_scan(stage, sc, False, capture_index=idx)
            if sc['obj_z_offset_m'] != 0.0:
                obj_prim = stage.GetPrimAtPath(f'/World/Task/Object/Capture_{idx}')
                tr = obj_prim.GetAttribute('xformOp:translate')
                cur = tr.Get()
                tr.Set(Gf.Vec3d(cur[0], cur[1], cur[2] + sc['obj_z_offset_m']))

            tray = UsdGeom.Xformable(stage.GetPrimAtPath('/World/Task/Tray'))
            footprint = tray_fixture(sc['support_base_m'])
            tray.GetPrim().GetAttribute('xformOp:translate').Set(Gf.Vec3d(*(np.array(footprint['position']) + [0, 0, 0.005])))
            tray.GetPrim().GetAttribute('xformOp:scale').Set(Gf.Vec3f(*footprint['dimensions']))
            mat = UsdShade.Material.Get(
                stage, '/World/DeskMaterials/' + ('Oak' if sc['condition'] == 'day_wood' else 'GreyLaminate')
            )
            for path in ('/World/Task/Tray', '/World/DeskFinish'):
                UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(path)).Bind(mat)
            for light, power in (('Window', 4500.0), ('Bounce', 2000.0)):
                UsdLux.RectLight(stage.GetPrimAtPath('/World/' + light)).GetIntensityAttr().Set(power * sc['light_scale'])

            timeline.set_current_time((idx + 1) / 30.0)
            start_count = counts[str(product.path)]
            poses, _ = urdf_pose(urdf, q)
            diagnostics = {}
            for _attempt in range(40):
                for _ in range(8):
                    app.update()
                if timeline.is_playing():
                    raise RuntimeError('unexpected timeline motion during dataset render')
                advances = counts[str(product.path)] - start_count
                try:
                    k, pose = calibration_from_render(anns['CameraParams'].get_data(), base_from_world, spec['resolution'])
                    rgb = anns['rgb'].get_data()
                    delta = float(np.max(np.abs(pose - poses[spec['parent']] @ spec['parent_from_optical'])))
                    diagnostics = dict(new_render_events=advances, pose_max_abs_error=delta)
                    if advances >= 12 and rgb.shape[:2] == spec['resolution'][::-1] and delta < 8e-5:
                        break
                except (RuntimeError, ValueError, KeyError, TypeError, AttributeError) as exc:
                    diagnostics = dict(new_render_events=advances, error=repr(exc))
            else:
                raise RuntimeError(f'base render did not settle for {sc["id"]}: {diagnostics}')

            size = spec['resolution']
            k, pose = calibration_from_render(anns['CameraParams'].get_data(), base_from_world, size)
            rgb = np.ascontiguousarray(np.asarray(anns['rgb'].get_data())[:, :, :3])
            depth = np.asarray(anns['distance_to_image_plane'].get_data()).reshape(size[::-1])
            raw_ids = anns['instance_id_segmentation'].get_data()
            labels = _raster_from_instance_ids(raw_ids)

            if idx == 0:
                left_px = int(np.count_nonzero(labels == 2))
                right_px = int(np.count_nonzero(labels == 3))
                obj_px = int(np.count_nonzero(labels == 1))
                if left_px == 0 or right_px == 0 or obj_px == 0:
                    seen_paths = sorted(
                        str(v) for key, v in raw_ids['info']['idToLabels'].items()
                        if int(key) in set(np.unique(raw_ids['data']))
                    )
                    raise RuntimeError(
                        f'Frame 0 missing required masks (obj={obj_px}, left={left_px}, right={right_px}); '
                        f'visible prims={seen_paths}'
                    )

            lens = rig.office_lens
            labels = sensor_image(labels, k, lens, categorical=True)
            tcp_pos = poses['tool_tcp'][:3, 3]
            heading_rad = math.atan2(float(tcp_pos[1]), float(tcp_pos[0]))
            packet = dict(
                rgb=rgb,
                depth=depth,
                K=k,
                base_from_optical=pose,
                camera='base',
                frame_id=idx + 1,
                sim_time=(idx + 1) / 30.0,
                tcp_xyz=tcp_pos.astype(np.float64),
                heading_rad=np.float64(heading_rad),
                true_width_m=np.float64(sc['true_width_m']),
                phase=sc['phase'],
                asset_id=sc['asset_id'],
                category=sc['category'],
                obj_xy=np.asarray(sc['instances'][0]['xy'], dtype=np.float64),
                obj_yaw_deg=np.float64(sc['instances'][0]['yaw_deg']),
            )
            sensor_packet(packet, lens)

            stem = f'{sc["id"]}-base'
            spl = sc['split']
            img_path = out / 'images' / spl / f'{stem}.png'
            if not cv2.imwrite(str(img_path), packet['rgb'][:, :, ::-1]):
                raise OSError(img_path)
            lbl_path = out / 'labels' / spl / f'{stem}.txt'
            lbl_text = encode_seven_class_labels(labels, sc['category'])
            lbl_path.write_text(lbl_text)

            if sc['id'] in preview_wanted or (len(preview_tiles) < 4 and spl == 'val'):
                preview_tiles.append(_draw_gt_overlay(packet['rgb'], labels, sc['category'], f'{sc["id"]} ({sc["phase"]})'))

            if spl == 'val':
                np.savez_compressed(
                    out / 'scorer/val' / f'{stem}.npz',
                    obj_mask=(labels == 1),
                    left_mask=(labels == 2),
                    right_mask=(labels == 3),
                )
                np.savez_compressed(out / 'sensor/val' / f'{stem}.npz', **packet)

            px_counts = {
                'obj': int(np.count_nonzero(labels == 1)),
                'left': int(np.count_nonzero(labels == 2)),
                'right': int(np.count_nonzero(labels == 3)),
            }
            rows.append(dict(
                id=sc['id'],
                split=spl,
                asset_id=sc['asset_id'],
                category=sc['category'],
                phase=sc['phase'],
                true_width_m=sc['true_width_m'],
                tcp_xyz=tcp_pos.tolist(),
                heading_rad=heading_rad,
                image=str(img_path.relative_to(out)),
                label=str(lbl_path.relative_to(out)),
                pixels=px_counts,
                **diagnostics,
            ))
            if (idx + 1) % 20 == 0 or idx == 0:
                print(f'rendered {idx + 1}/{len(specs)} {sc["id"]} ({spl}, {sc["phase"]}) px={px_counts}', flush=True)
    finally:
        subscription = None

    if preview_out is not None and preview_tiles:
        preview_out.parent.mkdir(parents=True, exist_ok=True)
        tiles = preview_tiles[:4]
        while len(tiles) < 4:
            tiles.append(np.zeros_like(tiles[0]))
        grid = np.vstack((np.hstack(tiles[:2]), np.hstack(tiles[2:4])))
        cv2.imwrite(str(preview_out), grid)

    (out / 'dataset.yaml').write_text(
        yaml.safe_dump(dict(path=str(out), train='images/train', val='images/val', names=dict(enumerate(NAMES))))
    )
    train_assets_used = sorted({r['asset_id'] for r in rows if r['split'] == 'train'})
    val_assets_used = sorted({r['asset_id'] for r in rows if r['split'] == 'val'})
    manifest = dict(
        total=len(rows),
        split_counts=dict(Counter(r['split'] for r in rows)),
        phase_counts=dict(Counter((r['split'], r['phase']) for r in rows)),
        train_assets=train_assets_used,
        val_assets=val_assets_used,
        test_asset_leakage=len(set(train_assets_used + val_assets_used) & {a['id'] for a in assets if a['split'] == 'test'}),
        optics=optics(),
        names=NAMES,
        pad_free=True,
        fixed_wrist=True,
        scenes=rows,
    )
    # JSON keys cannot be tuples: stringify phase_counts keys
    manifest['phase_counts'] = {f'{k[0]}:{k[1]}': v for k, v in Counter((r['split'], r['phase']) for r in rows).items()}
    atomic_json(out / 'manifest.json', manifest)


def main() -> None:
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('out', type=Path)
    cli.add_argument('--preview', type=Path, default=None)
    cli.add_argument('--seed', type=int, default=20261205)
    cli.add_argument('--kit-worker', action='store_true', help=argparse.SUPPRESS)
    cli.add_argument('--dry-run-specs', action='store_true', help='Verify IK specs and exit without launching Isaac')
    args = cli.parse_args()

    out = args.out.resolve()
    if args.dry_run_specs:
        import_paths = sorted((WORK / 'artifacts/sim/20261204-office-formal-w4qhhu83/historical').glob('attempts/*/*/*/import.json'))
        profile = json.loads((import_paths[0].parent.parent / 'fixed_wrist/robot_profile.json').read_text())
        assets = json.loads(ASSETS_JSON.read_text())
        specs = build_scene_specs(assets, profile, seed=args.seed)
        print('dry_run OK:', Counter(s['split'] for s in specs), Counter((s['split'], s['phase']) for s in specs))
        return

    if not args.kit_worker:
        if out.exists():
            cli.exit(1, f'output already exists: {out}\n')
        cmd = [sys.executable, '-B', __file__, str(out), '--kit-worker', '--seed', str(args.seed)]
        if args.preview is not None:
            cmd.extend(['--preview', str(args.preview.resolve())])
        completed = subprocess.run(cmd)
        if completed.returncode or not (out / 'manifest.json').is_file():
            cli.exit(1, f'dataset render failed; see logs and {out}/render-failure.json\n')
        cli.exit()

    from isaacsim import SimulationApp

    app = SimulationApp(
        {
            'headless': True,
            'renderer': 'RayTracedLighting',
            'anti_aliasing': 1,
            'sync_loads': True,
            'extra_args': [
                '--/app/settings/persistent=0',
                '--/persistent/physics/visualizationDisplayJoints=0',
                '--/app/viewport/createCameraModelRep=0',
                '--/app/hydraEngine/waitIdle=true',
            ],
        },
        experience=str(Path(os.environ['ASTREX_ISAAC_LAB_ROOT']) / 'apps/isaaclab.python.kit'),
    )
    try:
        from isaacsim.core.utils.extensions import enable_extension

        enable_extension('isaacsim.sensors.camera')
        app.update()
        generate(app, out, preview_out=args.preview, seed=args.seed)
    except BaseException:
        import traceback

        traceback.print_exc()
        if out.is_dir():
            (out / 'render-failure.json').write_text(json.dumps({'traceback': traceback.format_exc()}, indent=2))
        raise
    finally:
        app.close()


if __name__ == '__main__':
    main()
