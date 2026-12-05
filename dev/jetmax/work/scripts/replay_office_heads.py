"""Run both exported policies on identical frozen RGB-D inputs, then score them offline."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from office_mask_scores import group_mask_scores, score_masks
from run_fixed_wrist_campaign import WORK, atomic_json
from office_scenes import COCO, OFFICE_CPU_THREADS, OFFICE_INPUT_PROFILE
from static_cameras import atomic_npz

sys.path.insert(0, str(WORK/'python'))
from jetmax_core.contour_candidates import predict_options, select_candidates
from jetmax_core.visual_grasp_perception import GraspRejected, estimate_object_obb_rgbd
from jetmax_core.prelift_models import YoloSegDetector


def save_prediction(folder, stem, shape, masks, chosen):
    folder.mkdir(parents=True, exist_ok=True)
    pixels = (int(np.prod(shape)) + 7) // 8
    packed = np.array([np.packbits(mask) for mask in masks], dtype=np.uint8).reshape(len(masks), pixels)
    identity = np.array([*shape, len(masks), chosen], dtype='<i8')
    key = hashlib.sha256(identity.tobytes()+packed.tobytes()).hexdigest()
    path = folder/f'{stem}-{key}.npz'
    if not path.exists():
        atomic_npz(path, dict(hw=np.array(shape), selected=np.array(chosen), masks=packed))
    else:
        with np.load(path, allow_pickle=False) as previous:
            if (tuple(previous['hw']) != tuple(shape) or int(previous['selected']) != chosen or
                    not np.array_equal(previous['masks'], packed)):
                raise ValueError(f'changed frozen prediction at {path}')
    return path


def replay_scene(root, scene, infer, policy, views):
    from office_scene import fixtures
    dataset = root/'office-data'
    table = next(item for item in fixtures(scene['support_base_m']) if item['id']=='table')
    obj = None
    rows = []
    for camera in ('base', 'wrist'):
        stem = scene['id'] + '-' + camera
        file = dataset/'sensor/test'/(stem+'.npz')
        sensor_hash = hashlib.sha256(file.read_bytes()).hexdigest()
        if sensor_hash != views[camera]['sensor_sha256']:
            raise ValueError('frozen sensor file changed: ' + stem)
        with np.load(file, allow_pickle=False) as raw:
            packet = dict(raw)
        packet['camera'] = str(packet['camera'])
        if packet['camera'] != camera or int(packet['frame_id']) <= 0:
            raise ValueError('invalid replay identity')
        packet['_target_cache'] = {}
        candidates = infer.candidates(packet['rgb'], scene['requested_class'])
        selected, diagnostics = select_candidates(packet, candidates, table, obj)
        chosen = next((i for i, item in enumerate(candidates) if item is selected), -1)
        geometry_error = None
        if selected is not None and camera=='base':
            shape = 'box' if scene['requested_class']=='carton' else 'cylinder'
            try:
                obj = estimate_object_obb_rgbd(packet, shape, scene['support_base_m'], target_mask=selected['mask'])
            except GraspRejected as exc:
                geometry_error = exc.code
        masks = [item['mask'] for item in candidates]
        prediction = save_prediction(root/'office-replay-masks'/policy, stem, packet['rgb'].shape[:2], masks, chosen)
        # The scorer rasters and reference center enter only after the predictions and geometry exist.
        scorer_file = dataset/'scorer/test'/(stem+'.npz')
        if hashlib.sha256(scorer_file.read_bytes()).hexdigest() != views[camera]['scorer_sha256']:
            raise ValueError('frozen score raster changed: ' + stem)
        with np.load(scorer_file, allow_pickle=False) as raw:
            scores = score_masks(raw['instances'], scene, masks, chosen)
        center_error = None
        if obj is not None and camera=='base' and scores['correct_single_selection']:
            target = scene['instances'][0]
            ref = [*target['xy'], scene['support_base_m']+target['size_m'][2]/2]
            center = [*obj['center_xy'], (obj['top_m']+obj['table_m'])/2]
            center_error = float(1000*np.linalg.norm(np.asarray(center)-ref))
        rows.append(dict(scene=scene['id'], camera=camera, kind=scene['kind'],
            category=scene['requested_class'], policy=policy, scene_sha256=scene['scene_sha256'],
            sensor_sha256=sensor_hash, frame_id=int(packet['frame_id']),
            prediction_file=str(prediction.relative_to(root)), prediction_sha256=hashlib.sha256(prediction.read_bytes()).hexdigest(),
            head=infer.last['head'], input_size=infer.last['imgsz'], geometry_error=geometry_error,
            estimated=obj if camera=='base' else None, center_error_mm=center_error, candidates=diagnostics, **scores))
    return rows


def save_examples(root, scenes, rows):
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg

    figure = Figure(figsize=(11, 13), layout='constrained')
    FigureCanvasAgg(figure)
    axes = figure.subplots(6, 4)
    by_key = {(r['scene'],r['camera'],r['policy']): r for r in rows}
    for i, category in enumerate(('cup','bottle','carton')):
        scene = next(s for s in scenes if s['requested_class']==category and s['kind']=='single')
        for j, camera in enumerate(('base','wrist')):
            stem = f"{scene['id']}-{camera}"
            row = axes[2*i+j]
            with np.load(root/'office-data/sensor/test'/f'{stem}.npz', allow_pickle=False) as frame:
                rgb = frame['rgb']
            for axis in row:
                axis.imshow(rgb)
                axis.set_xticks([])
                axis.set_yticks([])
            row[0].set_ylabel(f"{category}  {scene['id']}\n{camera}")
            with np.load(root/'office-data/scorer/test'/f'{stem}.npz', allow_pickle=False) as truth:
                target = truth['instances'] == 1
            if target.any() and not target.all():
                row[1].contour(target, [.5], colors=['#5ef3fb'], linewidths=.85)
            for axis, policy in zip(row[2:], ('old','new'), strict=True):
                result = by_key[scene['id'],camera,policy]
                with np.load(root/result['prediction_file'], allow_pickle=False) as pred:
                    for index, bits in enumerate(pred['masks']):
                        mask=np.unpackbits(bits, count=target.size).reshape(target.shape)
                        if mask.any() and not mask.all():
                            color='#5ef3fb' if index==int(pred['selected']) else '#ffb948'
                            axis.contour(mask,[.5],colors=[color],linewidths=.85)
                if result['selected_index'] < 0:
                    axis.set_xlabel('No selection')
    for axis, title in zip(axes[0], ('RGB','Visible instance','Old policy','New policy'), strict=True):
        axis.set_title(title)
    figure.savefig(root/'office-replay-examples.png', dpi=145)


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('root',type=Path)
    cli.add_argument('--device',default='cpu')
    args=cli.parse_args()
    root=args.root.resolve()
    config=json.loads((WORK/'config/fixed_wrist_strategy.json').read_text())['strategy']
    export=json.loads((root/'office-training/heads.json').read_text())
    data=json.loads((root/'office-scenes.json').read_text())
    rendered = json.loads((root/'office-data/manifest.json').read_text())['scenes']
    held_out = {r['id']: r for r in rendered if r['split']=='test'}
    for scene in data:
        if held_out[scene['id']]['scene_sha256'] != scene['scene_sha256']:
            raise ValueError('replay scene differs from captured scene ' + scene['id'])
    routes={'old':(WORK/config['contour_weights'],COCO),
            'new':(Path(export['task_checkpoint']),Path(export['general_checkpoint']))}
    rows=[]
    for policy,(task,general) in routes.items():
        model=YoloSegDetector(task,general_weights=general,device=args.device,input_profile=OFFICE_INPUT_PROFILE)
        model.warmup(OFFICE_CPU_THREADS)
        for scene in data:
            rows.extend(replay_scene(root,scene,model,policy,held_out[scene['id']]['views']))
    keys={(r['scene'],r['camera'],r['policy']):r['sensor_sha256'] for r in rows}
    if len(keys)!=4*len(data) or any(keys[s['id'],c,'old']!=keys[s['id'],c,'new'] for s in data for c in ('base','wrist')):
        raise ValueError('the paired replay did not consume the same images')
    save_examples(root, data, rows)
    atomic_json(root/'office-replay.json',dict(device=args.device, cpu_threads=OFFICE_CPU_THREADS if args.device=='cpu' else None,
                                               preprocessing=predict_options(OFFICE_INPUT_PROFILE),metrics=group_mask_scores(rows),frames=rows))


if __name__=='__main__':
    main()
