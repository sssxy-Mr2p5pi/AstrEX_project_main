import copy
import hashlib
import json
from types import SimpleNamespace

import numpy as np
import pytest

from office_camera import configure, instance_labels, optics
from office_mask_scores import score_masks
from jetmax_core.office_optics import depth_rays, intrinsic_matrix, sensor_image
from office_scenes import CONTROL, controller_rows, scenes
from static_cameras import camera_specs


def test_sensor_and_scorer_agree_at_factory_pixels():
    lens=optics()['base']['intrinsics']
    source=intrinsic_matrix(lens)
    yy,xx=np.indices((480,640))
    import cv2
    ideal=(((xx//30+yy//30)%2)*250).astype(np.uint8)
    warped=sensor_image(ideal,source,lens,categorical=True)
    rays=depth_rays(*ideal.shape,tuple(source.flat),tuple(lens['coeff']))
    points=np.array([rays[100,100],rays[240,320],rays[300,500]])
    pixels,_=cv2.projectPoints(points,np.zeros(3),np.zeros(3),source,np.array(lens['coeff']))
    assert np.max(abs(pixels.reshape(-1,2)-[[100,100],[320,240],[500,300]]))<.03
    u,v=np.rint(rays[100,100,:2]*np.diag(source)[:2]+source[:2,2]).astype(int)
    assert warped[100,100]==ideal[v,u]
    pair=configure(camera_specs())
    assert pair['base']['resolution']==(640,480)
    assert pair['wrist']['resolution']==(320,240)
    altered=copy.deepcopy(pair)
    altered['wrist']['parent_from_optical'][0,3]+=.002
    with pytest.raises(ValueError,match='mount changed'):
        configure(altered)


def test_instance_scorer_requires_matching_object_and_unique_intent():
    raw={'data':np.tile(np.array([7,5,8],dtype=np.int32), (15,1)),'info':{'idToLabels':{
        '5':'/World/Task/Object/mesh','7':'/World/Task/Objectish','8':'/World/Task/Second'}}}
    labels=instance_labels(raw)
    scene=dict(kind='single',requested_class='bottle',instances=[{'category':'bottle'},{'category':'cup'}])
    right=labels==1
    wrong=labels==2
    assert np.all(labels[:,0]==0)
    score=score_masks(labels,scene,[wrong,right],1)
    assert score['ious']==[1.] and score['correct_single_selection'] and score['false_positives']==1
    assert not score_masks(labels,scene,[wrong,right],0)['correct_single_selection']
    broad=np.tile(np.array([1,1,1,1,0,0],np.uint8),(20,1))
    partial=np.zeros_like(broad,dtype=bool)
    partial[:13,0]=True
    small=score_masks(broad,dict(scene,instances=[{'category':'bottle'}]),[partial],0)
    assert small['correct_single_selection'] and small['matched']==0
    ambiguous=dict(scene,kind='ambiguous',instances=[{'category':'bottle'}]*2)
    both=score_masks(labels,ambiguous,[wrong,right],1)
    assert both['matched']==2 and not both['correct_single_selection']
    missing=score_masks(labels,scene,[], -1)
    assert missing['ious']==[0.] and missing['missed']==1


@pytest.fixture
def office_assets():
    fake=[]
    for kind in ('cup','carton','bottle'):
        for split,count in [('train',4),('val',2),('test',3)]:
            for i in range(count):
                key=f'{kind}-{split}-{i}'
                oversized=split=='test' and i==2
                w=.12 if oversized else .05
                fake.append(dict(id=key,category=kind,split=split,mesh_sha256=key,usd=key,
                                 usd_sha256=key,role='oversize' if oversized else 'within_width',
                                 oriented_size_m=[w,w,.07],mid_body_width_m=w))
    return fake


def test_office_design_pairs_control_independently_and_preserves_asset_splits(office_assets):
    design=scenes(office_assets)
    rows=controller_rows(design,{'weights':'old'},{'weights':'new'})
    assert len(design)==66 and len(rows)*2==1056 and len(CONTROL)==4
    for old,new in zip(rows[::2],rows[1::2],strict=True):
        for field in ('office_scan','physics','ablation','close_effort_nm','preload_m','enable_relief_reclamp'):
            assert old[field]==new[field]
    assert {r['office_scan']['instances'][0]['id'] for r in rows}.isdisjoint(
        {asset['id'] for asset in office_assets if asset['split']!='test'})
    with pytest.raises(ValueError,match='geometry occurs more than once'):
        scenes(office_assets+[office_assets[0]])


def test_office_width_placements_preserve_frozen_runs(tmp_path, office_assets):
    from office_scenes import study_scenes

    legacy = scenes(office_assets, oversize_x_offset_m=0.)
    current = study_scenes(tmp_path, office_assets)
    shifted = 0
    for original, updated in zip(legacy, current, strict=True):
        if original['role'] != 'oversize':
            assert updated == original
            continue
        shifted += 1
        old_item, = original['instances']
        new_item, = updated['instances']
        x, y = old_item['xy']
        assert new_item['xy'] == pytest.approx([x + .065, y])
        assert {**new_item, 'xy': old_item['xy']} == old_item
        assert updated['id'] == original['id']
        assert updated['scene_sha256'] != original['scene_sha256']
    assert shifted == 18

    saved = tmp_path/'office-scenes.json'
    for design in (current, legacy):
        saved.write_text(json.dumps(design))
        assert study_scenes(tmp_path, office_assets) == design
    mixed = copy.deepcopy(current)
    index = next(i for i, scene in enumerate(legacy) if scene['role'] == 'oversize')
    mixed[index] = legacy[index]
    saved.write_text(json.dumps(mixed))
    with pytest.raises(ValueError, match='unknown frozen office scene placement'):
        study_scenes(tmp_path, office_assets)


def test_training_mask_keeps_cup_opening_and_occluded_island():
    import cv2
    from render_office_pairs import encode_labels
    labels = np.zeros((80, 90), np.uint8)
    labels[10:60, 10:60] = 1
    labels[20:50, 20:50] = 0
    labels[17:55, 67:76] = 1
    line, = encode_labels(labels, [dict(category='cup')]).splitlines()
    label, *xy = line.split()
    assert label == '2'
    polygon = np.rint(np.array(xy, float).reshape(-1, 2) * [90, 80]).astype(np.int32)
    mask = cv2.fillPoly(np.zeros_like(labels), [polygon], 1).astype(bool)
    assert not mask[35, 35] and mask[35, 70]
    assert (mask & (labels == 1)).sum() / (mask | (labels == 1)).sum() > .99


def test_rejection_requires_the_observed_reason_and_distinct_assets():
    from office_mask_scores import rejection_decision
    withheld = 'PRELIFT_TARGET_NOT_VISIBLE'
    absent = dict(kind='absent', role='absent')
    row = dict(selected_index=-1, eligible_ids=[], visible_target_ids=[], reason='no_detection')
    assert rejection_decision(absent, withheld, [row]) == 'correct_absence_rejection'
    for fault in ('worker_timeout_or_pipe_failure', 'worker_unavailable'):
        assert rejection_decision(absent, withheld, [dict(row, reason=fault)]) == 'other_no_descent'
    ambiguous = dict(kind='ambiguous', role='ambiguous')
    pair = dict(row, eligible_ids=[1, 2], visible_target_ids=[1, 2], reason='ambiguous_detections')
    assert rejection_decision(ambiguous, withheld, [pair]) == 'correct_ambiguity_rejection'
    assert rejection_decision(ambiguous, withheld, [dict(pair, eligible_ids=[1, 1])]) == 'ambiguity_withheld_unresolved'
    wide = dict(kind='single', role='oversize')
    assert rejection_decision(wide, 'OBJECT_WIDER_THAN_GRIPPER',
                              [dict(row, correct_single_selection=False)]) == 'unconfirmed_width_rejection'


def test_office_control_uses_verified_rendered_gauges(tmp_path):
    from office_pad_gauges import GAUGES_MM, load_gauge_calibration
    rows = []
    for mm in GAUGES_MM:
        path = tmp_path/f'gauge-{mm:03}.npz'
        np.savez(path, width_m=mm/1000.)
        rows.append(dict(width_m=mm/1000., gap_px=1.2*mm, file=path.name,
                         sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    receipt = tmp_path/'readback.json'
    receipt.write_text(json.dumps(dict(usable=True, rows=rows, source='Isaac unloaded fixed wrist')))
    calibrated = load_gauge_calibration(receipt)
    assert calibrated['width_m'][0]==0 and calibrated['gap_px'][-1]==132
    path.write_bytes(b'changed')
    with pytest.raises(ValueError, match='evidence changed'):
        load_gauge_calibration(receipt)


def test_watchdog_and_latency_count_rejected_observations():
    from score_perception_controls import frame_latency, pressure_status
    packet = dict(camera='base', frame_id=3, sha256='frame', capture_monotonic=10.,
                  dequeued_monotonic=10.05, received_monotonic=10.06)
    observed = dict(frame=packet, inference_start_monotonic=10.061,
                    inference_end_monotonic=10.235, geometry_end_monotonic=10.238)
    result = dict(commands=[], outcome='CONTROL_STAGE_FAILED', target_masks=[observed],
                  pressure_events=[dict(event='watchdog_release', duration_s=14.81)])
    frame, = frame_latency(result)
    assert frame['age_after_filter_ms'] == pytest.approx(238.)
    assert pressure_status(result) == dict(pressure_timeout=True, watchdog_releases=1)


def test_wrist_miss_retains_the_model_reason_at_hover():
    from jetmax_core.visual_grasp_perception import GraspRejected
    from jetmax_sim_bridge.visual_grasp_controller import VisualGrasp
    node = SimpleNamespace(strategy=dict(allow_red_fallback=False), detector=None)
    packet = dict(camera='wrist', _resolve_target=lambda p: (None, {'reason': 'no_detection'}))
    with pytest.raises(GraspRejected) as caught:
        VisualGrasp.target_mask(node, packet)
    assert caught.value.code == 'WRIST_TARGET_OBSERVATION_INSUFFICIENT'
    assert caught.value.measurement['diagnostic']['reason'] == 'no_detection'


def test_candidate_and_geometry_share_only_their_own_frame_cloud():
    from jetmax_core.visual_grasp_perception import cloud
    def packet(depth):
        return dict(_target_cache={}, rgb=np.zeros((16, 16, 3), np.uint8),
                    depth=np.full((16, 16), depth), K=np.diag([50., 50., 1.]),
                    base_from_optical=np.eye(4))
    first, second = packet(.25), packet(.31)
    points = cloud(first)
    assert cloud(first) is points and not points.flags.writeable
    assert points[0, 0, 2] == .25 and cloud(second)[0, 0, 2] == .31


def test_office_prelift_requests_the_next_pair_after_both_cameras_are_processed(monkeypatch):
    from jetmax_core import prelift_vision
    from jetmax_sim_bridge.visual_grasp_controller import VisualGrasp
    events = []
    def cap(camera):
        sequence = events.count('capture') + 1
        events.append('capture')
        return dict(reference=sequence, camera=camera)
    def observe(packet, *args):
        events.append(packet['camera'])
        return packet['reference']
    def summarize(base, wrist=None, *, config, measurements):
        assert wrist is None
        assert measurements == {'base': [1, 2]}
        return {}
    monkeypatch.setattr(prelift_vision, 'observe_base', observe)
    monkeypatch.setattr(prelift_vision, 'summarize_frames', summarize)
    node = SimpleNamespace(strategy={'min_frames': 2}, detector=None,
        capture=cap, pressure_guard=lambda: None,
        planner=SimpleNamespace(assert_fresh=lambda packets: events.append('fresh')),
        evidence={'frames':[], 'models':{}})
    measured = VisualGrasp.sample_prelift(node,'t0')
    assert events == ['capture','base','fresh'] * 2
    assert [v['reference'] for v in measured['_latest_pair']] == [2]


def test_frozen_masks_survive_replay_and_keep_empty_selection(tmp_path):
    from replay_office_heads import save_prediction
    shape = (7,9)
    mask = np.eye(*shape,dtype=bool)
    path = save_prediction(tmp_path,'O001-base',shape,[mask],0)
    assert save_prediction(tmp_path,'O001-base',shape,[mask],0) == path
    with np.load(path,allow_pickle=False) as raw:
        assert int(raw['selected']) == 0
        assert np.array_equal(np.unpackbits(raw['masks'][0],count=mask.size).reshape(shape),mask)
    missing = save_prediction(tmp_path,'O001-base',shape,[],-1)
    assert missing != path
    with np.load(missing,allow_pickle=False) as raw:
        assert int(raw['selected']) == -1 and len(raw['masks']) == 0


def test_fresh_recapture_cannot_publish_after_the_step_deadline(monkeypatch):
    from jetmax_core.visual_grasp_perception import GraspRejected
    from jetmax_sim_bridge import visual_grasp_controller as controller
    clock = [1.]
    published = []
    def send(op, payload, *, before_publish, **options):
        clock[0] += .02
        before_publish()
        published.append(op)
    monkeypatch.setattr(controller.time, 'monotonic', lambda: clock[0])
    node = SimpleNamespace(observation_deadline=1.01, pressure_guard=lambda: None,
        wait_ready=lambda *a, **kw: None, state=lambda: [], evidence={'commands': []},
        planner=SimpleNamespace(assert_fresh=lambda packets: None,
                                config={'vision': {'max_age_s': .2}}),
        strategy={}, execute=send)
    packet = dict(frame_id=10, camera='base', sha256='fresh', capture_monotonic=.99)
    with pytest.raises(GraspRejected, match='OBSERVATION_STEP_DEADLINE'):
        controller.VisualGrasp.command(node, 'descend', 'arm', {}, packet)
    assert published == [] and node.evidence['commands'] == []


def test_old_and_new_office_heads_apply_the_same_input_profile():
    from jetmax_core.contour_candidates import predict_options
    from jetmax_core.prelift_models import YoloSegDetector
    from office_scenes import OFFICE_INPUT_PROFILE
    options = predict_options(OFFICE_INPUT_PROFILE)
    image = np.zeros((240, 320, 3), dtype=np.uint8)
    for labels, expected_head in [(['sim_block'], 'general'), (['office_cup'], 'task')]:
        calls = []
        def forward(**kwargs):
            calls.append(kwargs)
            return [SimpleNamespace(masks=None)]
        model = YoloSegDetector.__new__(YoloSegDetector)
        model.model = SimpleNamespace(names=dict(enumerate(labels)), predict=forward)
        model.general = SimpleNamespace(names={0: 'cup'}, predict=forward)
        model.device, model.supported_shapes, model.input_profile = 'cpu', {'cup'}, OFFICE_INPUT_PROFILE
        model.candidates(image, 'cup')
        assert model.last['head'] == expected_head
        assert {key: calls[0][key] for key in options} == options == model.last['preprocessing']


def test_office_validation_tensor_matches_the_control_predictor(tmp_path):
    pytest.importorskip('ultralytics')
    import cv2
    import torch
    from ultralytics.cfg import get_cfg
    from ultralytics.models.yolo.segment.predict import SegmentationPredictor
    from jetmax_core.contour_candidates import predict_options
    from train_office_heads import TaskTrainer
    from train_yolo_contour_seg import ContourTrainer, ContourValidator

    options = get_cfg(overrides=dict(task='segment', **predict_options('task')))
    images = tmp_path/'images/val'
    labels = tmp_path/'labels/val'
    images.mkdir(parents=True)
    labels.mkdir(parents=True)
    for camera, (height, width) in {'base':(480,640), 'wrist':(240,320)}.items():
        rng = np.random.default_rng(1)
        image = rng.integers(0, 256, (height, width, 3), dtype=np.uint8)
        assert cv2.imwrite(str(images/(camera+'.png')), image)
        (labels/(camera+'.txt')).write_text('0 .2 .3 .6 .3 .6 .7 .2 .7\n')
    predictor = SimpleNamespace(imgsz=[options.imgsz]*2, args=options,
                                model=SimpleNamespace(pt=True, stride=32))
    for cls in (TaskTrainer, ContourTrainer, ContourValidator):
        loader = object.__new__(cls)
        loader.model = SimpleNamespace(stride=torch.tensor([32]))
        loader.args, loader.stride = options, 32
        loader.data = dict(names={0:'fixture'}, nc=1, channels=3)
        dataset = loader.build_dataset(str(images), mode='val', batch=2)
        for i, path in enumerate(dataset.im_files):
            raw = cv2.imread(path)
            expected = SegmentationPredictor.pre_transform(predictor, [raw])[0]
            assert np.array_equal(dataset[i]['img'].numpy(), expected[...,::-1].transpose(2,0,1))


def test_split_fingerprint_detects_retextured_rotated_and_scaled_mesh(tmp_path):
    from office_scan_assets import triangle_signature
    a, b = tmp_path/'first.obj', tmp_path/'second.obj'
    a.write_text('v 0 0 0\nv 1 0 0\nv 0 2 0\nv 0 0 3\nf 1 2 3\nf 2 3 4\n')
    b.write_text('usemtl blue\nv 4 1 2\nv 4 3 2\nv 0 1 2\nv 4 1 8\n'
                 'f 4/6 3/3 2/5\nf 2/8 1/7 3/4\n')
    assert triangle_signature(a) == triangle_signature(b)
    b.write_text(b.read_text().replace('v 4 1 8','v 4 1 9'))
    assert triangle_signature(a) != triangle_signature(b)


def test_late_gateway_goal_cannot_be_counted_as_zero_descent(tmp_path):
    from score_perception_controls import accepted_commands
    result = dict(commands=[dict(command_id='a', phase='descend')], audit={'accepted_actions':[]})
    events, checked = accepted_commands(tmp_path, result)
    assert not checked['complete']
    ledger = tmp_path/'gateway/gateway.jsonl'
    ledger.parent.mkdir()
    ledger.write_text(json.dumps(dict(event='shutdown'))+'\n')
    assert accepted_commands(tmp_path, result)[1]['complete']
    event = dict(event='action_accepted', command_id='a', ros_goal_uuid='one')
    ledger.write_text(json.dumps(event)+'\n')
    accepted, checked = accepted_commands(tmp_path, result)
    assert accepted == result['commands'] and not checked['complete']
    result['audit']['accepted_actions'] = [event]
    assert accepted_commands(tmp_path, result)[1]['complete']


def test_controller_cannot_read_asset_truth_and_physics_pairs_only_vary_by_head(tmp_path):
    from pathlib import Path
    from grasp_strategy_matrix import engine_task
    from score_perception_controls import paired_inputs
    cfg = json.loads((Path(__file__).resolve().parents[1]/'config/fixed_wrist_strategy.json').read_text())
    cfg.update(hover_above_top_m=.035, max_servo_observations=4, close_effort_nm=.3)
    scan = dict(support_base_m=.09, instances=[dict(id='blind', xy=[.2,.03], size_m=[.04,.05,.06])])
    case = dict(id='trial-old', shape='box', requested_class='carton', fault=None, neighbor=False,
                physics={}, policy='old', office_scan=scan, close_effort_nm=.3,
                head_route=dict(contour_weights='old.pt', retention_report='old.json'))
    scene, control = engine_task(cfg, case)
    changed = copy.deepcopy(case)
    changed['office_scan']['instances'][0].update(id='different', xy=[.15,-.04], size_m=[.12,.06,.08])
    changed['expected']='refused'
    assert engine_task(cfg, changed)[1] == control
    def record(name, source):
        run = tmp_path/name
        run.mkdir()
        scene, control = engine_task(cfg, source)
        for file, value in [('scene', scene), ('controller',control), ('material-readback',{'mu':.6})]:
            (run/(file+'.json')).write_text(json.dumps(value))
        pin = {key+'_sha256':hashlib.sha256((run/(key+'.json')).read_bytes()).hexdigest()
               for key in ('scene','controller')}
        (run/'freeze.json').write_text(json.dumps(dict(pin, backend='isaac', ros_domain_id=71)))
        return paired_inputs(run, [])
    left = record('old', case)
    right = dict(case, id='trial-new', policy='new',
                 head_route=dict(contour_weights='new.pt', retention_report='new.json'))
    assert record('new', right) == left
    assert record('torque', dict(right,close_effort_nm=.55))['control_sha256'] != left['control_sha256']


def office_fixture_packet(tag=14):
    ids = np.zeros((20,20), dtype=np.uint32)
    ids[4:16, 4:16] = 2
    raw = dict(data=ids, info={'idToLabels':{0:'BACKGROUND', 2:f'/World/Task/Object/Capture_{tag}'}})
    k = np.array([[100.,0.,10.],[0.,100.,10.],[0.,0.,1.]])
    obj = dict(xy=[0,0], size_m=[.05,.05,.04], yaw_deg=30.)
    scene = dict(id='sample',support_base_m=.18,instances=[obj])
    return raw, scene, k


def test_tray_keeps_clear_of_both_front_wheels_and_chassis_at_reset():
    from model_preview import urdf_pose
    from office_scene import fixtures, office_spec, tray_fixture
    from scene_safety import collision_corners
    from static_session import WORK
    urdf = WORK/'models/jetmax_composite/robot_absolute.urdf'
    poses, _ = urdf_pose(urdf, {})
    corners = collision_corners(urdf)
    for support in (.035, .090, .125):
        tray = tray_fixture(support)
        assert tray in fixtures(support)
        pos = np.array(tray['position'])
        sizes = np.array(tray['dimensions'])
        near = pos[0]-sizes[0]/2
        for name in ('base_link','wheel_fl_link','wheel_fr_link'):
            transform = poses[name]
            points = corners[name]@transform[:3,:3].T+transform[:3,3]
            assert near-points[:,0].max() >= .004
        assert pos[2]+sizes[2]/2 == pytest.approx(support)
        scene = dict(support_base_m=support,condition='day_wood',light_scale=1.)
        rendered = office_spec(dict(office_scan=scene,world_xy_m=[.20,0.],dimensions_m=[.03]*3))['tray']
        np.testing.assert_allclose(rendered['position'], pos+[0,0,.005])
        np.testing.assert_allclose(rendered['dimensions'], sizes)


def verify_fixture(raw, scene, k, depth):
    from render_office_pairs import verify_annotators
    return verify_annotators(raw, 14, instance_labels(raw), scene, k, np.eye(4), depth)


def test_correct_tag_and_optical_depth():
    raw, sc, k = office_fixture_packet()
    result = verify_fixture(raw, sc, k, np.full((20,20), .20))
    assert result['depth_inside_fixture_fraction'] == [1.]
    assert result['visible_fixture_paths'] == ['/World/Task/Object/Capture_14']


def test_stale_pose_at_same_camera_transform():
    raw, sc, k = office_fixture_packet(tag=13)
    with pytest.raises(ValueError, match='stale rendered fixture'):
        verify_fixture(raw, sc, k, None)


def test_swapped_depth_frame():
    raw, sc, k = office_fixture_packet()
    with pytest.raises(ValueError, match='depth/mask registration'):
        verify_fixture(raw, sc, k, np.full((20,20), .40))


def test_negative_scene_has_no_visible_fixture():
    raw, sc, k = office_fixture_packet()
    sc['instances'][0]['offstage'] = True
    with pytest.raises(ValueError, match='offstage fixture visible'):
        verify_fixture(raw, sc, k, None)
    raw['data'][:] = 0
    assert verify_fixture(raw, sc, k, None)['visible_fixture_paths'] == []


@pytest.mark.parametrize(('manifest','failure','rc','expected'), [
    (True,False,0,0),(True,True,0,1),(False,False,0,1),(True,False,1,1)])
def test_capture_cli_checks_both_manifest_and_kit_exit(tmp_path, monkeypatch, manifest, failure, rc, expected):
    import runpy
    import subprocess
    import sys
    from pathlib import Path
    import render_office_pairs
    entry = Path(render_office_pairs.__file__)
    def worker(argv):
        assert argv[-1] == '--kit-worker'
        folder = tmp_path/'office-data'
        folder.mkdir()
        if manifest:
            (folder/'manifest.json').write_text('{}')
        if failure:
            (folder/'render-failure.json').write_text('{}')
        return subprocess.CompletedProcess(argv, rc)
    monkeypatch.setattr(subprocess, 'run', worker)
    monkeypatch.setattr(sys, 'argv', [str(entry),str(tmp_path)])
    with pytest.raises(SystemExit) as status:
        runpy.run_path(str(entry),run_name='__main__')
    assert status.value.code == expected
