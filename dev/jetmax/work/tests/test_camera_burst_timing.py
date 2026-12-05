import json
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from static_cameras import StaticVisionRig
from jetmax_sim_bridge.static_vision_trial import FrameTransport, TrialRejected
from jetmax_sim_bridge.visual_grasp_controller import VisualGrasp


def rig_at(path, cameras=('base','wrist')):
    rig=StaticVisionRig.__new__(StaticVisionRig)
    rig.output=path;path.mkdir(exist_ok=True)
    rig.initialized=True;rig.last_poll=0.;rig.packet_count=0;rig.pending={}
    rig.cameras={name:SimpleNamespace(capture_sequence=10,capture_monotonic=1.,
        get_current_frame=lambda:{'rendering_time':1.}) for name in cameras}
    rig.last_seen={name:10 for name in cameras};rig.preview_done=set(cameras)
    def packet(name):
        sensor=rig.cameras[name]
        return dict(rgb=np.zeros((3,4,3),dtype=np.uint8),K=np.eye(3),base_from_optical=np.eye(4),
            frame_id=np.int64(sensor.capture_sequence),sim_time=np.float64(sensor.get_current_frame()['rendering_time']),
            capture_monotonic=np.float64(sensor.capture_monotonic),camera=np.str_(name))
    rig._packet=packet
    return rig


def advance(rig,seq,wall,sim):
    for sensor in rig.cameras.values():
        sensor.capture_sequence=seq;sensor.capture_monotonic=wall
        sensor.get_current_frame=lambda:{'rendering_time':sim}
    with patch('static_cameras.time.monotonic',return_value=wall):rig.after_render(sim)


def test_one_burst_retains_initial_freshness_barrier_then_distinct_frames(tmp_path):
    rig=rig_at(tmp_path,('wrist',))
    (tmp_path/'request-test.json').write_text(json.dumps(dict(camera='wrist',request_id='test',response_ids=['one','two','three'])))
    with patch('static_cameras.time.monotonic',return_value=2.):rig.poll_requests(1.)
    advance(rig,11,2.1,1.1)
    assert not (tmp_path/'one.npz').exists()
    advance(rig,12,2.2,1.2)
    assert (tmp_path/'one.npz').exists() and not (tmp_path/'two.npz').exists()
    advance(rig,13,2.3,1.2)  # New event without advancing source time is not a fresh frame.
    assert not (tmp_path/'two.npz').exists()
    advance(rig,14,2.4,1.3);advance(rig,15,2.5,1.4)
    assert not rig.pending and rig.packet_count==3
    for expected,name in zip((12,14,15),('one','two','three')):
        with np.load(tmp_path/(name+'.npz')) as data:assert data['frame_id']==expected


@pytest.mark.parametrize('response_ids', [['same','same'],['a','b','c','d'],42,[{}],['../escape']])
def test_invalid_bursts_never_enter_pending(tmp_path,response_ids):
    rig=rig_at(tmp_path)
    (tmp_path/'request-test.json').write_text(json.dumps(dict(camera='base',request_id='test',response_ids=response_ids)))
    with patch('static_cameras.time.monotonic',return_value=2.):rig.poll_requests(1.)
    assert not rig.pending and (tmp_path/'test.error.json').exists()


def test_timeout_errors_each_unserved_frame_without_overwriting_served_packet(tmp_path):
    rig=rig_at(tmp_path,('wrist',))
    (tmp_path/'request-test.json').write_text(json.dumps(dict(camera='wrist',request_id='test',response_ids=['one','two','three'])))
    with patch('static_cameras.time.monotonic',return_value=2.):rig.poll_requests(1.)
    advance(rig,12,2.2,1.2);original=(tmp_path/'one.npz').read_bytes()
    advance(rig,13,18.,1.3)
    assert not rig.pending and (tmp_path/'one.npz').read_bytes()==original
    assert all((tmp_path/(name+'.error.json')).exists() for name in ('two','three'))


def test_paired_transport_yields_fresh_distinct_hash_archived_frames(tmp_path):
    (tmp_path/'engine_readback.json').write_text(json.dumps(dict(backend='isaac',engine_session='engine')))
    rig=rig_at(tmp_path/'vision');clock=[2.];sequence=[10];render_count=[0]
    def pump(seconds):
        clock[0]+=.04
        with patch('static_cameras.time.monotonic',return_value=clock[0]):rig.poll_requests(1.+(sequence[0]-10)*.04)
        sequence[0]+=1;render_count[0]+=1
        advance(rig,sequence[0],clock[0],1.+(sequence[0]-10)*.04)
    transport=FrameTransport(tmp_path,pump,clock=lambda:clock[0])
    pairs=list(transport.capture_pair_burst(3))
    assert render_count[0]==4  # One +2 barrier, then two unique successive render frames.
    for index,pair in enumerate(pairs):
        assert {p['camera'] for p in pair}=={'base','wrist'}
        assert pair[0]['sim_time']==pair[1]['sim_time']
        assert all(p['reference']['burst_index']==index for p in pair)
        assert all(Path(p['reference']['path']).is_file() for p in pair)
    assert [p[0]['frame_id'] for p in pairs]==[12,13,14]


@pytest.mark.parametrize('matches,normal,expected',[(True,True,1),(False,True,0),(True,False,0)])
def test_closure_overlap_waits_for_exact_normal_completed_command(matches,normal,expected):
    requests=[];observed=[]
    fake=SimpleNamespace(closure=SimpleNamespace(source='joint'),closure_requests=None,
        closure_observations=[],current={'command_id':'command'},status={'execution_session':'gateway'},
        final_gate_status=dict(command_id='command' if matches else 'prior',execution_session='gateway',
            active=False,reason='CONTROLLER_COMPLETE_PHYSICAL_EVALUATION_REQUIRED' if normal else 'CANCELED'),
        rig=SimpleNamespace(request_burst=lambda camera,count:requests.append((camera,count)) or [('wrist','one',1.),('wrist','two',1.)],
            response_ready=lambda request:False),evidence={'frames':[]})
    VisualGrasp.poll_closure_capture(fake)
    assert len(requests)==expected
    if requests:assert requests==[('wrist',2)]


def test_no_closure_wait_blocks_lease_while_frame_is_pending():
    fake=SimpleNamespace(closure=SimpleNamespace(source='joint'),closure_requests=[('wrist','one',1.)],
        rig=SimpleNamespace(response_ready=lambda req:False,_receive=lambda *args:pytest.fail('blocked lease waiting for image')))
    VisualGrasp.poll_closure_capture(fake)
    assert fake.closure_requests==[('wrist','one',1.)]


def test_late_overlap_packet_falls_back_to_original_fresh_capture():
    packet={'reference':{'frame_id':2}}
    def stale(packets):raise TrialRejected('stale_frame')
    fake=SimpleNamespace(closure=SimpleNamespace(source='joint'),closure_requests=[('wrist','one',1.)],
        closure_observations=[{}],evidence={},planner=SimpleNamespace(assert_fresh=stale),
        rig=SimpleNamespace(response_ready=lambda req:True,_receive=lambda *args:packet),
        consume_closure_packet=lambda packet:pytest.fail('used stale image'))
    VisualGrasp.poll_closure_capture(fake)
    assert fake.closure_requests==[] and fake.closure_observations==[]
    assert fake.evidence['closure_overlap_skipped']==[packet['reference']]


def test_one_slow_frame_yields_before_second_frame_for_guard_and_lease():
    clock=[0.];packet={'reference':{'frame_id':2}}
    fake=SimpleNamespace(closure=SimpleNamespace(source='joint'),closure_requests=[('wrist','one',1.),('wrist','two',1.)],
        closure_observations=[],evidence={'frames':[]},planner=SimpleNamespace(assert_fresh=lambda packets:None),
        rig=SimpleNamespace(response_ready=lambda req:True,_receive=lambda *args:packet))
    def consume(packet):clock[0]+=.06;fake.latest_wrist={'frame':packet['reference']}
    fake.strategy=None
    fake.prepare_packet=lambda frame:VisualGrasp.prepare_packet(fake,frame)
    fake.consume_closure_packet=consume
    with patch('time.monotonic',side_effect=lambda:clock[0]):VisualGrasp.poll_closure_capture(fake)
    assert len(fake.closure_observations)==1 and len(fake.closure_requests)==1


@pytest.mark.parametrize('completed',[False,True])
def test_conflicting_response_ids_cannot_overwrite_or_poison_other_request(tmp_path,completed):
    rig=rig_at(tmp_path,('wrist',))
    def submit(parent,ids,now):
        (tmp_path/('request-'+parent+'.json')).write_text(json.dumps(dict(camera='wrist',request_id=parent,response_ids=ids)))
        with patch('static_cameras.time.monotonic',return_value=now):rig.poll_requests(1.)
    submit('first',['one','two'],2.)
    if completed:
        advance(rig,12,2.2,1.2);advance(rig,13,2.3,1.3)
    original={p.name:p.read_bytes() for p in tmp_path.glob('*.npz')}
    submit('second',['two','new-unreserved'],3.)
    assert (tmp_path/'second.error.json').exists()
    assert not (tmp_path/'two.error.json').exists()
    assert not (tmp_path/'new-unreserved.error.json').exists()
    assert 'new-unreserved' not in rig.response_owners and 'second' not in rig.pending
    assert all((tmp_path/name).read_bytes()==data for name,data in original.items())
    if not completed:
        advance(rig,12,3.2,1.2);advance(rig,13,3.3,1.3)
        assert all((tmp_path/(n+'.npz')).exists() for n in ('one','two'))


def test_conflicting_parent_cannot_poison_another_pending_child(tmp_path):
    rig=rig_at(tmp_path,('wrist',))
    (tmp_path/'request-first.json').write_text(json.dumps(dict(camera='wrist',request_id='first',response_ids=['one','two'])))
    with patch('static_cameras.time.monotonic',return_value=2.):rig.poll_requests(1.)
    (tmp_path/'request-two.json').write_text(json.dumps(dict(camera='wrist',request_id='two',response_ids=['other','new'])))
    with patch('static_cameras.time.monotonic',return_value=3.):rig.poll_requests(1.)
    assert not (tmp_path/'two.error.json').exists()
    assert rig.pending['first']['response_ids']==['one','two']
    assert set(rig.response_owners)=={'first','one','two'}


def test_altered_duplicate_request_cannot_change_original_or_create_error(tmp_path):
    rig=rig_at(tmp_path,('wrist',))
    for ids,now in [(['one','two'],2.),(['one','changed'],3.)]:
        (tmp_path/'request-first.json').write_text(json.dumps(dict(camera='wrist',request_id='first',response_ids=ids)))
        with patch('static_cameras.time.monotonic',return_value=now):rig.poll_requests(1.)
    assert rig.pending['first']['response_ids']==['one','two']
    assert not (tmp_path/'first.error.json').exists() and 'changed' not in rig.response_owners


def test_transport_observes_own_parent_rejection_without_child_error(tmp_path):
    (tmp_path/'engine_readback.json').write_text(json.dumps(dict(isaac_session='legacy-isaac')))
    transport=FrameTransport(tmp_path,lambda seconds:None,clock=lambda:2.)
    request=transport.request_burst('wrist',2)[0]
    parent=transport.burst_references[request[1]]['burst_request_id']
    (transport.directory/(parent+'.error.json')).write_text('{"error":"reserved response"}')
    assert transport.response_ready(request)  # Do not silently leave the rejected overlap queued.
    with pytest.raises(TrialRejected,match='capture_failed'):transport._receive(*request)
    assert not (transport.directory/(request[1]+'.error.json')).exists()


def test_legacy_isaac_session_enables_burst_without_explicit_backend(tmp_path):
    data={'isaac_session':'6715843da45040c397128a943bc23986'}
    (tmp_path/'engine_readback.json').write_text(json.dumps(data))
    transport=FrameTransport(tmp_path,lambda seconds:None)
    assert transport.backend=='isaac' and transport.engine_session==data['isaac_session']
    assert len(transport.request_burst('base',3))==3


@pytest.mark.parametrize('backend',['gazebo','mujoco',None])
def test_non_isaac_and_unknown_keep_original_sequential_pair_path(tmp_path,backend):
    data={} if backend is None else dict(backend=backend,isaac_session='compat',engine_session='actual')
    (tmp_path/'engine_readback.json').write_text(json.dumps(data))
    transport=FrameTransport(tmp_path,lambda seconds:None)
    pairs=[]
    def capture():pairs.append(len(pairs));return ('base','wrist')
    transport.capture_pair=capture
    assert list(transport.capture_pair_burst(3))==[('base','wrist')]*3
    assert len(pairs)==3 and transport.backend==backend
    assert not list(transport.directory.glob('request-*.json'))

