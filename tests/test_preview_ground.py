import copy
from types import SimpleNamespace
import pytest
from test_preview_rollout import fixture
from docker.preview_services import agent_snapshot, ground_frame
from docker.preview_state import central_state
from docker.deployment_runtime import DeploymentRuntime
from docker.preview_rollout import rollout


def node_stub():
    return SimpleNamespace(heartbeat=SimpleNamespace(state_label='IDLE',armed=False,landed=True,px4_failsafe=False,local_position_valid=True,global_position_valid=True,stamp=SimpleNamespace(sec=10,nanosec=0),x=2.,y=3.,yaw=0.,lat=47.,lon=8.),
        settings=SimpleNamespace(pose_age=1.),vehicle_id='uav_1',expected_hash='hash',planner=SimpleNamespace(role='aerial',runtime=SimpleNamespace(_planner=None)))


def test_disarmed_telemetry_requires_valid_gps_and_no_live_registration():
    n=node_stub();value=agent_snapshot(n,10.1)
    assert value['state']=='IDLE' and value['planner'] is None
    assert value['pose_source']=='ground_telemetry'
    n.heartbeat.global_position_valid=False
    with pytest.raises(ValueError,match='global'):agent_snapshot(n,10.1)
    n.heartbeat.global_position_valid=True;n.heartbeat.state_label='MISSION'
    with pytest.raises(ValueError):agent_snapshot(n,10.1)
    n.heartbeat.state_label='IDLE'
    with pytest.raises(ValueError,match='stale'):agent_snapshot(n,12.)


def test_ground_frame_projection_and_fixed_anchor():
    a=agent_snapshot(node_stub(),10.1)
    b=copy.deepcopy(a);b['pose']['vehicle_id']='uav_2';b['geodetic'][0]+=.00001
    agents={'uav_1':a,'uav_2':b}
    manifest={'vehicles':[{'id':'uav_1'},{'id':'uav_2'}]}
    result,anchor=ground_frame(agents,manifest)
    assert result['uav_1']['pose']['position']==pytest.approx([2.,3.])
    assert result['uav_2']['pose']['position'][0]>3.
    assert a['pose']['frame_session'] is None
    moved=copy.deepcopy(agents);moved['uav_1']['geodetic'][0]+=.00001
    again,_=ground_frame(moved,manifest,anchor)
    assert again['uav_1']['pose']['position'][0]>3.


def test_cold_ground_rollout_learns_without_mutating_live_state():
    snapshot,_=fixture();live=DeploymentRuntime(snapshot['manifest'],grid_points=9)
    snapshot['central']=central_state(live,None,10.)
    for a in snapshot['agents'].values():
        a.update(state='IDLE',pose_source='ground_telemetry',planner=None)
        a['pose']['frame_session']='preview-ground:uav_1'
    result=rollout(snapshot,horizon=1.)
    assert result['report']['preview']['initialization']=='cold_prior'
    assert result['report']['preview']['starts_before_takeoff']
    assert live.estimator.estimator.latest_posterior is None
    targets=[e['data'] for e in result['events'] if e['topic']=='aerial_target']
    assert targets[0]['version']==0
    assert targets[-1]['version']>0
