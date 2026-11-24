import copy
from pathlib import Path
import numpy as np
import pytest
import yaml
from docker.deployment_runtime import DeploymentRuntime
from docker.deployment_onboard_planner import OnboardPlanner
from docker.deployment_settings import DeploymentSettings
from docker.preview_state import central_state, planner_state, restore_runtime, restore_planner
from docker.preview_rollout import rollout, validate_snapshot


def fixture(path='docker/scenarios/sitl_three_drone_two_obstacles.yaml'):
    manifest=yaml.safe_load(Path(path).read_text())
    runtime=DeploymentRuntime(manifest,grid_points=9)
    identity=runtime.scenario.scenario_hash
    settings=DeploymentSettings.from_manifest(manifest)
    poses={}
    for i,v in enumerate(manifest['vehicles']):
        pose=dict(scenario_hash=identity,vehicle_id=v['id'],timestamp=10.,position=[10.+i*5,10.+i*5],heading=0.,frame_session='test')
        poses[v['id']]=pose
        runtime.sample(dict(scenario_hash=identity,vehicle_id=v['id'],request_id='seed',timestamp=10.,position=pose['position'],heading=0.))
    target=runtime.tick(10.)
    agents={}
    for v in manifest['vehicles']:
        planner=OnboardPlanner(manifest,identity,v['id'],max_speed=settings.max_speed_for_role(v['role']),max_age=settings.plan_expiry)
        for pose in poses.values():planner.receive_pose(pose)
        planner.plan(target,10.)
        agents[v['id']]=dict(scenario_hash=identity,captured_at=10.,pose=poses[v['id']],planner=planner_state(planner),state='HOLD')
    snapshot=dict(schema_version=1,manifest=manifest,central=central_state(runtime,target,10.),agents=agents)
    return snapshot,runtime


def test_restoration_supports_information_replacement_scenarios():
    snapshot,live=fixture('docker/scenarios/sitl_three_drone.yaml')
    assert snapshot['manifest']['estimator']['retention']['on_full']=='information'
    restored=restore_runtime(snapshot['manifest'],snapshot['central'])
    est=restored.estimator.estimator
    np.testing.assert_allclose(est.latest_posterior.high_mean,live.estimator.estimator.latest_posterior.high_mean,atol=1e-9)
    assert est.settings.sample_filter.on_full=='information'


def test_restoration_matches_posterior_and_retains_history():
    snapshot,live=fixture()
    restored=restore_runtime(snapshot['manifest'],snapshot['central'])
    a=restored.estimator.estimator.latest_posterior
    b=live.estimator.estimator.latest_posterior
    np.testing.assert_allclose(a.high_mean,b.high_mean,atol=1e-9)
    assert restored.estimator.estimator.low_sample_count==live.estimator.estimator.low_sample_count
    vid=next(v['id'] for v in snapshot['manifest']['vehicles'] if v['role']=='aerial')
    planner=restore_planner(snapshot['manifest'],snapshot['central']['target'],vid,snapshot['agents'][vid]['planner'])
    np.testing.assert_array_equal(planner.runtime._planner._hedac.coverage_density,snapshot['agents'][vid]['planner']['coverage_density'])


def test_rollout_deterministic_isolated_and_moves():
    snapshot,live=fixture()
    original=copy.deepcopy(snapshot)
    a=rollout(snapshot,horizon=1.)
    b=rollout(snapshot,horizon=1.)
    assert a['events']==b['events']
    assert snapshot==original
    assert a['report']['prediction']
    poses=[e for e in a['events'] if e['topic']=='pose']
    assert any(e['data']['position']!=snapshot['agents'][e['data']['vehicle_id']]['pose']['position'] for e in poses)
    assert live.estimator.estimator.version==1


def test_invalid_session_and_duration():
    snapshot,_=fixture()
    with pytest.raises(ValueError):rollout(snapshot,horizon=float('nan'))
    next(iter(snapshot['agents'].values()))['pose']['frame_session']='other'
    with pytest.raises(ValueError,match='session'):validate_snapshot(snapshot)


def test_live_drift_and_export_labels(tmp_path):
    from docker.ros_preview import drift
    from docker.preview_rollout import save_prediction
    snapshot,_=fixture()
    other=copy.deepcopy(snapshot)
    assert drift(snapshot,other)==[]
    next(iter(other['agents'].values()))['pose']['position'][0]+=1.
    assert 'moved' in drift(snapshot,other)[0]
    path=tmp_path/'prediction.json'
    save_prediction(snapshot,path,.1)
    assert path.with_suffix('.events.jsonl').exists()
    html=path.with_suffix('.html').read_text()
    assert 'NOT FLIGHT CLEARANCE' in html
    assert '"prediction":true' in html


def test_ground_observation_changes_predicted_aerial_command():
    from src.core.observations import Observation,Fidelity
    from docker.preview_state import central_state
    snapshot,live=fixture()
    baseline=rollout(snapshot,horizon=.1)
    live.estimator.estimator.submit(Observation(11.,'uav_1',(35.,15.),8.,Fidelity.HIGH,.0001))
    target=live.tick(11.)
    changed=copy.deepcopy(snapshot)
    changed['central']=central_state(live,target,11.)
    prediction=rollout(changed,horizon=.1)
    aerial=next(v['id'] for v in snapshot['manifest']['vehicles'] if v['role']=='aerial')
    def first(result):
        return next(e['data']['velocity'] for e in result['events'] if e['topic']=='proposed_velocity' and e['data']['vehicle_id']==aerial)
    assert not np.allclose(first(baseline),first(prediction),atol=1e-8)
