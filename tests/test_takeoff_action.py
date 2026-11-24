import pytest
from docker.takeoff_action import takeoff_plan


def test_roles_use_scenario_altitudes():
    manifest = {'vehicles': [dict(id='low', namespace='/', role='ground', altitude_m=5),
                             dict(id='high', namespace='/uav_3', role='aerial', altitude_m=10)]}
    assert takeoff_plan(manifest, 'low')['endpoint'] == '/takeoff'
    assert takeoff_plan(manifest, 'high')['altitude_m'] == 10
    assert takeoff_plan(manifest, 'high')['endpoint'] == '/uav_3/takeoff'
    with pytest.raises(ValueError):
        takeoff_plan(manifest, 'missing')
    manifest['vehicles'][0]['altitude_m'] = float('nan')
    with pytest.raises(ValueError):
        takeoff_plan(manifest, 'low')


def test_expected_plan_guard_prevents_action(monkeypatch, tmp_path):
    import json
    from docker import takeoff_action, deployment_settings
    path = tmp_path/'scenario.yaml'
    path.write_text('vehicles:\n- {id: low, namespace: /low, role: ground, altitude_m: 5}\n')
    monkeypatch.setattr(deployment_settings, 'scenario_path', lambda: path)
    monkeypatch.setattr(takeoff_action, 'execute', lambda _: pytest.fail('must not send goal'))
    with pytest.raises(ValueError, match='confirmed'):
        takeoff_action.main(['--vehicle', 'low', '--expected', json.dumps({})])


def test_action_result_failure_stops_sequence(monkeypatch):
    import subprocess
    from docker import field_tmux as field
    c = field.load(field.ROOT/'docker/field_hosts.sitl.json', None)
    monkeypatch.setattr(field, 'preflight', lambda *a: None)
    monkeypatch.setattr(field, 'confirm', lambda _: True)
    calls = []
    def run(cmd, **kwargs):
        calls.append(cmd)
        if '--expected' in cmd[-1]:
            raise subprocess.CalledProcessError(1, cmd)
        return subprocess.CompletedProcess(cmd, 0, '{"vehicle":"low","role":"ground","endpoint":"/low/takeoff","altitude_m":5}\n')
    monkeypatch.setattr(field, 'run', run)
    with pytest.raises(subprocess.CalledProcessError):
        field.operate(c, 'takeoff')
    assert len(calls) == 4
