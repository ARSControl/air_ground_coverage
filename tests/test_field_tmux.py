"""Field orchestration stays inert until the operator confirms mutations."""
import json
import shlex
import pytest
from docker import field_tmux as field


def test_selection_and_unique_hosts(tmp_path):
    p = tmp_path/'hosts.json'
    data = {'session': 'field', 'laptop': {'repo': '/tmp/repo'}, 'drones': [
        {'host': f'pilot@jetson{i}', 'vehicle': f'uav_{i}'} for i in range(3)]}
    p.write_text(json.dumps(data))
    config = field.load(p, 2)
    assert len(config['drones']) == 2
    assert config['drones'][0]['repo'] == '~/air_ground_coverage'
    data['drones'][1]['host'] = data['drones'][0]['host']
    p.write_text(json.dumps(data))
    with pytest.raises(ValueError):
        field.load(p, None)


def test_commands_quote_paths_and_disable_motion():
    host = {'repo': '~/a repo/$(bad)', 'host': 'pilot@jetson', 'vehicle': 'uav_2'}
    command = field.host_command(host, ['up'])
    assert command[:2] == ['ssh', '-tt']
    assert 'ROS_DOMAIN_ID=0' in command[-1]
    assert '--motion' not in command[-1]
    assert '&&' in command[-1]
    assert '"$HOME"/' in command[-1]
    assert shlex.quote('a repo/$(bad)') in command[-1]


def test_confirmation_defaults_no(monkeypatch):
    monkeypatch.setattr('builtins.input', lambda _: '')
    assert not field.confirm('start')


def test_snapshot_mismatch_rejected():
    rows = [{'domain': 0, 'role': 'laptop', 'vehicle': None, 'sha': 'abc', 'revision': '123'},
            {'domain': 0, 'role': 'drone', 'vehicle': 'uav_2', 'sha': 'abc', 'revision': '123'}]
    hosts = [{}, {'vehicle': 'uav_2'}]
    field.verify(rows, hosts)
    rows[1]['domain'] = 42
    with pytest.raises(ValueError, match='domain'):
        field.verify(rows, hosts)


def test_tmux_layout_and_operator_selection(monkeypatch, tmp_path):
    commands = []
    monkeypatch.setattr(field, 'run', lambda cmd: commands.append(cmd))
    config = {'session': 'field', 'laptop': {'repo': '/tmp/repo'}, 'drones': [
        {'repo': '~/air_ground_coverage', 'host': f'jetson{i}', 'vehicle': f'uav_{i}'} for i in range(3)]}
    field.tmux(config, tmp_path/'hosts.json', 3)
    assert sum(c[1] == 'split-window' for c in commands) == 3
    assert sum(c[1] == 'new-window' for c in commands) == 1
    assert any('--drones 3 menu' in c[-1] for c in commands)
    assert all('--motion' not in ' '.join(c) for c in commands)


def test_declined_motion_runs_no_up(monkeypatch):
    calls = []
    monkeypatch.setattr(field, 'preflight', lambda *a, **k: None)
    monkeypatch.setattr(field, 'confirm', lambda _: False)
    monkeypatch.setattr(field, 'run', lambda cmd: calls.append(cmd))
    field.operate({'laptop': {}, 'drones': [{}]}, 'motion')
    assert calls == []


def test_failed_start_never_creates_tmux(monkeypatch, tmp_path):
    import subprocess
    config = {'session': 'field', 'laptop': {}, 'drones': [{}]}
    monkeypatch.setattr(field, 'load', lambda *a: config)
    monkeypatch.setattr(field.subprocess, 'run', lambda *a, **k: subprocess.CompletedProcess([], 1))
    monkeypatch.setattr(field, 'preflight', lambda *a: None)
    monkeypatch.setattr(field, 'confirm', lambda _: True)
    monkeypatch.setattr(field, 'run', lambda cmd: (_ for _ in ()).throw(subprocess.CalledProcessError(1, cmd)))
    monkeypatch.setattr(field, 'host_command', lambda *a: ['false'])
    monkeypatch.setattr(field, 'tmux', lambda *a: pytest.fail('must not create session after failed startup'))
    assert field.main(['--config', str(tmp_path/'unused'), 'start']) == 1


def test_sitl_config_local_agents_isolated_projects():
    c = field.load(field.ROOT/'docker/field_hosts.sitl.json', None)
    commands = [field.host_command(h, ['up']) for h in [c['laptop'], *c['drones']]]
    assert len(commands) == 4
    assert all(cmd[0] == 'bash' for cmd in commands)
    for drone, cmd in zip(c['drones'], commands[1:]):
        assert 'compose.drone.yaml' in cmd[-1]
        assert 'mfgp_sitl_'+drone['vehicle'] in cmd[-1]
        assert 'ENABLE_COMMANDS=0' in cmd[-1]
    assert 'central frame-registry' in commands[0][-1]
    assert 'ENABLE_COMMANDS=1' in field.host_command(c['drones'][0], ['up', '--motion'])[-1]


def test_sitl_requires_valid_domain(tmp_path):
    c = json.loads((field.ROOT/'docker/field_hosts.sitl.json').read_text())
    c['domain'] = 999
    p = tmp_path/'sitl.json'
    p.write_text(json.dumps(c))
    with pytest.raises(ValueError, match='domain'):
        field.load(p, None)


def test_sitl_build_once_and_smoke(monkeypatch):
    c = field.load(field.ROOT/'docker/field_hosts.sitl.json', None)
    commands = []
    monkeypatch.setattr(field, 'preflight', lambda *a, **k: None)
    monkeypatch.setattr(field, 'confirm', lambda _: True)
    monkeypatch.setattr(field, 'run', lambda cmd: commands.append(cmd))
    field.operate(c, 'build')
    assert len(commands) == 2
    assert 'build central' in commands[0][-1]
    assert '--network none' in commands[1][-1]


def test_sitl_tools_use_central_project_and_pinned_scenario():
    c = field.load(field.ROOT/'docker/field_hosts.sitl.json', None)
    cmd = field.host_command(c['laptop'], ['mission', '--duration', '10'])[-1]
    assert 'mfgp_sitl_laptop' in cmd
    assert 'MFGP_SCENARIO_FILE=' in cmd
    assert 'mission --duration 10' in cmd
    assert 'ROS_DOMAIN_ID=42' in cmd
    stop = field.host_command(c['drones'][0], ['stop'])[-1]
    assert 'stop agent' in stop
    assert 'mfgp_sitl_uav_1' in stop


def test_takeoff_decline_and_confirm(monkeypatch):
    import subprocess
    c = field.load(field.ROOT/'docker/field_hosts.sitl.json', None)
    calls = []
    monkeypatch.setattr(field, 'preflight', lambda *a: None)
    def run(cmd, **kwargs):
        calls.append(cmd)
        return subprocess.CompletedProcess(cmd, 0, json.dumps(dict(vehicle='test', role='ground', endpoint='/test/takeoff', altitude_m=5))+'\n')
    monkeypatch.setattr(field, 'run', run)
    monkeypatch.setattr(field, 'confirm', lambda _: False)
    field.operate(c, 'takeoff')
    assert len(calls) == 3
    assert all('--plan' in cmd[-1] for cmd in calls)
    calls.clear()
    monkeypatch.setattr(field, 'confirm', lambda _: True)
    field.operate(c, 'takeoff')
    assert len(calls) == 6
    assert all('exec -T agent' in cmd[-1] for cmd in calls)
    assert all('--expected' in cmd[-1] for cmd in calls[3:])


def test_panes_synchronized_by_default(monkeypatch, tmp_path):
    c = field.load(field.ROOT/'docker/field_hosts.sitl.json', None)
    calls = []
    monkeypatch.setattr(field, 'run', lambda cmd: calls.append(cmd))
    field.tmux(c, tmp_path/'profile.json', None)
    assert any(cmd[-2:] == ['synchronize-panes', 'on'] for cmd in calls)


def test_recording_mode_prefixes_and_mount():
    assert field.artifact('mission', {'mode': 'sitl'}).startswith('/artifacts/sitl_mission_')
    assert field.artifact('mission', {}).startswith('/artifacts/hardware_mission_')
    c = field.load(field.ROOT/'docker/field_hosts.sitl.json', None)
    cmd = field.host_command(c['laptop'], ['check'])[-1]
    assert 'MFGP_ARTIFACTS_DIR=' + str(field.ROOT/'output/sitl') in cmd


def test_preview_is_optional_laptop_only(monkeypatch):
    c=field.load(field.ROOT/'docker/field_hosts.sitl.json',None)
    calls=[]
    monkeypatch.setattr(field,'preflight',lambda _:None)
    monkeypatch.setattr('builtins.input',lambda _: '5')
    monkeypatch.setattr(field,'run',lambda cmd:calls.append(cmd))
    field.operate(c,'preview')
    assert len(calls)==1
    assert 'docker.ros_preview --horizon 5.0' in calls[0][-1]
    assert 'mfgp_sitl_laptop' in calls[0][-1]
    assert '--motion' not in calls[0][-1]
