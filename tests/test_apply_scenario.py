import json
from pathlib import Path
import pytest
from docker.apply_scenario import host_operation


def setup(tmp_path):
    scenario=tmp_path/'scenario.yaml';scenario.write_text('old')
    path=tmp_path/'host.json';path.write_text(json.dumps(dict(scenario=str(scenario),scenario_sha256='oldhash',role='drone',vehicle_id='uav_2',domain=0,image='test',base_image='keep',interfaces='/keep')))
    return path,scenario


def test_commit_preserves_settings_and_backups(tmp_path):
    path,scenario=setup(tmp_path)
    info=host_operation({'action':'inspect','config':str(path)})
    import base64,hashlib
    request=dict(action='stage',config=str(path),expected_config=info['config_digest'],expected_scenario=info['scenario_digest'],content=base64.b64encode(b'new').decode())
    stage=host_operation(request)
    host_operation(dict(request,action='commit',digest=stage['digest']))
    saved=json.loads(path.read_text())
    assert saved['base_image']=='keep' and saved['interfaces']=='/keep'
    assert saved['scenario_sha256']==hashlib.sha256(b'new').hexdigest()
    assert scenario.read_text()=='new'
    assert list(tmp_path.glob('scenario.yaml.backup.*'))[0].read_text()=='old'


def test_concurrent_change_aborts(tmp_path):
    path,scenario=setup(tmp_path)
    info=host_operation({'action':'inspect','config':str(path)})
    scenario.write_text('changed')
    with pytest.raises(ValueError,match='changed'):
        host_operation(dict(action='stage',config=str(path),expected_config=info['config_digest'],expected_scenario=info['scenario_digest'],content='bmV3'))


def test_decline_never_stops_or_commits():
    import base64
    from types import SimpleNamespace
    from docker.apply_scenario import apply
    calls=[]
    config={'laptop':{'repo':'/laptop'},'drones':[{'repo':'/drone','host':'jetson','vehicle':'uav_2'}]}
    def transport(host,body,interactive=True):return [host.get('host','laptop'),body]
    def run(cmd,**kwargs):
        calls.append(cmd)
        data=kwargs.get('input','')
        if data.startswith('{'):
            request=json.loads(data)
            if request['action']=='inspect':
                laptop=cmd[0]=='laptop'
                result={'config':dict(role='laptop' if laptop else 'drone',vehicle_id=None if laptop else 'uav_2',domain=0,image='test',scenario='/scenario'),
                        'config_digest':'c','scenario_digest':'s','content':base64.b64encode(b'candidate').decode()}
            elif request['action']=='stage':result={'path':'/staged','digest':'new'}
            else:pytest.fail('must not commit without confirmation')
            return SimpleNamespace(stdout=json.dumps(result))
        if '--help' in cmd[-1]:return SimpleNamespace(stdout='--force-recreate')
        if data:return SimpleNamespace(stdout=json.dumps({'uav_2':{'altitude_m':5}}))
        return SimpleNamespace(stdout='')
    apply(config,run=run,transport=transport,host_command=lambda *a:pytest.fail('must not mutate services'),confirm=lambda _:False)
