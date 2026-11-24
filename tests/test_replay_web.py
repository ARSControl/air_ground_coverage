import json
from test_replay_sitl import fixture
from docker.replay_web import payload, export
from docker.replay_sitl import MissionReplay


def test_payload_keeps_recorded_times_and_fields(tmp_path):
    report, events, manifest = fixture()
    replay = MissionReplay(report, events, manifest)
    data = payload(replay)
    assert data['duration'] == 3
    assert data['targets'][0]['t'] == 1
    assert data['targets'][1]['mean'] == [2]*4
    assert data['vehicles'][0]['times'] == [0,2]
    path = tmp_path/'view.html'
    export(replay, path, title='</script><script>alert(1)</script>')
    text = path.read_text()
    assert '</script><script>alert(1)' not in text
    assert 'type="range"' in text
    assert 'requestAnimationFrame' in text


def test_browser_script_avoids_window_globals(tmp_path):
    import shutil
    import subprocess
    import pytest
    from docker.replay_web import PAGE
    if not shutil.which('node'):
        pytest.skip('Node required for browser-script global binding check')
    script = PAGE.split('<script>')[1].split('</script>')[0]
    source = tmp_path/'check.cjs'
    # Window exposes non-configurable names, unlike an ordinary JS module.
    source.write_text('const vm=require("vm");const context={};Object.defineProperty(context,"top",{value:{},configurable:false});vm.createContext(context);try{vm.runInContext('+json.dumps(script)+',context)}catch(e){if(e.name==="SyntaxError")throw e;}')
    subprocess.run(['node',str(source)],check=True)


def test_three_panels_and_shared_truth_mean_scale(tmp_path):
    report, events, manifest = fixture()
    replay = MissionReplay(report, events, manifest)
    data = payload(replay)
    assert data['truth']['values'] == replay.scenario.high_field.ravel().tolist()
    assert data['truth']['points'][1] == [replay.north[1], replay.east[0]]
    assert data['mean_range'][0] <= min(data['truth']['values'])
    assert data['mean_range'][1] >= max(data['truth']['values'])
    page = export(replay, tmp_path/'three.html').read_text()
    for panel in ('truth','mean','variance'):
        assert f'id="map-{panel}"' in page
    assert 'id="field"' not in page
